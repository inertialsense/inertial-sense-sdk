import math, allantools, sys, yaml, os
import multiprocessing
import contextlib

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
from os.path import expanduser
from datetime import datetime
import pandas as pd
from scipy.signal import detrend, welch, butter, filtfilt, savgol_filter

file_path = os.path.dirname(os.path.realpath(__file__))
sys.path.append(os.path.normpath(file_path + '/..'))
sys.path.append(os.path.normpath(file_path + '/../math/src'))

from inertialsense.math.pose import *
from inertialsense.logInspector.ui import InteractiveLegend

from inertialsense.logs.logReader import Log
from inertialsense.tools.ISToolsData import *
from inertialsense.tools.ISToolsGNSS import *
from inertialsense.tools.data_sets import *
from inertialsense.math.pose import quat2euler, lla2ned, quatRot, quatConjRot, quat_ecef2ned

BLACK = r"\u001b[30m"
RED = r"\u001b[31m"
GREEN = r"\u001b[32m"
YELLOW = r"\u001b[33m"
BLUE = r"\u001b[34m"
MAGENTA = r"\u001b[35m"
CYAN = r"\u001b[36m"
WHITE = r"\u001b[37m"
RESET = r"\u001b[0m"

RAD2DEG = 180.0 / 3.14159
DEG2RAD = 3.14159 / 180.0

RTHR2RTS = 60       # sqrt(hr) to sqrt(sec)
MPS2UG   = 1E6/9.81 # m/s^2 to micro g

# GNSS status field, see eGnssStatus in data_sets.h
GNSS_STATUS_FIX_MASK        = 0x00001F00
GNSS_STATUS_FIX_BIT_OFFSET  = 8
GNSS_STATUS_FLAGS_FIX_OK    = 0x00010000
GNSS_STATUS_FLAGS_RTK_FIX_AND_HOLD = 0x00040000
# Fix types that carry a usable 3D position: 3D, GNSS + dead reckoning, reference LLA, DGPS,
# SBAS and RTK single/float/fix.  Excluded are no fix, dead reckoning only (no GNSS position),
# 2D (no reliable altitude) and time only (no position).
GNSS_STATUS_FIX_POS_VALID   = (3, 4, 6, 8, 9, 10, 11, 12)

try:
    # 'fork' (Linux/Mac): a worker process inherits the parent's already-loaded memory -- including
    # a fully-loaded Log -- via copy-on-write at the moment it's forked, so _allanDeviationWorker()
    # below can read self.log directly with no serialization cost. Not available on Windows.
    _ALLAN_FORK_CTX = multiprocessing.get_context('fork')
except ValueError:
    _ALLAN_FORK_CTX = None

# Whether _computeAllanDeviationParallel() below may actually fork a worker Pool. False by default:
# fork() duplicates the entire calling process, including every thread's state at that instant --
# any lock held by a thread other than the one calling fork() is copied into the child already
# locked, with no thread left alive in the child to ever release it. This module is also used
# directly by the interactive PyQt6/QtAgg GUI (LogInspector) -- see allanDeviationPqr()/
# allanDeviationAcc() below, wired up as clickable plot items in logInspectorInternal.py -- which is
# multi-threaded and holds its own Qt/GUI locks. Forking that live process is not a safe process
# boundary and can hang or crash the GUI (or the forked worker) even though the worker itself only
# reads log.data. Only a caller that knows it is running headless, with no GUI event loop, should
# set this True -- see calc_allan_deviation.py, which does so immediately after importing this
# module (before any forking of its own happens, so child processes it forks inherit the setting
# via the same copy-on-write mechanism _allan_worker_self below relies on).
ALLOW_FORK_POOL = False

_allan_worker_self = None  # set just before forking a pool; see _computeAllanDeviationParallel()

def _allanDeviationWorker(job):
    """Loads and computes every Allan-deviation curve for ONE device, entirely inside a forked
    worker process. allanDeviationPqr()/allanDeviationAcc() call loadGyros()/loadAccels() (the
    expensive part -- decoding the device's raw samples out of the log) once per device, then run
    oadev() once per axis/IMU-slot; both are independent across devices, so a whole device's worth
    of that work runs here in one process. Only the small resulting curves are shipped back through
    the pool -- the (potentially huge) per-device sample arrays never cross a process boundary,
    since this worker reads them out of the log itself instead of being handed them as arguments.

    job: (d, did, kind, rw_tau) -- kind is 'gyro' or 'accel', selecting loadGyros() vs loadAccels().
    Returns: (d, included, [(i, n, t2, ad, bi, rw), ...]) -- included is whether this device
    contributed any data (mirrors the original included_devs_pqr/included_devs_acc gating).
    """
    d, did, kind, rw_tau = job
    self = _allan_worker_self
    if kind == 'gyro':
        (name, time, dt, sensors) = self.loadGyros(d, did=did)
    else:
        (name, time, dt, sensors) = self.loadAccels(d, did=did)
    if not len(sensors):
        return d, False, []

    dtMean = np.mean(dt)
    sumDt = np.sum(dt)
    rate = 1/(dtMean/self.d)
    t_bi_max = 1000

    included = False
    out = []
    for i in range(3):
        for n, s in enumerate(sensors):
            if np.all(s) != None and n < len(sensors):
                if kind == 'accel' and not s.any(None):
                    continue
                included = True
                t = np.logspace(np.log10(dtMean), np.log10(0.1 * sumDt), 200)
                (t2, ad, ade, adn) = allantools.oadev(s[:,i], rate=rate, data_type="freq", taus=t)
                idx_max = (np.abs(t2 - t_bi_max)).argmin()
                bi = np.amin(ad[:idx_max + 1]) / 0.664
                rw_idx = (np.abs(t2 - rw_tau)).argmin()
                rw = ad[rw_idx] * np.sqrt(t2[rw_idx])
                out.append((i, n, t2, ad, bi, rw))
    return d, included, out

def _computeAllanDeviationParallel(self, active_devs, did, kind, rw_tau):
    """Runs _allanDeviationWorker() for every device in active_devs, one device per forked worker
    process when forking is available, ALLOW_FORK_POOL has been opted into by a known-headless
    caller (see its definition above), and there's more than one device to justify the pool
    overhead; falls back to running in-process (identical results, just serial) otherwise -- e.g.
    on Windows, when called from the GUI, or when there's only one device."""
    global _allan_worker_self
    jobs = [(d, did, kind, rw_tau) for d in active_devs]
    _allan_worker_self = self
    try:
        if _ALLAN_FORK_CTX is None or not ALLOW_FORK_POOL or len(jobs) < 2:
            return [_allanDeviationWorker(job) for job in jobs]
        with _ALLAN_FORK_CTX.Pool(processes=min(len(jobs), multiprocessing.cpu_count())) as pool:
            return pool.map(_allanDeviationWorker, jobs)
    finally:
        _allan_worker_self = None

@contextlib.contextmanager
def _fileLock(path):
    """Advisory, cross-process file lock (best-effort) so concurrent writers to the same file --
    e.g. calc_allan_deviation.py running its independent Allan-deviation passes as separate
    processes, each merging into allan_deviation.yaml -- serialize their read-merge-write instead
    of racing and silently losing one another's update. Locks `path` itself (opened 'a' so it's
    created if missing, without truncating it if it isn't) rather than a separate sibling lock
    file, so no extra file is left behind; the lock is held only for as long as this fd stays
    open; other opens of the same path made meanwhile (by this same process, to actually read/
    write the content) are unaffected by it. Uses fcntl.flock() on POSIX (Linux/Mac) and
    msvcrt.locking() on Windows -- a real lock on every platform, not just where this process
    itself happens to use fork(): independent OS processes (two separate invocations of
    calc_allan_deviation.py, or the GUI running alongside it) can race on any platform regardless
    of that.
    """
    with open(path, 'a') as lock_f:
        if sys.platform == 'win32':
            import msvcrt
            fd = lock_f.fileno()
            while True:
                try:
                    msvcrt.locking(fd, msvcrt.LK_LOCK, 1)
                    break
                except OSError:
                    continue  # msvcrt.locking() gives up after ~10s; keep retrying to block indefinitely
            try:
                yield
            finally:
                msvcrt.locking(fd, msvcrt.LK_UNLCK, 1)
        else:
            import fcntl
            fcntl.flock(lock_f, fcntl.LOCK_EX)
            try:
                yield
            finally:
                fcntl.flock(lock_f, fcntl.LOCK_UN)

# IMU part number per slot (0-4), by hardware variant (DID_DEV_INFO.hardwareVariant). A single
# string applies to all slots; a list gives one part per slot 0-4. Duplicated from
# IMU_TYPE_BY_HDW_VARIANT in python/src/imuCalibration/temperature_calibration.py (logInspector is
# a separately-distributed SDK tool, so it doesn't import from that tree) -- keep the two in sync.
IMU_TYPE_BY_HDW_VARIANT = {
    0:  'LSM6DSV16BX',
    1:  'ISM6HG256X',
    2:  'ISM330DHCX',
    3:  ['ISM6HG256X', 'ISM330DHCX', 'ISM6HG256X', 'ISM330DHCX', 'ISM6HG256X'],
    4:  ['ISM6HG256X', 'ICM-56686',  'ISM6HG256X', 'ICM-56686',  'ISM6HG256X'],
    5:  'ICM-56686',
    6:  ['ISM330DHCX', 'ICM-56686',  'ISM330DHCX', 'ICM-56686',  'ISM330DHCX'],
    7:  'LSM6DSVTR',
    8:  ['ISM6HG256X', 'LSM6DSVTR','LSM6DSVTR','ISM6HG256X', 'LSM6DSVTR'],
    9:  ['ISM6HG256X', 'ICM-56686',  'ICM-56686',  'ISM6HG256X', 'ICM-56686'],
    10: ['ISM330DHCX', 'LSM6DSVTR','LSM6DSVTR','ISM330DHCX', 'LSM6DSVTR'],
    11: ['ISM6HG256X', 'ISM330DHCX', 'ISM330DHCX', 'ISM6HG256X', 'ISM330DHCX'],
    12: ['ICM-56686',  'ISM330DHCX', 'ISM330DHCX', 'ICM-56686',  'ISM330DHCX'],
    13: 'ISM6HGK256X',
}


# IMU part number for hardware generations that don't use the hardwareVariant table above (that
# table is IMX-6 only). IMX-5 always populates ISM330 parts, and reports hardwareVariant 0, which
# would otherwise be mislabeled as the IMX-6 variant 0 part. Duplicated from IMU_TYPE_BY_HDW_MAJOR
# in python/src/imuCalibration/temperature_calibration.py -- keep the two in sync.
IMU_TYPE_BY_HDW_MAJOR = {
    5:  'ISM330DHCX',
}


def imuTypesForHdwVariant(variant, n_imu, hdw_major=None):
    """List of n_imu IMU part-number strings (one per slot 0..n_imu-1) for a hardwareVariant value,
    per IMU_TYPE_BY_HDW_VARIANT, or 'unknown' entries if the variant isn't recognized. hdw_major
    (hardwareVer[0]), when given, takes precedence for generations listed in IMU_TYPE_BY_HDW_MAJOR."""
    types = None
    if hdw_major is not None:
        types = IMU_TYPE_BY_HDW_MAJOR.get(int(hdw_major))
    if types is None:
        types = IMU_TYPE_BY_HDW_VARIANT.get(int(variant))
    if types is None:
        return ['unknown'] * n_imu
    if isinstance(types, str):
        return [types] * n_imu
    return types[:n_imu]

SHOW_GNSS_W_INS = 1
SHOW_HEADING_ARROW = 0
REMOVE_IMU_SLOPE = 0    # remove slope and bias from IMU data
REMOVE_IMU_SPIKES = 0   # remove spikes from IMU data 

def median_filter(data, history_size=3):
    """
    Apply median filter to data array with arbitrary history size.
    
    Args:
        data: numpy array to be filtered (can be 1D or 2D)
        history_size: size of filter window (default 3)
    
    Returns:
        Filtered numpy array with same shape as input
    """
    if len(data) == 0:
        return data
    
    # Handle both 1D and 2D arrays
    is_1d = len(data.shape) == 1
    if is_1d:
        data = data.reshape(-1, 1)
    
    filtered = np.copy(data)
    
    # For each axis/column
    for col in range(data.shape[1]):
        history = [data[0, col]] * history_size  # Initialize history with first value
        
        for i in range(len(data)):
            # Update history buffer (shift right)
            for j in range(history_size - 1, 0, -1):
                history[j] = history[j - 1]
            history[0] = data[i, col]
            
            # Sort history to find median
            sorted_history = sorted(history)
            # Return median value (middle element)
            filtered[i, col] = sorted_history[history_size // 2]
    
    return filtered.flatten() if is_1d else filtered

def regression_filter(data, history_size=3):
    """
    Apply windowed regression filter to data array with arbitrary history size.
    Uses linear regression on a sliding window to smooth the data.
    
    Args:
        data: numpy array to be filtered (can be 1D or 2D)
        history_size: size of filter window (default 3)
    
    Returns:
        Filtered numpy array with same shape as input
    """
    if len(data) == 0:
        return data
    
    # Handle both 1D and 2D arrays
    is_1d = len(data.shape) == 1
    if is_1d:
        data = data.reshape(-1, 1)
    
    filtered = np.copy(data)
    
    # For each axis/column
    for col in range(data.shape[1]):
        history = [data[0, col]] * history_size  # Initialize history with first value
        
        for i in range(len(data)):
            # Update history buffer (shift right)
            for j in range(history_size - 1, 0, -1):
                history[j] = history[j - 1]
            history[0] = data[i, col]
            
            # Perform linear regression on history window
            # X values are time indices (0, 1, 2, ..., history_size-1)
            x = np.arange(history_size)
            y = np.array(history)
            
            # Calculate linear regression: y = mx + b
            # Using least squares: m = (n*sum(xy) - sum(x)*sum(y)) / (n*sum(x^2) - sum(x)^2)
            n = history_size
            sum_x = np.sum(x)
            sum_y = np.sum(y)
            sum_xy = np.sum(x * y)
            sum_x2 = np.sum(x * x)
            
            denominator = n * sum_x2 - sum_x * sum_x
            if abs(denominator) > 1e-10:  # Avoid division by zero
                m = (n * sum_xy - sum_x * sum_y) / denominator
                b = (sum_y - m * sum_x) / n
                # Use the most recent point (x=0) from the fitted line
                filtered[i, col] = m * 0 + b  # This simplifies to just b
            else:
                # Fallback to mean if regression fails
                filtered[i, col] = np.mean(history)
    
    return filtered.flatten() if is_1d else filtered

def hampel_filter(data, history_size=9, n_sigmas=3.0, replace_with="median"):
    """
    Apply a (causal) Hampel filter to data with arbitrary history size.

    This uses a trailing window (history buffer), like your median filter:
    window = [x[i], x[i-1], ..., x[i-history_size+1]]

    Args:
        data: numpy array to be filtered (1D or 2D). Shape (N,) or (N, M)
        history_size: window size (odd recommended; must be >= 3)
        n_sigmas: outlier threshold in robust sigmas (typical 3-6)
        replace_with: "median" (default) or "clip"
            - "median": replace outliers with the window median
            - "clip":   clamp x[i] to median +/- n_sigmas * sigma

    Returns:
        Filtered numpy array with same shape as input
    """
    if data is None or len(data) == 0:
        return data

    if history_size < 3:
        raise ValueError("history_size must be >= 3")
    if n_sigmas <= 0:
        raise ValueError("n_sigmas must be > 0")

    # Handle both 1D and 2D arrays
    is_1d = (len(data.shape) == 1)
    if is_1d:
        data2 = data.reshape(-1, 1)
    else:
        data2 = data

    filtered = np.copy(data2)

    # For each axis/column
    for col in range(data2.shape[1]):
        # Initialize history with first value
        history = [float(data2[0, col])] * history_size

        for i in range(len(data2)):
            x = float(data2[i, col])

            # Update history buffer (shift right)
            for j in range(history_size - 1, 0, -1):
                history[j] = history[j - 1]
            history[0] = x

            # Median of the window
            sorted_hist = sorted(history)
            med = sorted_hist[history_size // 2]

            # MAD (median absolute deviation)
            abs_dev = [abs(v - med) for v in history]
            mad = sorted(abs_dev)[history_size // 2]

            # Robust sigma estimate; guard against mad==0
            sigma = 1.4826 * mad
            if sigma < 1e-12:
                # Window is (nearly) constant; nothing to flag as an outlier
                filtered[i, col] = x
                continue

            # Outlier test
            if abs(x - med) > n_sigmas * sigma:
                if replace_with == "median":
                    filtered[i, col] = med
                elif replace_with == "clip":
                    lo = med - n_sigmas * sigma
                    hi = med + n_sigmas * sigma
                    filtered[i, col] = min(max(x, lo), hi)
                else:
                    raise ValueError('replace_with must be "median" or "clip"')
            else:
                filtered[i, col] = x

    return filtered.flatten() if is_1d else filtered

def robust_lowpass(x, dt,
                   history_size=5,
                   n_sigmas=3.0,
                   tau=0.4,
                   reset=False):
    """
    Runtime-friendly filter: median/MAD spike gate + 1st-order IIR low-pass.

    Call once per sample.

    Args:
        x: scalar or 1D array (current sample)
        dt: sample period (seconds)
        history_size: trailing window for spike gate (>=3)
        n_sigmas: outlier threshold (2.5–4.0 typical)
        tau: low-pass time constant in seconds (0.3–0.6 works well at 5 Hz)
        reset: if True, resets internal state

    Returns:
        y: filtered output (same shape as x)
        x_gated: sample after spike gating
        is_outlier: boolean mask (True where x was gated)
    """
    x = np.asarray(x, dtype=float).reshape(-1)
    dim = x.size

    # ---- persistent state ----
    if reset or not hasattr(robust_lowpass, "hist"):
        robust_lowpass.hist = np.tile(x, (history_size, 1))
        robust_lowpass.y = x.copy()

    hist = robust_lowpass.hist
    y = robust_lowpass.y

    # ---- update history (trailing window) ----
    hist[1:] = hist[:-1]
    hist[0] = x

    # ---- robust spike gate ----
    med = np.median(hist, axis=0)
    mad = np.median(np.abs(hist - med), axis=0)
    sigma = 1.4826 * mad

    xg = x.copy()
    is_outlier = np.zeros(dim, dtype=bool)

    valid = sigma > 1e-12
    thr = n_sigmas * sigma

    is_outlier[valid] = np.abs(x[valid] - med[valid]) > thr[valid]
    xg[is_outlier] = med[is_outlier]

    # ---- low-pass IIR ----
    alpha = dt / (tau + dt)
    y = y + alpha * (xg - y)

    # store state
    robust_lowpass.hist = hist
    robust_lowpass.y = y

    return y.copy(), xg.copy(), is_outlier.copy()

def lowpass_filter(x, fs, cutoff=1.0, order=2, axis=0):
    """
    Zero-phase Butterworth low-pass filter for offline/batch data (e.g. plotting).

    Args:
        x: array of samples, filtered along `axis`
        fs: sample rate (Hz) of x along `axis`
        cutoff: corner frequency (Hz)
        order: filter order
        axis: axis along which to filter

    Returns:
        Filtered array, same shape as x. Returns a copy of x unchanged if fs/cutoff
        or the data length make filtering ill-defined (e.g. too few samples).
    """
    x = np.asarray(x, dtype=float)
    nyq = 0.5 * fs
    if not np.isfinite(nyq) or nyq <= cutoff:
        return x.copy()
    b, a = butter(order, cutoff / nyq, btype='low')
    padlen = 3 * max(len(a), len(b))
    if x.shape[axis] <= padlen:
        return x.copy()
    return filtfilt(b, a, x, axis=axis)

def savgol_lowpass_filter(x, fs, cutoff=1.0, polyorder=3, axis=0):
    """
    Savitzky-Golay (windowed polynomial fit) low-pass filter for offline/batch data.
    Non-causal by construction (each point uses samples on both sides), so it is
    inherently zero-phase without needing a separate forward/backward pass.

    `cutoff` is translated to a window length using the Savitzky-Golay equivalent
    -3dB bandwidth relation (Schafer, "What Is a Savitzky-Golay Filter?", 2011):
        cutoff_norm (cycles/sample) ~= (polyorder + 1) / (3.2 * window_length - 4.6)

    Args:
        x: array of samples, filtered along `axis`
        fs: sample rate (Hz) of x along `axis`
        cutoff: approximate corner frequency (Hz)
        polyorder: polynomial order fit within each window
        axis: axis along which to filter

    Returns:
        Filtered array, same shape as x. Returns a copy of x unchanged if fs/cutoff
        or the data length make filtering ill-defined (e.g. too few samples).
    """
    x = np.asarray(x, dtype=float)
    if not np.isfinite(fs) or fs <= 0 or not np.isfinite(cutoff) or cutoff <= 0:
        return x.copy()
    cutoff_norm = cutoff / fs
    window_length = int(round(((polyorder + 1) / cutoff_norm + 4.6) / 3.2))
    window_length = max(window_length, polyorder + 2)
    if window_length % 2 == 0:
        window_length += 1
    if x.shape[axis] <= window_length:
        return x.copy()
    return savgol_filter(x, window_length, polyorder, axis=axis, mode='interp')

def getValidTimeInd(time, tol=100):

    time = np.asarray(time)
    n = len(time)
    if n == 0:
        return np.zeros(0, dtype=bool)
    dt = np.diff(time)
    ind = np.ones(n, dtype=bool)

    # Remove duplicate data
    dup = dt == 0
    ind[1:] &= ~dup            

    # Estimate nominal sample interval
    good_dt = dt[(dt > 0) & (dt < tol)]
    if len(good_dt):
        dt_med = np.median(good_dt)
    else:
        dt_med = 1.0

    # Reject timestamps from the wrong time domain (assumption: median time is good)
    t_med = np.median(time[ind])
    T = dt_med * n
    
    bad_time = (np.abs(time - t_med) > T)
    ind[bad_time] = False
    return ind

class logPlot:
    def __init__(self, show=False, save=False, format='svg', log=None):
        self.show = show
        self.save = save
        self.format = format
        self.d = 1
        self.residual = False
        self.timestamp = False
        self.xAxisSample = False
        self.showGnss2 = False
        self.showReference = False
        self.showUcal = False
        self.gnssVelFilterMode = 0
        self.gnssFixFilter = True   # Plot only GNSS samples with a valid 3D position fix
        self.utcTime = False
        self.enableLegends = False  # Enable interactive legends
        if self.enableLegends:
            self.legends = InteractiveLegend()
        if log:
            self.setLog(log)
        else:
            self.log = None
        self.refLla = np.zeros(3)

            
    def setup_and_wire_legend(self):
        if self.enableLegends:
            self.legends.setup_and_wire()
        
    def legends_add(self, l):
        if self.enableLegends:
            self.legends.add(l)

    def setLog(self, log):
        self.log = log
        self.directory = log.directory
        self.setActiveSerials(self.log.serials)
        if len(self.log.data[0, DID_INS_2]):
            setGpsWeek(self.log.data[0, DID_INS_2]['week'][-1])

        rlla = np.zeros(3)

        for did, field in (
            (DID_FLASH_CONFIG, 'refLla'),
            (DID_GNSS1_POS,    'lla'),
            (DID_GNSS2_POS,    'lla'),
        ):
            arr = self.log.data[0, did]
            if len(arr):
                lla = arr[field][-1]
                if not np.allclose(lla, 0, atol=1e-12):
                    rlla = lla  # keep updating; last non-zero wins

        if not np.allclose(rlla, 0, atol=1e-12):
            self.refLla = rlla

    def setDownSample(self, dwns):
        self.d = dwns

    def enableResidualPlot(self, enable):
        self.residual = enable

    def enableTimestamp(self, enable):
        self.timestamp = enable

    def enableXAxisSample(self, enable):
        self.xAxisSample = enable

    def enableGnss2(self, enable):
        self.showGnss2 = enable

    def enableReference(self, enable):
        self.showReference = enable

    def enableUcal(self, enable):
        self.showUcal = enable

    def setgnssVelFilterMode(self, filterMode):
        self.gnssVelFilterMode = filterMode

    def enableUtcTime(self, enable):
        self.utcTime = enable
        setShowUtcTime(enable)        

    def setRefLla(self, lla):
        self.refLla = lla

    def setActiveSerials(self, serials):
        self.active_devs = []
        self.active_devs_no_ref = []
        for d, ser in enumerate(self.log.serials):
            if ser in serials:
                self.active_devs.append(d)
                if ser != 'Ref INS':
                    self.active_devs_no_ref.append(d)

    def configureSubplot(self, ax, title, ylabel='', xlabel=''):
        ax.set_title(title)
        ax.set_ylabel(ylabel)
        ax.set_xlabel(xlabel)

    def _aggregate_allan_metric(self, values_by_axis_sensor, include_std=False):
        values = np.asarray([v for values in values_by_axis_sensor for v in values], dtype=float)
        if not values.size:
            return float('nan')
        if include_std:
            return np.mean(values) + np.std(values)
        return np.mean(values)

    def saveAllanDeviationYaml(self, sensor, metric, included_devs, n_slots, axis_labels, sum_bi, bi_units, sum_rw, rw_field, rw_units):
        """Merge the per-device, per-axis bias instability (BI) and random walk (ARW for gyro, VRW
        for accel) values shown in each allanDeviationPqr()/allanDeviationAcc() subplot title into
        allan_deviation.yaml, adjacent to the log files. Keyed by device serial number at the top
        level, with 'gyroscope'/'accelerometer' as siblings underneath, so a gyro pass and an accel
        pass on the same log merge into one entry per device rather than overwriting each other --
        reads the existing file first and only replaces this call's own (device, sensor, metric)
        leaf, leaving everything else (other devices, the sensor's other metric, the other sensor)
        as-is. Includes hdw_version/hdw_variant/imu_type, matching the convention in
        temperature_calibration.py's savePerformanceData() (see IMU_TYPE_BY_HDW_VARIANT above).

        metric is 'combined' (allanDeviationPqr()/allanDeviationAcc() called on DID_IMU, the
        device's already sensor-fused single stream) or 'individual' (called on DID_IMUS, the raw
        per-IMU-slot stream, via allanDeviationImusPqr()/allanDeviationImusAcc()) -- the two are
        genuinely different data sources, not a value and its derived average, so each call writes
        only its own metric key.

        Per sensor: 'units': {'bi': ..., 'arw' or 'vrw': ...}, plus whichever of
        'combined'/'individual' this call populates:
          - 'combined': bi/arw (or vrw) are each a 3-element list, one value per axis.
          - 'individual': bi/arw (or vrw) are each a list of 3 axis entries, each itself a list of
            one value per IMU slot -- i.e. individual['bi'][axis_idx][slot].

        sum_bi/sum_rw are indexed [axis_idx][slot] -> list of one value per device, in
        included_devs order (same shape previously used for this function's now-removed CSV
        export); for metric='combined', slots beyond the first (there is normally only one, DID_IMU
        being a single stream) are averaged together defensively.
        """
        yaml_fname = os.path.join(self.directory, 'allan_deviation.yaml')
        with _fileLock(yaml_fname):
            self._mergeAllanDeviationYaml(yaml_fname, sensor, metric, included_devs, n_slots, axis_labels, sum_bi, bi_units, sum_rw, rw_field, rw_units)

    def _mergeAllanDeviationYaml(self, yaml_fname, sensor, metric, included_devs, n_slots, axis_labels, sum_bi, bi_units, sum_rw, rw_field, rw_units):
        """The actual read-merge-write for saveAllanDeviationYaml(), run while its file lock is
        held."""
        data = {}
        if os.path.exists(yaml_fname):
            with open(yaml_fname, 'r') as f:
                data = yaml.safe_load(f) or {}

        for idx, d in enumerate(included_devs):
            hdw_data = self.getData(d, DID_DEV_INFO, 'hardwareVer')
            variant_data = self.getData(d, DID_DEV_INFO, 'hardwareVariant')
            if len(hdw_data) == 0 or len(variant_data) == 0:
                continue
            # hardwareVer is only [major, minor, pcb_rev] (3 elements) -- the IMU population/variant
            # id is a separate DID_DEV_INFO field, hardwareVariant, not a 4th hardwareVer entry.
            hdw_version = [int(x) for x in hdw_data[-1]]
            hdw_variant = int(variant_data[-1])
            imu_type = imuTypesForHdwVariant(hdw_variant, n_slots, hdw_major=hdw_version[0])

            device_node = data.setdefault(str(int(self.log.serials[d])), {})
            device_node['hdw_version'] = hdw_version
            device_node['hdw_variant'] = hdw_variant
            # 'combined' (DID_IMU) is always a single already-fused stream (n_slots=1), while
            # 'individual' (DID_IMUS) reflects the device's true physical slot count -- keep
            # whichever call has produced the longer (more informative) imu_type list so a later
            # 'combined' pass doesn't downgrade it back to 1 entry.
            if len(imu_type) >= len(device_node.get('imu_type', [])):
                device_node['imu_type'] = imu_type

            has_data = False
            if metric == 'individual':
                metric_bi, metric_rw = [], []
                for axis_idx in range(len(axis_labels)):
                    axis_bi, axis_rw = [], []
                    for slot in range(n_slots):
                        bi_list = sum_bi[axis_idx][slot]
                        rw_list = sum_rw[axis_idx][slot]
                        if idx < len(bi_list) and idx < len(rw_list):
                            axis_bi.append(float(bi_list[idx]))
                            axis_rw.append(float(rw_list[idx]))
                    metric_bi.append(axis_bi)
                    metric_rw.append(axis_rw)
                    has_data = has_data or bool(axis_bi)
            else:  # 'combined'
                metric_bi, metric_rw = [], []
                for axis_idx in range(len(axis_labels)):
                    axis_bi, axis_rw = [], []
                    for slot in range(n_slots):
                        bi_list = sum_bi[axis_idx][slot]
                        rw_list = sum_rw[axis_idx][slot]
                        if idx < len(bi_list) and idx < len(rw_list):
                            axis_bi.append(float(bi_list[idx]))
                            axis_rw.append(float(rw_list[idx]))
                    if axis_bi:
                        has_data = True
                        metric_bi.append(float(np.mean(axis_bi)))
                        metric_rw.append(float(np.mean(axis_rw)))
                    else:
                        metric_bi.append(None)
                        metric_rw.append(None)

            if has_data:
                sensor_node = device_node.setdefault(sensor, {})
                sensor_node['units'] = {'bi': bi_units, rw_field: rw_units}
                sensor_node[metric] = {'bi': metric_bi, rw_field: metric_rw}

        self._updateHardwareVariantAverages(data)

        with open(yaml_fname, 'w') as f:
            yaml.dump(data, f, sort_keys=False, default_flow_style=False)

    def _updateHardwareVariantAverages(self, data):
        """Recompute data['hardware_variant_summary'] from every per-serial device entry currently
        in the allan_deviation.yaml data (not just the devices this particular
        saveAllanDeviationYaml() call just touched), grouped by hdw_variant. Devices of the same
        hardware variant carry the same physical IMU part(s) (see IMU_TYPE_BY_HDW_VARIANT), so
        averaging within a variant is meaningful; devices of different variants are never mixed.

        For each variant, sensor ('gyroscope'/'accelerometer'), and axis:
          - 'combined': mean of each device's own 'combined' BI/ARW(or VRW) value -- one sample per
            device (its already sensor-fused reading).
          - 'individual': mean across every (device, IMU slot) 'individual' BI/ARW(or VRW) value --
            one sample per physical gyroscope/accelerometer of that variant.
        Accelerometer's random-walk figure is 'vrw' (velocity random walk) throughout, at both the
        per-device and this per-variant level; gyroscope's is 'arw' throughout. Accelerometer also
        falls back to the legacy 'rw' key (saveAllanDeviationYaml()'s field name before it was
        renamed to 'vrw') when reading a device entry that predates the rename and hasn't been
        rewritten since, so recomputing this summary doesn't silently drop those devices' figures.
        """
        summary = {}
        for serial_key, device in data.items():
            if serial_key == 'hardware_variant_summary' or not isinstance(device, dict):
                continue
            variant = device.get('hdw_variant')
            if variant is None:
                continue
            variant_node = summary.setdefault(str(variant), {})

            for sensor, rw_field_candidates, dst_rw_field in (('gyroscope', ('arw',), 'arw'), ('accelerometer', ('vrw', 'rw'), 'vrw')):
                sensor_data = device.get(sensor)
                if not sensor_data:
                    continue
                sensor_summary = variant_node.setdefault(sensor, {
                    'combined':   {'bi': [[], [], []], dst_rw_field: [[], [], []]},
                    'individual': {'bi': [[], [], []], dst_rw_field: [[], [], []]},
                })

                combined = sensor_data.get('combined')
                if combined:
                    src_rw_field = next((f for f in rw_field_candidates if f in combined), rw_field_candidates[0])
                    for axis_idx in range(3):
                        if axis_idx < len(combined.get('bi', [])) and combined['bi'][axis_idx] is not None:
                            sensor_summary['combined']['bi'][axis_idx].append(combined['bi'][axis_idx])
                        rw_axis = combined.get(src_rw_field, [])
                        if axis_idx < len(rw_axis) and rw_axis[axis_idx] is not None:
                            sensor_summary['combined'][dst_rw_field][axis_idx].append(rw_axis[axis_idx])

                individual = sensor_data.get('individual')
                if individual:
                    src_rw_field = next((f for f in rw_field_candidates if f in individual), rw_field_candidates[0])
                    for axis_idx in range(3):
                        if axis_idx < len(individual.get('bi', [])):
                            sensor_summary['individual']['bi'][axis_idx].extend(individual['bi'][axis_idx])
                        if axis_idx < len(individual.get(src_rw_field, [])):
                            sensor_summary['individual'][dst_rw_field][axis_idx].extend(individual[src_rw_field][axis_idx])

        # Collapse the collected per-axis sample lists into means (None where a variant/sensor/axis
        # has no samples at all, rather than crashing or reporting a misleading 0).
        for variant_node in summary.values():
            for sensor_summary in variant_node.values():
                for metric_data in sensor_summary.values():
                    for field, per_axis in metric_data.items():
                        metric_data[field] = [float(np.mean(v)) if v else None for v in per_axis]

        data['hardware_variant_summary'] = summary

    def saveFigJoinAxes(self, ax, axs, fig, name, sizeInches=[]):
        self.saveFig(fig, name, sizeInches)
        self.joinFigXAxes(ax,axs)
        return ax

    def saveFig(self, fig, name, sizeInches=[]):
        if self.save:
            restoreSize = fig.get_size_inches()
            if not sizeInches:
                if self.format == 'png':     # Increase size/resolution for saved png
                    sizeInches = [16,11]
                    # sizeInches = [20,14]
                else: # svg or png
                    sizeInches = [11,8]
            fig.set_size_inches(sizeInches)
            directory = os.path.dirname(self.directory + '/figures/')
            if not os.path.exists(directory):
                os.makedirs(directory)

            fig.savefig(os.path.join(directory + "/" + name + '.' + self.format), bbox_inches='tight')
            fig.set_size_inches(restoreSize)

    def getDidName(self, did):
        if not hasattr(self, '_did_name_map'):
            self._did_name_map = {v: k for k, v in globals().items() if k.startswith('DID_') and isinstance(v, int)}
        return self._did_name_map.get(did, 'DID_UNKNOWN(%d)' % did)

    def getData(self, dev, DID, field, removeLeadingZeros=0, downsample=True):
        try:
            d = self.d if downsample else 1
            if d == 1:
                data = self.log.data[dev, DID][field]   # view (no copy)
            else:
                data = self.log.data[dev, DID][field][::d]
            if removeLeadingZeros:
                data = data.copy()
                # Copy the first nonzero data entry to leading zeros
                # (e.g. first position initialized from GNSS to the initial default position in AHRS)
                startIdx = np.nonzero(data)[0][0]
                data[0:startIdx] = data[startIdx]
            return data
        except:
            return np.array([])

    def getGpsTowOffsetValue(self, dev):
        # Single representative towOffset (GPS time of week minus local time since boot).
        # Zero entries are logged before the GPS PPS time sync is established and are ignored.
        # Returns 0.0 when no time sync ever happened.
        towOffset = np.concatenate([
            np.asarray(self.getData(dev, did, 'towOffset'), dtype=float).ravel()
            for did in (DID_GNSS1_POS, DID_GNSS2_POS)
        ])
        towOffset = towOffset[towOffset != 0]
        if towOffset.size == 0:
            return 0.0
        return float(np.median(towOffset))

    def getGnssTowRange(self, dev):
        # [first, last] GPS time of week (s) reported by the GNSS receivers, or None.
        #
        # A receiver reports local time in 'timeOfWeekMs' until it has GPS time, and a receiver
        # that never got GPS time (no fix) stays entirely in local time.  Timestamp magnitude
        # cannot tell the two apart: early in the GPS week the local time since boot can exceed
        # the time of week.  Samples with a nonzero GPS week are in the GPS time of week domain.
        # Some receivers never populate the week (e.g. GNSS data injected by ArduPilot), and then
        # the samples with a position fix are used, the fix implying GPS time.
        towRange = None
        for did in [DID_GNSS1_POS, DID_GNSS2_POS]:
            tow = np.asarray(self.getData(dev, did, 'timeOfWeekMs'), dtype=float) * 0.001
            week = np.asarray(self.getData(dev, did, 'week'))
            status = np.asarray(self.getData(dev, did, 'status'), dtype=np.uint32)
            if tow.size == 0 or week.size != tow.size or status.size != tow.size:
                continue
            if np.any(week != 0):
                hasGpsTime = week != 0
            else:
                fixType = (status & GNSS_STATUS_FIX_MASK) >> GNSS_STATUS_FIX_BIT_OFFSET
                hasGpsTime = np.isin(fixType, GNSS_STATUS_FIX_POS_VALID)
            tow = tow[hasGpsTime & (tow > 0) & (tow < 604800.0)]
            if tow.size == 0:
                continue
            tow = tow[getValidTimeInd(tow)]
            if tow.size == 0:
                continue
            if towRange is None:
                towRange = [float(np.min(tow)), float(np.max(tow))]
            else:
                towRange = [min(towRange[0], float(np.min(tow))), max(towRange[1], float(np.max(tow)))]
        return towRange

    def getTowStepOffset(self, tow, towGnss):
        # Offset recovered from the step in INS time of week at the moment the GPS time sync
        # became valid.  Time of week = local time + towOffset, so the size of the step is the
        # offset.  Returns 0.0 when no step out of the local time domain is found.
        if towGnss is None or tow.size < 3:
            return 0.0
        dt = np.diff(tow)
        if not np.any(dt > 0):
            return 0.0
        i = int(np.argmax(dt))
        # The step has to start in the local time domain and land in the GNSS time of week; a
        # plain gap in the logged data stays within one domain and must not be mistaken for it.
        span = towGnss[1] - towGnss[0]
        if tow[i] > 0.5 * towGnss[0] or abs(tow[i+1] - towGnss[0]) > span + 1.0:
            return 0.0
        nominalDt = np.delete(dt, i)
        nominalDt = nominalDt[nominalDt > 0]
        if nominalDt.size == 0:
            return 0.0
        return float(dt[i] - np.median(nominalDt))

    def getSysTimeToGpsTowOffset(self, dev):
        # Offset to add to local time since boot to get GPS time of week.
        #
        # The PPS derived towOffset is exact and is used whenever it is available.  Some logs
        # never establish the PPS time sync, leaving towOffset at zero while the GNSS receiver
        # still reports true GPS time of week in its own messages.  Then the offset comes from
        # the step in INS time of week if the log contains one, and otherwise from aligning the
        # end of the INS (local time) and GNSS (time of week) data, which is accurate to about
        # one GNSS sample period.  Returns 0.0 when there is no GPS time of week to align to.
        towOffset = self.getGpsTowOffsetValue(dev)
        if towOffset != 0.0:
            return towOffset

        towGnss = self.getGnssTowRange(dev)
        if towGnss is None:
            return 0.0

        sysTime = np.asarray(self.getData(dev, DID_INS_2, 'timeOfWeek'), dtype=float)
        sysTime = sysTime[sysTime > 0]
        if sysTime.size == 0:
            return 0.0

        towOffset = self.getTowStepOffset(sysTime, towGnss)
        if towOffset != 0.0:
            return towOffset

        # Keep only the samples that are local time, being more than the length of the log
        # below the GNSS time of week.  Nothing is left when the INS is already reporting time
        # of week, and then there is nothing to shift.
        span = towGnss[1] - towGnss[0]
        sysTime = sysTime[sysTime < towGnss[0] - span]
        if sysTime.size == 0:
            return 0.0

        # Aligning on the last sample avoids the GNSS time to first fix, which delays the
        # start of the GNSS data but not the end of it.
        towOffset = towGnss[1] - float(np.max(sysTime))
        return towOffset if towOffset > 1.0 else 0.0

    def alignTowToGnss(self, dev, tow):
        # Put a timestamp array into the same GPS time of week domain as the GNSS plots.
        #
        # DID_INS_2 'timeOfWeek' is local time since boot until the GPS time sync is valid
        # (HDW_STATUS_GNSS_TIME_OF_WEEK_VALID), so a log can be entirely local time, entirely
        # GPS time of week, or switch from one to the other part way through.  Each sample is
        # assigned to whichever of the two domains puts it closest to the GNSS time of week.
        tow = np.array(tow, dtype=float)    # copy: never modify the log data in place
        if tow.size == 0:
            return tow

        towGnss = self.getGnssTowRange(dev)
        towOffset = self.getSysTimeToGpsTowOffset(dev)
        if towGnss is None or abs(towOffset) <= 1.0:
            # No GPS time of week to align to, or the two time domains are indistinguishable
            # (the offset is the time since boot at the first sync, always well over a second).
            # The offset is negative after a GPS week rollover if the device booted before it.
            return tow

        towGnssMid = 0.5 * (towGnss[0] + towGnss[1])
        isSysTime = np.abs(tow + towOffset - towGnssMid) < np.abs(tow - towGnssMid)
        tow[isSysTime] += towOffset
        return tow

    def getInsTime(self, dev, removeLeadingZeros=0):
        # INS time of week, aligned with the GNSS time of week and converted to UTC if enabled
        tow = self.getData(dev, DID_INS_2, 'timeOfWeek', removeLeadingZeros)
        return getTimeFromGpsTow(self.alignTowToGnss(dev, tow))

    def getSensorTime(self, dev, did, field='time'):
        # Sensor timestamps are local time since boot: shift them into the GPS time of week
        time = np.asarray(self.getData(dev, did, field), dtype=float)
        if time.size == 0:
            return time
        return getTimeFromGpsTow(time + self.getSysTimeToGpsTowOffset(dev))

    def getGnssValidInd(self, dev, did, n=None):
        # Index of the samples holding a usable GNSS solution: a fix type that includes a 3D
        # position, and the receiver's own FIX_OK flag (the solution is within its DOP and
        # accuracy limits).
        #
        # While the solution is still converging a receiver reports a nonzero position that can
        # be hundreds of metres out, which a 'lla != 0' test does not reject.  Set
        # self.gnssFixFilter = False to plot those samples anyway.
        status = np.asarray(self.getData(dev, did, 'status'), dtype=np.uint32)
        if not self.gnssFixFilter:
            return np.ones(status.size if n is None else n, dtype=bool)
        if status.size == 0:
            return np.zeros(0 if n is None else n, dtype=bool)
        fixType = (status & GNSS_STATUS_FIX_MASK) >> GNSS_STATUS_FIX_BIT_OFFSET
        ind = np.isin(fixType, GNSS_STATUS_FIX_POS_VALID)

        # The FIX_OK flag is only used when the receiver populates it.  The GPX GNSS firmware
        # reports a good solution (3D fix, low DOP, small accuracy estimates) without ever
        # setting the flag, and requiring it there would discard every position in the log.
        statusAll = np.asarray(self.getData(dev, did, 'status', downsample=False), dtype=np.uint32)
        if np.any(statusAll & GNSS_STATUS_FLAGS_FIX_OK):
            ind &= (status & GNSS_STATUS_FLAGS_FIX_OK) != 0

        if n is not None and ind.size != n:
            # 'status' is logged in the same message as the data, so a length mismatch means
            # the arrays came from different reads.  Leave the data alone rather than guess.
            return np.ones(n, dtype=bool)
        return ind

    def setPlotYSpanMin(self, ax, limit):
        ylim = ax.get_ylim()
        yspn = np.max([ylim[1] - ylim[0], limit])
        ylim = (np.mean(ylim)-yspn/2, np.mean(ylim)+yspn/2)
        ax.set_ylim(ylim)

    def isEmpty(self, data):
        if isinstance(data, np.ndarray):
            return data.size == 0
        elif isinstance(data, list):
            return len(data) == 0
        else:
            return False  # Or raise an error if unexpected types are unacceptable

    def joinFigXAxes(self, ax1, ax2):
        if ax2 is None:
            return

        # Ensure ax1 and ax2 are at least 1-dimensional numpy arrays
        ax1 = np.atleast_1d(ax1)
        ax2 = np.atleast_1d(ax2)

        # Flatten the arrays to handle all axes in one loop
        ax1_flat = ax1.flatten()
        ax2_flat = ax2.flatten()

        # Access the shared x-axis GrouperView
        shared_x_axes = ax1_flat[0].get_shared_x_axes()

        # Explicitly share the x-axis across all axes
        for a in ax1_flat:
            for b in ax2_flat:
                if b not in shared_x_axes.get_siblings(a):
                    a.sharex(b)

    def posNED(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(4, (2 if self.residual else 1), sharex=True, squeeze=False)
        self.configureSubplot(ax[0,0], 'North', 'm')
        self.configureSubplot(ax[1,0], 'East', 'm')
        self.configureSubplot(ax[2,0], 'Down', 'm')
        self.configureSubplot(ax[3,0], 'Distance from start',  'm')
        fig.suptitle('INS NED - ' + os.path.basename(os.path.normpath(self.log.directory)))
        refLla = None
        refTime = None
        refNed = None
        sumDelta = None
        sumCount = 1
        if self.residual:
            self.configureSubplot(ax[0,1], 'North Residual', 'm')
            self.configureSubplot(ax[1,1], 'East Residual',  'm')
            self.configureSubplot(ax[2,1], 'Down Residual',  'm')
            self.configureSubplot(ax[3,1], 'Distance Residual',  'm')
            # Use 'Ref INS' if available
            for d in self.active_devs:
               if self.log.serials[d] == 'Ref INS':
                    refLla = self.getData(d, DID_INS_2, 'lla', True)
                    if len(refLla) == 0:
                        # No position data: AHRS?
                        continue
                    refTime = self.getInsTime(d, True)
                    refLla = refLla[0]
                    continue
            # If 'Ref INS' is not available, use GNSS as reference
            if refTime is None or refLla is None:
                for d in self.active_devs:
                    lla = self.getData(d, DID_GNSS1_POS, 'lla', True)
                    if len(lla) == 0:
                        # No position data: AHRS?
                        continue
                    refTime = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs', True))
                    ind = getValidTimeInd(refTime) & (lla[:,0] != 0) & \
                          self.getGnssValidInd(d, DID_GNSS1_POS, len(lla))
                    if not np.any(ind):
                        continue
                    refLla = lla[ind][0]    # NED origin: the first position with a valid fix
                    refNed = lla2ned(refLla, lla[ind])
                    refTime = refTime[ind]
                    continue

        for d in self.active_devs:
            lla = self.getData(d, DID_INS_2, 'lla', True)
            if len(lla) == 0:
                # No position data: AHRS?
                continue
            if refLla is None:
                refLla = lla[0]
            time = self.getInsTime(d, True)
            ind = getValidTimeInd(time) & (lla[:,0] != 0)
            ned = lla2ned(refLla, lla[ind,:])
            time = time[ind]
            dist = np.sqrt(np.sum((ned - ned[0,:])**2, axis = 1))

            ax[0,0].plot(time, ned[:,0], label=self.log.serials[d])
            ax[1,0].plot(time, ned[:,1])
            ax[2,0].plot(time, ned[:,2])
            ax[3,0].plot(time, dist)

            if (np.shape(self.active_devs)[0]==1 or SHOW_GNSS_W_INS):
                timeGNSS = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs', True))
                gnss1Lla = self.getData(d, DID_GNSS1_POS, 'lla', True)

                if not self.isEmpty(timeGNSS) and not self.isEmpty(gnss1Lla):
                    ind = getValidTimeInd(timeGNSS) & (gnss1Lla[:,0] != 0) & \
                          self.getGnssValidInd(d, DID_GNSS1_POS, len(gnss1Lla))
                    timeGNSS = timeGNSS[ind]
                    nedGnss1 = lla2ned(refLla, gnss1Lla[ind])
                    ax[0,0].plot(timeGNSS, nedGnss1[:, 0], label=("%s GNSS1" % (self.log.serials[d])))
                    ax[1,0].plot(timeGNSS, nedGnss1[:, 1])
                    ax[2,0].plot(timeGNSS, nedGnss1[:, 2])

            if (np.shape(self.active_devs)[0]==1 or (SHOW_GNSS_W_INS and self.showGnss2)):
                timeGNSS = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_POS, 'timeOfWeekMs', True))
                gnss2Lla = self.getData(d, DID_GNSS2_POS, 'lla', True)
                if not self.isEmpty(timeGNSS) and not self.isEmpty(gnss2Lla):
                    ind = getValidTimeInd(timeGNSS) & (gnss2Lla[:,0] != 0) & \
                          self.getGnssValidInd(d, DID_GNSS2_POS, len(gnss2Lla))
                    timeGNSS = timeGNSS[ind]
                    nedGnss2 = lla2ned(refLla, gnss2Lla[ind])
                    ax[0,0].plot(timeGNSS, nedGnss2[:, 0], label=("%s GNSS2" % (self.log.serials[d])))
                    ax[1,0].plot(timeGNSS, nedGnss2[:, 1])
                    ax[2,0].plot(timeGNSS, nedGnss2[:, 2])

            if self.residual and not (refTime is None) and self.log.serials[d] != 'Ref INS': 
                intNed = np.empty_like(refNed)
                for i in range(3):
                    intNed[:,i] = np.interp(refTime, time, ned[:,i], right=np.nan, left=np.nan)
                resNed = intNed - refNed
                resDist = np.sqrt(np.sum(resNed**2, axis = 1))
                ax[0,1].plot(refTime, resNed[:,0], label=self.log.serials[d])
                ax[1,1].plot(refTime, resNed[:,1])
                ax[2,1].plot(refTime, resNed[:,2])
                ax[3,1].plot(refTime, resDist)

        self.legends_add(ax[0,0].legend(ncol=2))
        if self.residual: 
            self.legends_add(ax[0,1].legend(ncol=2))
            for i in range(3):
                self.setPlotYSpanMin(ax[i,1], 1.0)
        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'posNED')

    def nedAnnotateTimestamp(self, ax, time, east, north, textOffset=(0.0, 0.0)):
        ax.annotate('%.1f' % time, xy=(east, north), xycoords='data', xytext=textOffset, textcoords='offset points')

    def drawNEDMapArrow(self, ax, time, ned, heading):
        # arrowLen = 0.2
        # arrowWid = arrowLen/2
        # arrows = np.array([arrowLen * 0.7 * np.cos(heading), arrowLen * 0.7 * np.sin(heading)]).T

        markersize = 10
        downsample = 6
        len = np.shape(heading)[0]
        for i in range(1, len, downsample):
            # ax.arrow(ned[i,1], ned[i,0], arrows[i,1], arrows[i,0], head_width=arrowWid, head_length=arrowLen, length_includes_head=True, fc='k', ec='k')
            east = ned[i,1]
            north = ned[i,0]
            ax.plot(east, north, marker=(3, 0, -heading[i]*(180.0/np.pi)), color='g', markersize=markersize, linestyle='None')
            ax.plot(east, north, marker=(2, 0, -heading[i]*(180.0/np.pi)), color='k', markersize=markersize, linestyle='None')

            if self.timestamp:
                self.nedAnnotateTimestamp(ax, time[i], east, north, textOffset=(3.5, 3.5))

    def posNEDMap(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        
        ax = fig.subplots(1,1)
        ax.set_xlabel('East (m)')
        ax.set_ylabel('North (m)')
        fig.suptitle('NED Map - ' + os.path.basename(os.path.normpath(self.log.directory)))
        refLla = None
        for d in self.active_devs:
            lla = self.getData(d, DID_INS_2, 'lla', True)
            if len(lla) == 0:
                continue
            if refLla is None:
                refLla = lla[0]
            ins2Lla = self.getData(d, DID_INS_2, 'lla', True)
            if self.isEmpty(ins2Lla):
                continue
            ned = lla2ned(refLla, ins2Lla)
            euler = quat2euler(self.getData(d, DID_INS_2, 'qn2b', True))
            ax.plot(ned[:,1], ned[:,0], label=self.log.serials[d])

            if (np.shape(self.active_devs)[0]==1 or SHOW_GNSS_W_INS):
                if (np.shape(self.active_devs)[0]==1):
                    time = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek', True), True)
                    self.drawNEDMapArrow(ax, time, ned, euler[:, 2])

                lla1 = self.getData(d, DID_GNSS1_POS, 'lla', True)
                if len(lla1):
                    time = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs'))
                    ind = getValidTimeInd(time) & (lla1[:,0] != 0)
                    nedGnss1 = lla2ned(refLla, lla1[ind])
                    ax.plot(nedGnss1[:, 1], nedGnss1[:, 0], label=("%s GNSS1" % (self.log.serials[d])))

                if self.showGnss2 or len(lla1) == 0:
                    lla2 = self.getData(d, DID_GNSS2_POS, 'lla', True)
                    if len(lla2):
                        time = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_POS, 'timeOfWeekMs'))
                        ind = getValidTimeInd(time) & (lla2[:,0] != 0)
                        nedGnss2 = lla2ned(refLla, lla2[ind])
                        ax.plot(nedGnss2[:, 1], nedGnss2[:, 0], label=("%s GNSS2" % (self.log.serials[d])))

        ax.set_aspect('equal', 'datalim')
        self.legends_add(ax.legend(ncol=2))
        ax.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, None, fig, 'posNEDMap')

    def gnssPosNEDMap(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(1,1)
        ax.set_xlabel('East (m)')
        ax.set_ylabel('North (m)')
        fig.suptitle('GNSS NED Map - ' + os.path.basename(os.path.normpath(self.log.directory)))
        refLla = None
        for d in self.active_devs:
            lla1 = self.getData(d, DID_GNSS1_POS, 'lla')
            if len(lla1) == 0:
                continue
            if refLla is None:
                refLla = lla1[-1]

            time = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs'))
            lla1 = self.getData(d, DID_GNSS1_POS, 'lla')
            if len(lla1):
                ind = getValidTimeInd(time) & (lla1[:,0] != 0) & \
                      self.getGnssValidInd(d, DID_GNSS1_POS, len(lla1))
                nedGnss1 = lla2ned(refLla, lla1[ind])
                ax.plot(nedGnss1[:, 1], nedGnss1[:, 0], label=("%s" % (self.log.serials[d])))

            if self.timestamp:
                lasttime = 0
                for time, east, north in zip(time, nedGnss1[:, 1], nedGnss1[:, 0]):
                    if time - lasttime > 5:
                        lasttime = time
                        # ax.annotate('%.1f' % time, xy=(east, north), textcoords='data')
                        self.nedAnnotateTimestamp(ax, time, east, north)


            if self.showGnss2:
                gnss2Lla = self.getData(d, DID_GNSS2_POS, 'lla')
                if not self.isEmpty(gnss2Lla):
                    time = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_POS, 'timeOfWeekMs'))
                    ind = getValidTimeInd(time) & (gnss2Lla[:,0] != 0) & \
                          self.getGnssValidInd(d, DID_GNSS2_POS, len(gnss2Lla))
                    nedGnss2 = lla2ned(refLla, gnss2Lla[ind])
                    ax.plot(nedGnss2[:, 1], nedGnss2[:, 0], label=("%s GNSS2" % (self.log.serials[d])))

        ax.set_aspect('equal', 'datalim')
        self.legends_add(ax.legend(ncol=2))
        ax.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, None, fig, 'gnssPosNEDMap')

    def posLLA(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(3,1, sharex=True)
        self.configureSubplot(ax[0], 'Latitude', 'deg')
        self.configureSubplot(ax[1], 'Longitude', 'deg')
        self.configureSubplot(ax[2], 'Altitude', 'm')
        fig.suptitle('INS LLA - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            time = self.getInsTime(d)
            lla = self.getData(d, DID_INS_2, 'lla', True)
            if len(lla) == 0 or len(time) == 0 or len(lla) != len(time):
                continue
            ax[0].plot(time, lla[:,0], label=self.log.serials[d])
            ax[1].plot(time, lla[:,1])
            ax[2].plot(time, lla[:,2])

            if (np.shape(self.active_devs)[0]==1):
                timeGNSS1 = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs'))
                if len(timeGNSS1):
                    lla1 = self.getData(d, DID_GNSS1_POS, 'lla')
                    ind = getValidTimeInd(timeGNSS1) & (lla1[:,0] != 0) & \
                          self.getGnssValidInd(d, DID_GNSS1_POS, len(lla1))
                    ax[0].plot(timeGNSS1[ind], lla1[ind, 0], label='GNSS1')
                    ax[1].plot(timeGNSS1[ind], lla1[ind, 1])
                    ax[2].plot(timeGNSS1[ind], lla1[ind, 2], label='GNSS1')

                timeGNSS2 = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_POS, 'timeOfWeekMs'))
                if len(timeGNSS2):
                    lla2 = self.getData(d, DID_GNSS2_POS, 'lla')
                    ind = getValidTimeInd(timeGNSS2) & (lla2[:,0] != 0) & \
                          self.getGnssValidInd(d, DID_GNSS2_POS, len(lla2))
                    ax[0].plot(timeGNSS2[ind], lla2[ind, 0], label='GNSS2')
                    ax[1].plot(timeGNSS2[ind], lla2[ind, 1])
                    ax[2].plot(timeGNSS2[ind], lla2[ind, 2], label='GNSS2')

                timeBaro = self.getSensorTime(d, DID_BAROMETER)
                ax[2].plot(timeBaro, self.getData(d, DID_BAROMETER, 'mslBar'), label='Baro')

        self.legends_add(ax[0].legend(ncol=2))
        self.legends_add(ax[2].legend(ncol=2))
        for a in ax:
            a.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'insLLA')

    def gnssLLA(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(3,1, sharex=True)
        self.configureSubplot(ax[0], 'Latitude', 'deg')
        self.configureSubplot(ax[1], 'Longitude', 'deg')
        self.configureSubplot(ax[2], 'Altitude', 'm')
        fig.suptitle('GNSS LLA - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            time1 = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs'))
            if len(time1):
                lla1 = self.getData(d, DID_GNSS1_POS, 'lla')
                ind = getValidTimeInd(time1) & (lla1[:,0] != 0) & \
                      self.getGnssValidInd(d, DID_GNSS1_POS, len(lla1))
                ax[0].plot(time1[ind], lla1[ind,0], label=('%s GNSS1' % self.log.serials[d]))
                ax[1].plot(time1[ind], lla1[ind,1])
                ax[2].plot(time1[ind], lla1[ind,2])

            time2 = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_POS, 'timeOfWeekMs'))
            if (len(time2) and (self.showGnss2 or len(time1) == 0)):
                lla2 = self.getData(d, DID_GNSS2_POS, 'lla')
                ind = getValidTimeInd(time2) & (lla2[:,0] != 0) & \
                      self.getGnssValidInd(d, DID_GNSS2_POS, len(lla2))
                ax[0].plot(time2[ind], lla2[ind,0], label=('%s GNSS2' % self.log.serials[d]))
                ax[1].plot(time2[ind], lla2[ind,1])
                ax[2].plot(time2[ind], lla2[ind,2])

        self.legends_add(ax[0].legend(ncol=2))
        for a in ax:
            a.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'gnssLLA')

    def getGnssPosNED(self, device, did, refLla):
        gnssTime = getTimeFromGpsTowMs(self.getData(device, did, 'timeOfWeekMs'))
        gnssLla = self.getData(device, did, 'lla')
        if self.isEmpty(gnssLla):
            return [[], []]
        ind = getValidTimeInd(gnssTime) & (gnssLla[:,0] != 0) & \
              self.getGnssValidInd(device, did, len(gnssLla))
        gnssNed = lla2ned(refLla, gnssLla)
        return [gnssTime[ind], gnssNed[ind]]

    def gnssPosNED(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(4, (2 if self.residual else 1), sharex=True, squeeze=False)
        self.configureSubplot(ax[0,0], 'GNSS North', 'm')
        self.configureSubplot(ax[1,0], 'GNSS East', 'm')
        self.configureSubplot(ax[2,0], 'GNSS Down', 'm')
        self.configureSubplot(ax[3,0], 'GNSS NED Magnitude', 'm')
        fig.suptitle('GNSS NED - ' + os.path.basename(os.path.normpath(self.log.directory)))
        refLla = None
        refTime = None
        refNed = None
        sumDelta = None
        sumCount = 1

        if self.residual:
            self.configureSubplot(ax[0,1], 'North Residual (GNSS - Mean)', 'm')
            self.configureSubplot(ax[1,1], 'East Residual (GNSS - Mean)',  'm')
            self.configureSubplot(ax[2,1], 'Down Residual (GNSS - Mean)',  'm')
            self.configureSubplot(ax[3,1], 'Distance Residual (GNSS - Mean)',  'm')
            # Use 'Ref INS' if available
            for d in self.active_devs:
               if self.log.serials[d] == 'Ref INS':
                    refLlaIns = self.getData(d, DID_INS_2, 'lla', True)
                    if len(refLlaIns):
                        refLla = refLlaIns[0]
                        refTime = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek', True), True)
                        refNed = lla2ned(refLla, refLlaIns)
                    continue
            # 'Ref INS' is not available. Compute reference from average GNSS.
            if refTime is None:
                for d in self.active_devs:
                    lla1 = self.getData(d, DID_GNSS1_POS, 'lla')
                    lla2 = self.getData(d, DID_GNSS2_POS, 'lla')
                    if len(lla1):
                        ind = lla1[:,0] != 0
                        lla1 = lla1[ind,:]
                        refLla = lla1[-1]
                    elif len(lla2):
                        ind = lla2[:,0] != 0
                        lla2 = lla2[ind,:]
                        refLla = lla2[-1]

                for d in self.active_devs:
                    [gnss1Time, gnss1Ned] = self.getGnssPosNED(d, DID_GNSS1_POS, refLla)
                    if refTime is None:
                        if len(gnss1Time):
                            refTime = gnss1Time
                            refNed = np.copy(gnss1Ned)
                            sumDelta = np.zeros_like(gnss1Ned)
                    else:
                        intNed = np.empty_like(refNed)
                        for i in range(3):
                            intNed[:,i] = np.interp(refTime, gnss1Time, gnss1Ned[:,i])
                        delta = intNed - refNed
                        sumDelta += delta
                        sumCount += 1
                if refNed is not None:
                    refNed += sumDelta / sumCount

        for d in self.active_devs:
            if refLla is None:
                lla1 = self.getData(d, DID_GNSS1_POS, 'lla')
                lla2 = self.getData(d, DID_GNSS2_POS, 'lla')
                if len(lla1):
                    refLla = lla1[-1]
                elif len(lla2):
                    refLla = lla2[-1]

            [gnssTime, gnssNed] = self.getGnssPosNED(d, DID_GNSS1_POS, refLla)
            # GNSS1 may have no position with a valid fix while GNSS2 does
            hasGnss1 = not self.isEmpty(gnssNed)
            if hasGnss1:
                gnssNedNorm = np.linalg.norm(gnssNed, axis=1)
                ax[0,0].plot(gnssTime, gnssNed[:, 0], label=self.log.serials[d])
                ax[1,0].plot(gnssTime, gnssNed[:, 1])
                ax[2,0].plot(gnssTime, gnssNed[:, 2])
                ax[3,0].plot(gnssTime, gnssNedNorm)

            if (np.shape(self.active_devs)[0]==1) or self.showGnss2:
                [gnss2Time, gnss2Ned] = self.getGnssPosNED(d, DID_GNSS2_POS, refLla)
                if not self.isEmpty(gnss2Ned):
                    gnss2NedNorm = np.linalg.norm(gnss2Ned, axis=1)
                    ax[0,0].plot(gnss2Time, gnss2Ned[:, 0], label=("%s GNSS2" % (self.log.serials[d])))
                    ax[1,0].plot(gnss2Time, gnss2Ned[:, 1])
                    ax[2,0].plot(gnss2Time, gnss2Ned[:, 2])
                    ax[3,0].plot(gnss2Time, gnss2NedNorm)

            if hasGnss1 and self.residual and not (refTime is None) and self.log.serials[d] != 'Ref INS':
                intNed = np.empty_like(refNed)
                for i in range(3):
                    intNed[:,i] = np.interp(refTime, gnssTime, gnssNed[:,i], right=np.nan, left=np.nan)
                resNed = intNed - refNed
                resDist = np.linalg.norm(resNed, axis=1)
                ax[0,1].plot(refTime, resNed[:,0], label=self.log.serials[d])
                ax[1,1].plot(refTime, resNed[:,1])
                ax[2,1].plot(refTime, resNed[:,2])
                ax[3,1].plot(refTime, resDist)

        self.legends_add(ax[0,0].legend(ncol=2))
        if self.residual:
            self.legends_add(ax[0,1].legend(ncol=2))
            for i in range(3):
                self.setPlotYSpanMin(ax[i,1], 1.0)
        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'gnssPosNED')

    def getGnssVelNed(self, device, did, refLla):
        gnssTime = getTimeFromGpsTowMs(self.getData(device, did, 'timeOfWeekMs'))
        if len(gnssTime) == 0:
            return [[], []]
        ind = getValidTimeInd(gnssTime) & self.getGnssValidInd(device, did, len(gnssTime))
        status = self.getData(device, did, 'status')[0]
        gnssVelNed = None
        if (status & 0x00008000):
            gnssVelNed = self.getData(device, did, 'vel')    # NED velocity
        else:
            gnssVelEcef = self.getData(device, did, 'vel')   # ECEF velocity
            if len(gnssVelEcef) > 0:
                qe2n = quat_ecef2ned(refLla[0:2]*np.pi/180.0)
                gnssVelNed = quatConjRot(qe2n, gnssVelEcef)
                # gnssVelNed = np.copy(gnssVelEcef)   # Override to ECEF

        gnssTime = gnssTime[ind]
        gnssVelNed = gnssVelNed[ind,:]

        if gnssVelNed is not None and len(gnssVelNed) > 0:
            if self.gnssVelFilterMode == 1:
                gnssVelNed = median_filter(gnssVelNed, 5)
            elif self.gnssVelFilterMode == 2:
                gnssVelNed = regression_filter(gnssVelNed, history_size=5)
            elif self.gnssVelFilterMode == 3:
                gnssVelNed = hampel_filter(gnssVelNed, history_size=9, n_sigmas=3.0)
            elif self.gnssVelFilterMode == 4:
                gnssVelNed = robust_lowpass(gnssVelNed, dt=1.0/5.0, history_size=5, n_sigmas=3.0, tau=0.4)

        return [gnssTime, gnssVelNed]

    def gnssVelNED(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(4, (2 if self.residual else 1), sharex=True, squeeze=False)
        self.configureSubplot(ax[0,0], 'GNSS Velocity North', 'm/s')
        self.configureSubplot(ax[1,0], 'GNSS Velocity East', 'm/s')
        self.configureSubplot(ax[2,0], 'GNSS Velocity Down', 'm/s')
        self.configureSubplot(ax[3,0], 'GNSS Speed', 'm/s')
        fig.suptitle('GNSS Velocity NED - ' + os.path.basename(os.path.normpath(self.log.directory)))
        refLla = None
        refTime = None
        refVelNed = None
        sumDelta = None
        sumCount = 1

        if self.residual:
            self.configureSubplot(ax[0,1], 'Vel North Residual (GNSS - Mean)', 'm/s')
            self.configureSubplot(ax[1,1], 'Vel East Residual (GNSS - Mean)',  'm/s')
            self.configureSubplot(ax[2,1], 'Vel Down Residual (GNSS - Mean)',  'm/s')
            self.configureSubplot(ax[3,1], 'Speed Residual (GNSS - Mean)',  'm/s')
            # Use 'Ref INS' if available
            for d in self.active_devs:
               if self.log.serials[d] == 'Ref INS':
                    refTime = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek'))
                    refVelNed = self.getData(d, DID_INS_2, 'lla')[0]
                    continue
            # 'Ref INS' is not available. Compute reference from average GNSS.
            if refTime is None:
                for d in self.active_devs:
                    lla1 = self.getData(d, DID_GNSS1_POS, 'lla')
                    lla2 = self.getData(d, DID_GNSS2_POS, 'lla')
                    if len(lla1):
                        ind = lla1[:,0] != 0
                        lla1 = lla1[ind,:]
                        refLla = lla1[-1]
                    elif len(lla2):
                        ind = lla2[:,0] != 0
                        lla2 = lla2[ind,:]
                        refLla = lla2[-1]

                for d in self.active_devs:
                    [gnss1Time, gnss1VelNed] = self.getGnssVelNed(d, DID_GNSS1_VEL, refLla)
                    [gnss2Time, gnss2VelNed] = self.getGnssVelNed(d, DID_GNSS2_VEL, refLla)
                    if refTime is None:
                        if len(gnss1Time):
                            refTime = gnss1Time
                            refVelNed = np.copy(gnss1VelNed)
                            sumDelta = np.zeros_like(gnss1VelNed)
                        elif len(gnss2Time):
                            refTime = gnss2Time
                            refVelNed = np.copy(gnss2VelNed)
                            sumDelta = np.zeros_like(gnss2VelNed)
                    else:
                        intVelNed = np.empty_like(refVelNed)
                        for i in range(3):
                            intVelNed[:,i] = np.interp(refTime, gnss1Time, gnss1VelNed[:,i])
                        delta = intVelNed - refVelNed
                        sumDelta += delta
                        sumCount += 1
                refVelNed += sumDelta / sumCount
        
        for d in self.active_devs:
            if refLla is None:
                lla1 = self.getData(d, DID_GNSS1_POS, 'lla')
                lla2 = self.getData(d, DID_GNSS2_POS, 'lla')
                if len(lla1):
                    ind = lla1[:,0] != 0
                    lla1 = lla1[ind,:]
                    refLla = lla1[-1]
                elif len(lla2):
                    ind = lla2[:,0] != 0
                    lla2 = lla2[ind,:]
                    refLla = lla2[-1]
            [gnss1Time, gnss1VelNed] = self.getGnssVelNed(d, DID_GNSS1_VEL, refLla)
            [gnss2Time, gnss2VelNed] = self.getGnssVelNed(d, DID_GNSS2_VEL, refLla)
            
            if len(gnss1Time):
                gnss1VelNorm = np.linalg.norm(gnss1VelNed, axis=1)
                ax[0,0].plot(gnss1Time, gnss1VelNed[:, 0])
                ax[1,0].plot(gnss1Time, gnss1VelNed[:, 1])
                ax[2,0].plot(gnss1Time, gnss1VelNed[:, 2])
                ax[3,0].plot(gnss1Time, gnss1VelNorm, label=("%s GNSS1" % (self.log.serials[d])))
            if len(gnss2Time) and (self.showGnss2 or len(gnss1Time) == 0):
                gnss2VelNorm = np.linalg.norm(gnss2VelNed, axis=1)
                ax[0,0].plot(gnss2Time, gnss2VelNed[:, 0])
                ax[1,0].plot(gnss2Time, gnss2VelNed[:, 1])
                ax[2,0].plot(gnss2Time, gnss2VelNed[:, 2])
                ax[3,0].plot(gnss2Time, gnss2VelNorm, label=("%s GNSS2" % (self.log.serials[d])))

            if self.residual and not (refTime is None) and self.log.serials[d] != 'Ref INS': 
                intVelNed = np.empty_like(refVelNed)
                for i in range(3):
                    intVelNed[:,i] = np.interp(refTime, gnss1Time, gnss1VelNed[:,i], right=np.nan, left=np.nan)
                resNed = intVelNed - refVelNed
                resVelNorm = np.linalg.norm(resNed, axis=1)
                ax[0,1].plot(refTime, resNed[:,0])
                ax[1,1].plot(refTime, resNed[:,1])
                ax[2,1].plot(refTime, resNed[:,2])
                ax[3,1].plot(refTime, resVelNorm, label=self.log.serials[d])

        self.legends_add(ax[3,0].legend(ncol=2))
        if self.residual:
            self.legends_add(ax[0,1].legend(ncol=2))
            for i in range(3):
                self.setPlotYSpanMin(ax[i,1], 1.0)
        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'gnssVelNED')
        
    def velNED(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(4, (2 if self.residual else 1), sharex=True, squeeze=False)
        self.configureSubplot(ax[0,0], 'Vel North', 'm/s')
        self.configureSubplot(ax[1,0], 'Vel East',  'm/s')
        self.configureSubplot(ax[2,0], 'Vel Down',  'm/s')
        self.configureSubplot(ax[3,0], 'Speed',  'm/s')
        fig.suptitle('NED Vel - ' + os.path.basename(os.path.normpath(self.log.directory)))
        refLla = None
        refTime = None
        refVelNed = None
        if self.residual:
            self.configureSubplot(ax[0,1], 'Residual Vel North', 'm/s')
            self.configureSubplot(ax[1,1], 'Residual Vel East',  'm/s')
            self.configureSubplot(ax[2,1], 'Residual Vel Down',  'm/s')
            self.configureSubplot(ax[3,1], 'Residual Speed',  'm/s')
            # Use 'Ref INS' if available
            for d in self.active_devs:
               if self.log.serials[d] == 'Ref INS':
                    refTime = self.getInsTime(d)
                    refLla = self.getData(d, DID_INS_2, 'lla')[0]
                    uvw = self.getData(d, DID_INS_2, 'uvw')
                    qn2b = self.getData(d, DID_INS_2, 'qn2b')
                    refVelNed = quatRot(qn2b, uvw)
                    continue
            # If 'Ref INS' is not available, use GNSS as reference
            if refTime is None:
                for d in self.active_devs:
                    lla1 = self.getData(d, DID_GNSS1_POS, 'lla')
                    if len(lla1): 
                        ind = lla1[:,0] != 0
                        lla1 = lla1[ind,:]
                        refLla = lla1[-1]
                        [refTime, refVelNed] = self.getGnssVelNed(d, DID_GNSS1_VEL, refLla)
                    continue

        for d in self.active_devs:
            if refLla is None:
                refLla = self.getData(d, DID_INS_2, 'lla')[-1]
            time = self.getInsTime(d)
            uvw = self.getData(d, DID_INS_2, 'uvw')
            qn2b = self.getData(d, DID_INS_2, 'qn2b')
            if len(uvw) == 0 or len(qn2b) == 0:
                continue
            insVelNed = quatRot(qn2b, uvw)
            insVelNorm = np.linalg.norm(insVelNed, axis=1)
            ax[0,0].plot(time, insVelNed[:,0])
            ax[1,0].plot(time, insVelNed[:,1])
            ax[2,0].plot(time, insVelNed[:,2])
            ax[3,0].plot(time, insVelNorm, label=self.log.serials[d])

            if np.shape(self.active_devs)[0] == 1 or SHOW_GNSS_W_INS:  # Show GNSS if #devs is 1
                [timeGNSS, gnssVelNed] = self.getGnssVelNed(d, DID_GNSS2_VEL if self.showGnss2 else DID_GNSS1_VEL, refLla)
                if len(timeGNSS) == 0:
                    continue
                gnssVelNorm = np.linalg.norm(gnssVelNed, axis=1)
                ax[0,0].plot(timeGNSS, gnssVelNed[:, 0])
                ax[1,0].plot(timeGNSS, gnssVelNed[:, 1])
                ax[2,0].plot(timeGNSS, gnssVelNed[:,  2])
                ax[3,0].plot(timeGNSS, gnssVelNorm, label=f"{self.log.serials[d]} {'GNSS2' if self.showGnss2 else 'GNSS1'}")

            if self.residual and not (refTime is None) and self.log.serials[d] != 'Ref INS': 
                intVelNed = np.empty_like(refVelNed)
                for i in range(3):
                    intVelNed[:,i] = np.interp(refTime, time, insVelNed[:,i], right=np.nan, left=np.nan)
                resNed = intVelNed - refVelNed
                resVelNorm = np.linalg.norm(resNed, axis=1)
                ax[0,1].plot(refTime, resNed[:,0])
                ax[1,1].plot(refTime, resNed[:,1])
                ax[2,1].plot(refTime, resNed[:,2])
                ax[3,1].plot(refTime, resVelNorm, label=self.log.serials[d])

        self.legends_add(ax[3,0].legend(ncol=2))
        if self.residual:
            self.legends_add(ax[0,1].legend(ncol=2))
            for i in range(3):
                self.setPlotYSpanMin(ax[i,1], 1.0)
        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'velNED')

    def angle_wrap(self, angle):
        result = np.copy(angle)
        for i in range(np.shape(result)[0]):
            while result[i] > np.pi: 
                result[i] -= 2*np.pi
            while result[i] < -np.pi: 
                result[i] += 2*np.pi
        return result

    def angle_unwrap(self, angle):
        unwrap = 0.0
        result = np.empty_like(angle)
        if np.shape(angle)[0] == 0:
            return result
        anglePrev = angle[0]
        for i in range(np.shape(angle)[0]):
            result[i] = angle[i] + unwrap

            deltaAngle = result[i]-anglePrev
            if deltaAngle > np.pi:                
                unwrap -= 2*np.pi
                result[i] = angle[i] + unwrap
            elif deltaAngle < -np.pi: 
                unwrap += 2*np.pi
                result[i] = angle[i] + unwrap

            anglePrev = result[i]
        return result

    def vec3_wrap(self, vec):
        result = np.empty_like(vec)
        for i in range(3):
            result[:,i] = self.angle_wrap(vec[:,i])
        return result

    def vec3_unwrap(self, vec):
        result = np.empty_like(vec)
        for i in range(3):
            result[:,i] = self.angle_unwrap(vec[:,i])
        return result

    def velUVW(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(3, (2 if self.residual else 1), sharex=True, squeeze=False)
        fig.suptitle('INS uvw - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0,0], 'Vel U', 'm/s')
        self.configureSubplot(ax[1,0], 'Vel V', 'm/s')
        self.configureSubplot(ax[2,0], 'Vel W', 'm/s')
        refTime = None
        refUvw = None
        sumDelta = None
        sumCount = 1
        if self.residual:
            self.configureSubplot(ax[0,1], 'Vel U Residual', 'm/s')
            self.configureSubplot(ax[1,1], 'Vel V Residual', 'm/s')
            self.configureSubplot(ax[2,1], 'Vel W Residual', 'm/s')
            for d in self.active_devs:
               if self.log.serials[d] == 'Ref INS':
                    refTime = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek'), True)
                    refUvw = self.getData(d, DID_INS_2, 'uvw')
                    continue

            # Reference INS does not exist.  Compute reference from average INS.
            if refTime is None:
                for d in self.active_devs:
                    time = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek'), True)
                    uvw = self.getData(d, DID_INS_2, 'uvw')
                    if len(uvw) == 0:
                        continue

                    # Adjust data for attitude bias
                    uvw = quatRot(self.log.mount_bias_quat[d,:], uvw)

                    if refTime is None:
                        refTime = time
                        refUvw = np.copy(uvw)
                        sumDelta = np.zeros_like(uvw)
                    else:
                        intUvw = np.empty_like(refUvw)
                        for i in range(3):
                            intUvw[:,i] = np.interp(refTime, time, uvw[:,i])
                        delta = intUvw - refUvw
                        sumDelta += delta
                        sumCount += 1
                refUvw += sumDelta / sumCount

        for d in self.active_devs:
            time = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek'), True)
            uvw = self.getData(d, DID_INS_2, 'uvw')
            if len(uvw) == 0:
                continue
            # Adjust data for attitude bias
            uvw = quatRot(self.log.mount_bias_quat[d,:], uvw)
            ax[0,0].plot(time, uvw[:,0], label=self.log.serials[d])
            ax[1,0].plot(time, uvw[:,1])
            ax[2,0].plot(time, uvw[:,2])

            if self.residual and not (refTime is None) and self.log.serials[d] != 'Ref INS': 
                intUvw = np.empty_like(refUvw)
                for i in range(3):
                    intUvw[:,i] = np.interp(refTime, time, uvw[:,i], right=np.nan, left=np.nan)
                resUvw = intUvw - refUvw
                ax[0,1].plot(refTime, resUvw[:,0], label=self.log.serials[d])
                ax[1,1].plot(refTime, resUvw[:,1])
                ax[2,1].plot(refTime, resUvw[:,2])

        self.legends_add(ax[0,0].legend(ncol=2))
        if self.residual:
            self.legends_add(ax[0,1].legend(ncol=2))
            for i in range(3):
                self.setPlotYSpanMin(ax[i,1], 1.0)
        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'velUVW')

    def attitude(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(3, (2 if self.residual else 1), sharex=True, squeeze=False)
        fig.suptitle('INS Attitude - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0,0], 'Roll', 'deg')
        self.configureSubplot(ax[1,0], 'Pitch', 'deg')
        self.configureSubplot(ax[2,0], 'Yaw', 'deg')
        refTime = None
        sumDelta = None
        sumCount = 1
        if self.residual:
            self.configureSubplot(ax[0,1], 'Roll Residual', 'deg')
            self.configureSubplot(ax[1,1], 'Pitch Residual', 'deg')
            self.configureSubplot(ax[2,1], 'Yaw Residual', 'deg')
            for d in self.active_devs:
                if self.log.serials[d] == 'Ref INS':
                    quat = self.getData(d, DID_INS_2, 'qn2b')
                    refEuler = self.vec3_wrap(quat2euler(quat))
                    refTime = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek'), True)

            # Reference INS does not exist.  Compute reference from average INS.
            if refTime is None:
                for d in self.active_devs:
                    time = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek'), True)
                    qn2b = self.getData(d, DID_INS_2, 'qn2b')
                    if len(qn2b) == 0:
                        continue
                    # Adjust data for attitude bias
                    quat = mul_ConjQuat_Quat(self.log.mount_bias_quat[d,:], qn2b)
                    euler = quat2euler(quat)

                    if refTime is None:
                        refTime = time
                        refEuler = np.copy(euler)
                        sumDelta = np.zeros_like(euler)
                    else:
                        unwrapEuler = self.vec3_unwrap(euler)
                        intEuler = np.empty_like(refEuler)
                        for i in range(3):
                            intEuler[:,i] = np.interp(refTime, time, unwrapEuler[:,i])
                        delta = self.vec3_wrap(intEuler - refEuler)
                        sumDelta += delta
                        sumCount += 1
                if sumDelta is not None:
                    refEuler += sumDelta / sumCount

        for d in self.active_devs:
            qn2b = self.getData(d, DID_INS_2, 'qn2b')
            if len(qn2b) == 0:
                continue
            # Adjust data for attitude bias
            quat = mul_ConjQuat_Quat(self.log.mount_bias_quat[d,:], qn2b)
            euler = quat2euler(quat)
            tow = self.getData(d, DID_INS_2, 'timeOfWeek')
            time = getTimeFromGpsTow(tow, True)
            ax[0,0].plot(time, euler[:,0]*RAD2DEG, label=self.log.serials[d])
            ax[1,0].plot(time, euler[:,1]*RAD2DEG)
            ax[2,0].plot(time, euler[:,2]*RAD2DEG)

            if self.residual and not (refTime is None) and self.log.serials[d] != 'Ref INS': 
                unwrapEuler = self.vec3_unwrap(euler)
                intEuler = np.empty_like(refEuler)
                for i in range(3):
                    intEuler[:,i] = np.interp(refTime, time, unwrapEuler[:,i], right=np.nan, left=np.nan)
                resEuler = self.vec3_wrap(intEuler - refEuler)
                ax[0,1].plot(refTime, resEuler[:,0]*RAD2DEG, label=self.log.serials[d])
                ax[1,1].plot(refTime, resEuler[:,1]*RAD2DEG)
                ax[2,1].plot(refTime, resEuler[:,2]*RAD2DEG)

        self.legends_add(ax[0,0].legend(ncol=2))
        if self.residual:
            self.legends_add(ax[0,1].legend(ncol=2))
            for i in range(3):
                self.setPlotYSpanMin(ax[i,1], 3.0)
        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'attINS')

    def gpx1Heading(self):
        filepath = self.log.directory + "/enu.out"
        if ~os.path.isfile(filepath):
            return [], [], []

        try:
            df = pd.read_csv(filepath, skiprows=2, header=None, index_col=None, names=[ 'date', 'time', 'e-baseline', 'n-baseline', 'u-baseline', 'Q', 'ns', 'sde', 'sdn', 'sdu', 'sden', 'sdnu', 'sdue', 'age', 'ratio', 'baseline'], delim_whitespace=True)
        except:
            print(f"gpx1Heading:: Unable to open '{filepath}'")
            return None

        df['datetime'] = df[['date','time']].apply(lambda row: ' '.join(row.values.astype(str)), axis=1)
        df['datetime'] = pd.to_datetime(df['datetime'] , format = '%Y/%m/%d %H:%M:%S.%f')

        baselineE = df['e-baseline'].values
        baselineN = df['n-baseline'].values
        baselineU = df['u-baseline'].values
        baselineNED = np.array([baselineN, baselineE, -baselineU]).T

        gpxTime = np.zeros_like(baselineNED[:,1])
        for index, elem in np.ndenumerate(gpxTime):
            i = index[0]
            gpxTime[i] = (df['datetime'][i] - datetime.datetime(1980,1,6)).total_seconds() % 604800.0

        # Throw away first sample
        n = 20
        gpxTime = gpxTime[n:]
        baselineNED = baselineNED[n:,:]

        gpxHeading = np.arctan2(baselineNED[:,1], baselineNED[:,0])
        return [gpxTime, baselineNED, gpxHeading]


    def heading(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(3, (2 if self.residual else 1), sharex=True, squeeze=False)
        fig.suptitle('Heading - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0,0], 'Magnetic Heading', 'deg')
        self.configureSubplot(ax[1,0], 'RTK Compassing', 'deg')
        self.configureSubplot(ax[2,0], 'INS Heading', 'deg')

        refRtkTime = None
        refRtkHdg = None
        refInsTime = None
        refEuler = None

        if self.residual:
            self.configureSubplot(ax[0,1], 'Heading Residual: Magnetic - INS', 'deg')
            self.configureSubplot(ax[1,1], 'Heading Residual: RTK - Mean', 'deg')
            self.configureSubplot(ax[2,1], 'Heading Residual: INS - Mean', 'deg')

            # Reference RTK heading does not exist.  Compute reference from average RTK heading.
            if refRtkTime is None:
                sumDelta = None
                sumCount = 1

                for d in self.active_devs:
                    gnssTime = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_RTK_CMP_REL, 'timeOfWeekMs'))
                    gnssHdg = self.getData(d, DID_GNSS2_RTK_CMP_REL, 'baseToRoverHeading')
                    if len(gnssTime) == 0 or len(gnssHdg) == 0:
                        continue    # No RTK compassing data for this device
                    if refRtkTime is None:
                        refRtkTime = gnssTime
                        refRtkHdg = np.copy(gnssHdg)
                        sumDelta = np.zeros_like(gnssHdg)
                    else:
                        unwrapRtkHdg = self.angle_unwrap(gnssHdg)
                        intRtkHdg = np.interp(refRtkTime, gnssTime, unwrapRtkHdg)
                        delta = self.angle_wrap(intRtkHdg - refRtkHdg)
                        sumDelta += delta
                        sumCount += 1
                if sumDelta is not None:
                    refRtkHdg += sumDelta / sumCount

            # Reference INS does not exist.  Compute reference from average INS.
            if refInsTime is None:
                sumDelta = None
                sumCount = 1
                for d in self.active_devs:
                    time = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek'), True)
                    qn2b = self.getData(d, DID_INS_2, 'qn2b')
                    if len(time) == 0 or len(qn2b) == 0:
                        continue
                    # Adjust data for attitude bias
                    quat = mul_ConjQuat_Quat(self.log.mount_bias_quat[d,:], qn2b)
                    euler = quat2euler(quat)
                    if refInsTime is None:
                        refInsTime = time
                        refEuler = np.copy(euler)
                        sumDelta = np.zeros_like(euler)
                    else:
                        unwrapEuler = self.vec3_unwrap(euler)
                        intEuler = np.empty_like(refEuler)
                        for i in range(3):
                            intEuler[:,i] = np.interp(refInsTime, time, unwrapEuler[:,i])
                        delta = self.vec3_wrap(intEuler - refEuler)
                        sumDelta += delta
                        sumCount += 1
                if sumDelta is not None:
                    refEuler += sumDelta / sumCount

        for d in self.active_devs:
            magTime = getTimeFromGpsTowMs(self.getData(d, DID_INL2_MAG_OBS_INFO, 'timeOfWeekMs'), True)
            gnssTime = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_RTK_CMP_REL, 'timeOfWeekMs'))
            insTime = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek'), True)
            magHdg = self.getData(d, DID_INL2_MAG_OBS_INFO, 'magHdg')
            gnssHdg = self.getData(d, DID_GNSS2_RTK_CMP_REL, 'baseToRoverHeading')
            qn2b = self.getData(d, DID_INS_2, 'qn2b')
            if len(qn2b) == 0:
                continue
            euler = quat2euler(qn2b)
            insHdg = euler[:,2]
            if magTime.any():
                ax[0,0].plot(magTime, magHdg * RAD2DEG)
            if gnssTime.any():
                gnssHdg = self.angle_wrap(gnssHdg)
                ax[1,0].plot(gnssTime, gnssHdg*RAD2DEG, label='F9P')
            ax[2,0].plot(insTime, insHdg*RAD2DEG, label=self.log.serials[d])

            if self.residual: 
                if magTime.any():
                    unwrapMagHdg = self.angle_unwrap(magHdg)
                    intMagHdg = np.interp(insTime, magTime, unwrapMagHdg, right=np.nan, left=np.nan)
                    resMagHdg = self.angle_wrap(intMagHdg - insHdg)
                    ax[0,1].plot(insTime, resMagHdg*RAD2DEG)
                if gnssTime.any() and refRtkHdg is not None:
                    unwrapGnssHdg = self.angle_unwrap(gnssHdg)
                    intInsHdg = np.interp(refRtkTime, gnssTime, unwrapGnssHdg, right=np.nan, left=np.nan)
                    resInsHdg = self.angle_wrap(intInsHdg - refRtkHdg)
                    ax[1,1].plot(refRtkTime, resInsHdg*RAD2DEG)
                if not (refInsTime is None) and self.log.serials[d] != 'Ref INS': 
                    # Remove the attitude mount bias, as was done when refEuler was computed
                    # above.  The magnetic residual and the heading trace deliberately keep the
                    # uncorrected attitude: the mount bias is defined relative to the fleet mean
                    # and does not belong in a single device comparison against its magnetometer.
                    mountBiasEuler = quat2euler(mul_ConjQuat_Quat(self.log.mount_bias_quat[d,:], qn2b))
                    unwrapEuler = self.vec3_unwrap(mountBiasEuler)
                    intEuler = np.empty_like(refEuler)
                    for i in range(3):
                        intEuler[:,i] = np.interp(refInsTime, insTime, unwrapEuler[:,i], right=np.nan, left=np.nan)
                    resEuler = self.vec3_wrap(intEuler - refEuler)
                    ax[2,1].plot(refInsTime, resEuler[:,2]*RAD2DEG)

        # if 0:
        #     gpxTime, gpxBaselineNed, gpxHeading = self.gpx1Heading()
        #     if len(gpxTime) == 0 or len(gpxBaselineNED) == 0:
        #         continue

        #     gnssHdg_unwrap = self.angle_unwrap(gnssHdg)
        #     gpxHdg_unwrap = self.angle_unwrap(gpxHeading)
        #     gpxHeadingTruth = np.interp(gpxTime, gnssTime, gnssHdg_unwrap, right=np.nan, left=np.nan)
        #     gnssHeadingErrDeg = self.angle_wrap(gpxHdg_unwrap - gpxHeadingTruth)*RAD2DEG
        #     gpxRms = np.sqrt(np.mean(np.square(gnssHeadingErrDeg)))
        #     self.configureSubplot(ax[0], 'RTK Compassing Error: ' + f'{gpxRms:.3}' + ' deg RMS', 'deg')

        #     ax[1].plot(gpxTime, gpxHeading*RAD2DEG, label='GPX')
        #     self.legends_add(ax[1].legend(ncol=2))
        #     ax[0].plot(gpxTime, gnssHeadingErrDeg, label='GPX - F9P')
        #     self.legends_add(ax[0].legend(ncol=2))

        self.legends_add(ax[2,0].legend(ncol=2))
        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'heading')

    INS_STATUS_GNSS_AIDING_POS = 0x00000100
    INS_STATUS_POS_ALIGN_COARSE = 0x00000004
    INS_STATUS_POS_ALIGN_FINE = 0x00000040

    def is_dead_reckoning(self, insStatus):
        # Ensure insStatus is a numpy array
        insStatus = np.array(insStatus)

        # Perform bitwise operations element-wise
        condition1 = (insStatus & (self.INS_STATUS_POS_ALIGN_FINE | self.INS_STATUS_POS_ALIGN_COARSE)) != 0
        condition2 = (insStatus & self.INS_STATUS_GNSS_AIDING_POS) == 0

        # Return element-wise AND of both conditions
        return np.logical_and(condition1, condition2)
    
    def imuStatus(self, fig=None, axs=None):
        try:
            if fig is None:
                fig = plt.figure()
            ax = fig.subplots(1, 1, sharex=True)

            for d in self.active_devs:
                r = d == self.active_devs[0]    # plot text w/ first device
                cnt = 0

                time   = self.getData(d, DID_PIMU, 'time')
                status = self.getData(d, DID_PIMU, 'status')
                title  = 'PIMU Status - '
                if not len(time):
                    time   = self.getData(d, DID_IMU, 'time')
                    status = self.getData(d, DID_IMU, 'status')
                    title  = 'IMU Status - '
                # if not len(time):
                #     time   = self.getData(d, DID_IMUS_RAW, 'time')
                #     status = self.getData(d, DID_IMUS_RAW, 'status')
                #     title  = 'IMUS-RAW Status - '
                if not len(time):
                    return

                fig.suptitle(title + os.path.basename(os.path.normpath(self.log.directory)))

                time = getTimeFromGpsTow(time + self.getSysTimeToGpsTowOffset(d))

                ax.plot(time, -cnt * 1.5 + ((status & 0x00000001) != 0))
                labelX = 0.02  # axes-fraction: stays pinned near the left edge of the CURRENT view, unlike a fixed data x-value
                if r: ax.text(labelX, -cnt * 1.5, 'X Gyr OK', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(time, -cnt * 1.5 + ((status & 0x00000002) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Y Gyr OK', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(time, -cnt * 1.5 + ((status & 0x00000004) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Z Gyr OK', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(time, -cnt * 1.5 + ((status & 0x00000008) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'X Acc OK', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(time, -cnt * 1.5 + ((status & 0x00000010) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Y Acc OK', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(time, -cnt * 1.5 + ((status & 0x00000020) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Z Acc OK', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(time, -cnt * 1.5 + ((status & 0x00000040) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Shock Detection', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(time, -cnt * 1.5 + ((status & 0x00000100) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Mag Update', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(time, -cnt * 1.5 + ((status & 0x00000200) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Ref IMU Present', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(time, -cnt * 1.5 + ((status & 0x01000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Gyr Reject', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(time, -cnt * 1.5 + ((status & 0x02000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Acc Reject', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(time, -cnt * 1.5 + ((status & 0x40000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Gyro Saturation', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(time, -cnt * 1.5 + ((status & 0x80000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Accel Saturation', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

            ax.grid(True)

            self.setup_and_wire_legend()
            return self.saveFigJoinAxes(ax, axs, fig, 'imuStatus')
        except:
            print(RED + "problem plotting imuStatus: " + str(sys.exc_info()[1]) + RESET)

    def imusStatus(self, fig=None, axs=None):
        try:
            if fig is None:
                fig = plt.figure()
            ax = fig.subplots(1, 1, sharex=True)
            fig.suptitle('IMUs Status - ' + os.path.basename(os.path.normpath(self.log.directory)))

            axisLabels = ['X Gyr OK', 'Y Gyr OK', 'Z Gyr OK', 'X Acc OK', 'Y Acc OK', 'Z Acc OK']

            for d in self.active_devs:
                r = d == self.active_devs[0]    # plot text w/ first device
                cnt = 0

                time   = self.getData(d, DID_IMUS_RAW, 'time')
                status = self.getData(d, DID_IMUS_RAW, 'status')
                if not len(time):
                    continue

                towOffset = self.getGpsTowOffset(d)
                if len(towOffset) > 0:
                    time = getTimeFromGpsTow(time + np.mean(towOffset))

                labelX = 0.02  # axes-fraction: stays pinned near the left edge of the CURRENT view, unlike a fixed data x-value
                imuCount = self.log.c_log.numImuDevices

                for imuIdx in range(imuCount):
                    shift = imuIdx * 6    # eImusStatus: 6 status bits per IMU device (IMUS_STATUS_IMU_OK_BITSIZE)
                    for bit, label in enumerate(axisLabels):
                        ax.plot(time, -cnt * 1.5 + ((status & (1 << (shift + bit))) != 0))
                        if r: ax.text(labelX, -cnt * 1.5, 'IMU%d %s' % (imuIdx, label), transform=ax.get_yaxis_transform())
                        cnt += 1
                    cnt += 1

                ax.plot(time, -cnt * 1.5 + ((status & 0x40000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Gyro Saturation', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(time, -cnt * 1.5 + ((status & 0x80000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Accel Saturation', transform=ax.get_yaxis_transform())
                cnt += 1

            ax.grid(True)

            self.setup_and_wire_legend()
            return self.saveFigJoinAxes(ax, axs, fig, 'imusStatus')
        except:
            print(RED + "problem plotting imusStatus: " + str(sys.exc_info()[1]) + RESET)

    def insStatus(self, fig=None, axs=None):
        try:
            if fig is None:
                fig = plt.figure()
            ax = fig.subplots(1, 1, sharex=True)
            fig.suptitle('INS Status - ' + os.path.basename(os.path.normpath(self.log.directory)))

            for d in self.active_devs:
                r = d == self.active_devs[0]    # plot text w/ first device
                cnt = 0
                instime = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek'), True)
                iStatus = self.getData(d, DID_INS_2, 'insStatus')

                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00000001) != 0))
                labelX = 0.02  # axes-fraction: stays pinned near the left edge of the CURRENT view, unlike a fixed data x-value
                if r: ax.text(labelX, -cnt * 1.5, 'Hdg Coarse', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00000010) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Hdg Fine', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00000002) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Vel Coarse', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00000020) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Vel Fine', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00000004) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Pos Coarse', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00000040) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Pos Fine', transform=ax.get_yaxis_transform())
                cnt += 1
                dead_reckoning = self.is_dead_reckoning(iStatus)
                ax.plot(instime, -cnt * 1.5 + dead_reckoning, label='Dead Reckoning')
                if r: ax.text(labelX, -cnt * 1.5, 'Dead Reckoning', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                # ax.plot(instime, -cnt * 1.5 + ((iStatus >> 9) & 1))
                # ax.text(labelX, -cnt * 1.5, 'GNSS Update', transform=ax.get_yaxis_transform())
                # cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00000100) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'GNSS aiding Pos', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00004000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'GNSS aiding Vel', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00000080) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'GNSS aiding Hdg', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00000800) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'MAG aiding Hdg', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00000008) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Wheel Enc. aiding Vel', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1
                # ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00001000) != 0))
                # if r: ax.text(labelX, -cnt * 1.5, 'Nav Mode', transform=ax.get_yaxis_transform())
                # cnt += 1
                sol_status = (iStatus & 0x000F0000) >> 16
                aligning_or_high_variance = np.isin(sol_status, [1,4,6,8])    # Include aligning w/ high variance 
                solution_nav = np.isin(sol_status,  [3,4])
                solution_ahrs = np.isin(sol_status, [5,6])
                solution_vrs = np.isin(sol_status,  [7,8])
                # ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x000F0000) >> 16) / 4.0)
                # if r: ax.text(labelX, -cnt * 1.5, 'Solution Status', transform=ax.get_yaxis_transform())
                # cnt += 1
                ax.plot(instime, -cnt * 1.5 + solution_nav)
                if r: ax.text(labelX, -cnt * 1.5, 'Solution: Nav', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + solution_ahrs)
                if r: ax.text(labelX, -cnt * 1.5, 'Solution: AHRS', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + solution_vrs)
                if r: ax.text(labelX, -cnt * 1.5, 'Solution: VRS', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + aligning_or_high_variance)
                if r: ax.text(labelX, -cnt * 1.5, 'Aligning/High Variance', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(instime, -cnt * 1.5 + (((iStatus & 0x03000000) >> 24) == 3))
                if r: ax.text(labelX, -cnt * 1.5, 'RTK: Precision Position Valid', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x04000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'RTK: Compassing Valid (fix & hold)', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00100000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'RTK: Compassing Baseline UNSET', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00200000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'RTK: Compassing Baseline BAD', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x08000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'RTK: No Observ.', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x10000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'RTK: Base No Pos.', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x20000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'RTK: Base Pos. Moving', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00400000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Mag: Recalibrating', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x00800000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Mag: Inter. or Bad Cal', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x40000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'RTOS Task Period Overrun', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((iStatus & 0x80000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'General Fault', transform=ax.get_yaxis_transform())
                cnt += 1

            ax.grid(True)

            self.setup_and_wire_legend()
            return self.saveFigJoinAxes(ax, axs, fig, 'iStatus')
        except:
            print(RED + "problem plotting insStatus: " + str(sys.exc_info()[1]) + RESET)
        self.joinFigXAxes(ax,axs)
        return ax

    def hdwStatus(self, fig=None, axs=None):
        try:
            if fig is None:
                fig = plt.figure()
            ax = fig.subplots(1, 1, sharex=True)
            fig.suptitle('Hardware Status - ' + os.path.basename(os.path.normpath(self.log.directory)))

            for d in self.active_devs:
                r = d == self.active_devs[0]    # plot text w/ first device
                cnt = 0
                instime = getTimeFromGpsTow(self.getData(d, DID_INS_2, 'timeOfWeek'), True)
                hStatus = self.getData(d, DID_INS_2, 'hdwStatus')

                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000001) != 0))
                labelX = 0.02  # axes-fraction: stays pinned near the left edge of the CURRENT view, unlike a fixed data x-value
                if r: ax.text(labelX, -cnt * 1.5, 'Motion Gyr', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000002) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Motion Acc', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000004) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Fault Detect Gyr', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000008) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Fault Detect Acc', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000100) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Saturation Gyr', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000200) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Saturation Acc', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000400) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Saturation Mag', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000800) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Saturation Baro', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000010) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Satellite Rx', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000020) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Strobe In', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000040) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'GNSS TOW Valid', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00000080) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Ref IMU Rx', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00002000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'EKF using ref. IMU', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00010000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Err Com Tx Limited', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00020000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Err Com Rx Overrun', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00F00000) >> 20) / 4)
                if r: ax.text(labelX, -cnt * 1.5, 'Com Parse Error Count', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x02000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Temperature error', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00040000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'No GNSS PPS', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x00080000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'GNSS PPS Timesync', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                bit_status = (hStatus & 0x03000000) >> 24
                ax.plot(instime, -cnt * 1.5 + (bit_status == 1))
                if r: ax.text(labelX, -cnt * 1.5, 'BIT Running', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + (bit_status == 2))
                if r: ax.text(labelX, -cnt * 1.5, 'BIT Passed', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + (bit_status == 3))
                if r: ax.text(labelX, -cnt * 1.5, 'BIT Fault', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x70000000) == 0x10000000))
                if r: ax.text(labelX, -cnt * 1.5, 'Reset Backup Mode', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x70000000) == 0x20000000))
                if r: ax.text(labelX, -cnt * 1.5, 'Watchdog Reset', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x70000000) == 0x30000000))
                if r: ax.text(labelX, -cnt * 1.5, 'Software Reset', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x70000000) == 0x40000000))
                if r: ax.text(labelX, -cnt * 1.5, 'Hardware Reset', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(instime, -cnt * 1.5 + ((hStatus & 0x80000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Critical Sys Fault', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1
                
            ax.grid(True)

            self.setup_and_wire_legend()
            return self.saveFigJoinAxes(ax, axs, fig, 'Hardware Status')
        except:
            print(RED + "problem plotting hdwStatus: " + str(sys.exc_info()[1]) + RESET)

    def genFaultCodes(self, fig=None, axs=None):
        try:
            if fig is None:
                fig = plt.figure()
            ax = fig.subplots(1, 1, sharex=True)
            fig.suptitle('Gen Fault Codes - ' + os.path.basename(os.path.normpath(self.log.directory)))

            for d in self.active_devs:
                r = d == self.active_devs[0]    # plot text w/ first device
                cnt = 0
                faultTime = getTimeFromGpsTowMs(self.getData(d, DID_SYS_PARAMS, 'timeOfWeekMs'), True)
                genFaultCode = self.getData(d, DID_SYS_PARAMS, 'genFaultCode')

                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00000001) != 0))
                labelX = 0.02  # axes-fraction: stays pinned near the left edge of the CURRENT view, unlike a fixed data x-value
                if r: ax.text(labelX, -cnt * 1.5, 'Overrun UWV', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00000002) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Overrun Latitude', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00000004) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Overrun Altitude', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00000010) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Unhandled Interrupt', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00000020) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'GNSS Sys Fault', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00000040) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'GNSS Tx Limited', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00000080) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'GNSS Rx Overrun', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00000100) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Init Sensors', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00000200) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Init SPI', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00000400) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Config SPI', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00000800) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'GNSS1 Init', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00001000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'GNSS2 Init', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00002000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Flash Invalid Values', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00004000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Flash Checksum Failure', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00008000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Flash Write Failure', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00010000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Sys Fault General', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00020000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Sys Fault Critical', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00040000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Sensor Saturation', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00100000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Init IMU', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00200000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Init Barometer', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00400000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Init Magnetometer', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00800000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Init I2C', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x00080000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Ser Check Init', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x01000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'Chip Erase Invalid', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x02000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'EKF GNSS Time Fault', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x04000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'GNSS Rcvr Time Fault', transform=ax.get_yaxis_transform())
                cnt += 1
                ax.plot(faultTime, -cnt * 1.5 + ((genFaultCode & 0x40000000) != 0))
                if r: ax.text(labelX, -cnt * 1.5, 'EKF Bias Saturated', transform=ax.get_yaxis_transform())
                cnt += 1
                cnt += 1

            ax.grid(True)

            self.setup_and_wire_legend()
            return self.saveFigJoinAxes(ax, axs, fig, 'genFaultCode')
        except:
            print(RED + "problem plotting insStatus: " + str(sys.exc_info()[1]) + RESET)

    def portMonitor(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(4,2, sharex=True)
        fig.suptitle('Port Monitor - ' + os.path.basename(os.path.normpath(self.log.directory)))

        ax[0, 0].set_ylabel('Bytes/Sec (TX)')
        ax[1, 0].set_ylabel('Bytes (TX)')
        ax[2, 0].set_ylabel('Overflows (TX)')
        ax[3, 0].set_ylabel('Bytes Dropped (TX)')
        ax[0, 1].set_ylabel('Bytes/Sec (RX)')
        ax[1, 1].set_ylabel('Bytes (RX)')
        ax[2, 1].set_ylabel('Overflows (RX)')
        ax[3, 1].set_ylabel('ChecksumErrors (RX)')

        for d in self.active_devs:
            activePorts = self.getData(d, DID_PORT_MONITOR, 'activePorts')
            if activePorts.size > 0:
                port_sets = self.getData(d, DID_PORT_MONITOR, 'port')
                for i in range(activePorts[0]):  # note that "activePorts" will probably never change - so just take the first element
                    data = port_sets[:,i]
                    ax[0,0].plot(data['txBytesPerSec'], label=f'{self.log.serials[d]}:{i}')
                    ax[0,1].plot(data['rxBytesPerSec'], label=f'{self.log.serials[d]}:{i}')
                    ax[1,0].plot(data['txBytes'], label=f'{self.log.serials[d]}:{i}')
                    ax[1,1].plot(data['rxBytes'], label=f'{self.log.serials[d]}:{i}')
                    ax[2,0].plot(np.diff(data['txDataDrops']), label=f'{self.log.serials[d]}:{i}')
                    ax[2,1].plot(np.diff(data['rxOverflows']), label=f'{self.log.serials[d]}:{i}')
                    ax[3,0].plot(np.diff(data['txBytesDropped']), label=f'{self.log.serials[d]}:{i}')
                    ax[3,1].plot(np.diff(data['rxChecksumErrors']), label=f'{self.log.serials[d]}:{i}')


        self.legends_add(ax[0,0].legend(ncol=2))
        for b in ax:
            for a in b:
                a.grid(True)

    def gpxPortMonitor(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(4,2, sharex=True)
        fig.suptitle('Port Monitor - ' + os.path.basename(os.path.normpath(self.log.directory)))

        ax[0, 0].set_ylabel('Bytes/Sec (TX)')
        ax[1, 0].set_ylabel('Bytes (TX)')
        ax[2, 0].set_ylabel('Overflows (TX)')
        ax[3, 0].set_ylabel('Bytes Dropped (TX)')
        ax[0, 1].set_ylabel('Bytes/Sec (RX)')
        ax[1, 1].set_ylabel('Bytes (RX)')
        ax[2, 1].set_ylabel('Overflows (RX)')
        ax[3, 1].set_ylabel('ChecksumErrors (RX)')

        for d in self.active_devs:
            activePorts = self.getData(d, DID_GPX_PORT_MONITOR, 'activePorts')
            if activePorts.size > 0:
                port_sets = self.getData(d, DID_GPX_PORT_MONITOR, 'port')
                for i in range(activePorts[0]):
                    data = port_sets[:,i]
                    ax[0,0].plot(data['txBytesPerSec'], label=f'{self.log.serials[d]}:{i}')
                    ax[0,1].plot(data['rxBytesPerSec'], label=f'{self.log.serials[d]}:{i}')
                    ax[1,0].plot(data['txBytes'], label=f'{self.log.serials[d]}:{i}')
                    ax[1,1].plot(data['rxBytes'], label=f'{self.log.serials[d]}:{i}')
                    ax[2,0].plot(np.diff(data['txDataDrops']), label=f'{self.log.serials[d]}:{i}')
                    ax[2,1].plot(np.diff(data['rxOverflows']), label=f'{self.log.serials[d]}:{i}')
                    ax[3,0].plot(np.diff(data['txBytesDropped']), label=f'{self.log.serials[d]}:{i}')
                    ax[3,1].plot(np.diff(data['rxChecksumErrors']), label=f'{self.log.serials[d]}:{i}')

        self.legends_add(ax[0,0].legend(ncol=2))
        for b in ax:
            for a in b:
                a.grid(True)

    def gpxStatus(self, fig=None, axs=None):
        try:
            if fig is None:
                fig = plt.figure()
            ax = fig.subplots(1, 1, sharex=True)
            fig.suptitle('GPX Status - ' + os.path.basename(os.path.normpath(self.log.directory)))

            for d in self.active_devs:
                r = d == self.active_devs[0]    # plot text w/ first device
                cnt = 0
                time = getTimeFromGpsTowMs(self.getData(d, DID_GPX_STATUS, 'timeOfWeekMs'))
                status = self.getData(d, DID_GPX_STATUS, 'status')
                gnssStatus = self.getData(d, DID_GPX_STATUS, 'gnssStatus')
                # lastRstCause, fwUpdateState, initState, runState
                gnssStatus1_rstCause = np.array(list(zip(*gnssStatus[:,0]))[0])
                gnssStatus1_fwUpdate = np.array(list(zip(*gnssStatus[:,0]))[1])
                gnssStatus1_init = np.array(list(zip(*gnssStatus[:,0]))[2])
                gnssStatus1_run = np.array(list(zip(*gnssStatus[:,0]))[3])

                # gnssStatus2_rstCause = np.array(list(zip(*gnssStatus[:,1]))[0])
                # gnssStatus2_fwUpdate = np.array(list(zip(*gnssStatus[:,1]))[1])
                # gnssStatus2_init = np.array(list(zip(*gnssStatus[:,1]))[2])
                # gnssStatus2_run = np.array(list(zip(*gnssStatus[:,1]))[3])

                if time.size and status.size and gnssStatus.size:
                    ind = getValidTimeInd(time)
                    # CXD-1 Init State
                    ax.plot(time[ind], -cnt * 1.5 + (gnssStatus1_init[ind] / 20))                 # / 20 because CXD5610::InitSteps::kDone
                    labelX = 0.02  # axes-fraction: stays pinned near the left edge of the CURRENT view, unlike a fixed data x-value
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS 1 Init State', transform=ax.get_yaxis_transform())
                    cnt += 1

                    # CXD-1 fwUpdate
                    # gnssStatus1_fwUpdate[gnssStatus1_fwUpdate == 255] = -1
                    ax.plot(time[ind], -cnt * 1.5 + ((gnssStatus1_fwUpdate[ind] + 1) / 17))       # / 17 because CXD5610::FirmwareUpdateState::kDone
                    labelX = 0.02  # axes-fraction: stays pinned near the left edge of the CURRENT view, unlike a fixed data x-value
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS 1 fwUpdate', transform=ax.get_yaxis_transform())
                    cnt += 1

                    # CXD-1 Run State
                    ax.plot(time[ind], -cnt * 1.5 + (gnssStatus1_run[ind] / 9))                   # / 9 because CXD5610::RunState::kHardReset
                    labelX = 0.02  # axes-fraction: stays pinned near the left edge of the CURRENT view, unlike a fixed data x-value
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS 1 Run State', transform=ax.get_yaxis_transform())
                    cnt += 1

                    # CXD-1 Reset Cause
                    ax.plot(time[ind], -cnt * 1.5 + (gnssStatus1_rstCause[ind] / 13))             # /13 because eGNSSDriverRstCause::cxdRst_Max
                    labelX = 0.02  # axes-fraction: stays pinned near the left edge of the CURRENT view, unlike a fixed data x-value
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS 1 Reset Cause', transform=ax.get_yaxis_transform())
                    cnt += 1

                    ####  rest of Gpx Status
                    errCnt = (status & 0x0000000F)
                    faultCode = ((status & 0xFF000000) >> 24)

                    ax.plot(time[ind], -cnt * 1.5 + (errCnt[ind] / 16))
                    labelX = 0.02  # axes-fraction: stays pinned near the left edge of the CURRENT view, unlike a fixed data x-value
                    if r: ax.text(labelX, -cnt * 1.5, 'Com parse err count', transform=ax.get_yaxis_transform())
                    cnt += 1

                    ### Comms Detected flags
                    # Shift amounts must match each mask's own bit position (GPX_STATUS_COM0/1/2_RX_TRAFFIC_DETECTED
                    # and GPX_STATUS_USB_RX_TRAFFIC_DETECTED are bits 4-7 -- these were previously shifted by
                    # 8-11, which always evaluates to 0 regardless of the actual bit's state).
                    # SN-8402: bit meaning was inverted (formerly ..._NOT_DETECTED, set = no comms);
                    # 1 now means comms WERE detected in the last 30s, matching the label.
                    ax.plot(time[ind], -cnt * 1.5 + ((status[ind] & 0x00000010) >> 4))
                    if r: ax.text(labelX, -cnt * 1.5, 'Ser0 Comms Detected', transform=ax.get_yaxis_transform())
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + ((status[ind] & 0x00000020) >> 5))
                    if r: ax.text(labelX, -cnt * 1.5, 'Ser1 Comms Detected', transform=ax.get_yaxis_transform())
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + ((status[ind] & 0x00000040) >> 6))
                    if r: ax.text(labelX, -cnt * 1.5, 'Ser2 Comms Detected', transform=ax.get_yaxis_transform())
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + ((status[ind] & 0x00000080) >> 7))
                    if r: ax.text(labelX, -cnt * 1.5, 'USB Comms Detected', transform=ax.get_yaxis_transform())
                    cnt += 1

                    ### General Faults
                    ax.plot(time[ind], -cnt * 1.5 + ((status[ind] & 0x00010000) >> 16))
                    if r: ax.text(labelX, -cnt * 1.5, 'RTK Queue Limited', transform=ax.get_yaxis_transform())
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + ((status[ind] & 0x00100000) >> 20))
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS Rcvr Time Fault', transform=ax.get_yaxis_transform())
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + ((status[ind] & 0x00800000) >> 23))
                    if r: ax.text(labelX, -cnt * 1.5, 'DMA Fault', transform=ax.get_yaxis_transform())
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + (faultCode[ind] / 15))
                    if r: ax.text(labelX, -cnt * 1.5, 'Fatal Fault Code', transform=ax.get_yaxis_transform())
                    cnt += 1
                    cnt += 1

            ax.grid(True)

            self.setup_and_wire_legend()
            return self.saveFigJoinAxes(ax, axs, fig, 'GPX Status')
        except:
            print(RED + "Problem plotting GPX status: " + str(sys.exc_info()[1]) + RESET)

    def gpxHdwStatus(self, fig=None, axs=None):
        try:
            if fig is None:
                fig = plt.figure()
            ax = fig.subplots(1, 1, sharex=True)
            fig.suptitle('GPX Hardware Status - ' + os.path.basename(os.path.normpath(self.log.directory)))

            for d in self.active_devs:
                r = d == self.active_devs[0]    # plot text w/ first device
                cnt = 0
                time = getTimeFromGpsTowMs(self.getData(d, DID_GPX_STATUS, 'timeOfWeekMs'))
                hStatus = self.getData(d, DID_GPX_STATUS, 'hdwStatus')

                if time.size and hStatus.size:
                    ind = getValidTimeInd(time)
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00000001) != 0))
                    labelX = 0.02  # axes-fraction: stays pinned near the left edge of the CURRENT view, unlike a fixed data x-value
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS1 Sat RX', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00000002) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS2 Sat RX', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00000004) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS1 TOW Valid', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00000008) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS2 TOW Valid', transform=ax.get_yaxis_transform())
                    cnt += 1
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00000070) >> 4))
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS1 Reset Count', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00000700) >> 8))
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS2 Reset Count', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00000080) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS1 Fault', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00000800) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS2 Fault', transform=ax.get_yaxis_transform())
                    cnt += 1
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00001000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'FW Update Required', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00004000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Sys Reset Required', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00008000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Flash Write Pending', transform=ax.get_yaxis_transform())
                    cnt += 1
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00010000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Err Com Tx Limited', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00020000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Err Com Rx Overrun', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00040000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Err GNSS1 PPS', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00080000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Err GNSS2 PPS', transform=ax.get_yaxis_transform())
                    cnt += 1
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00100000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Err GNSS1 low CN0', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00200000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Err GNSS2 low CN0', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00400000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Err GNSS1 CN0 IR', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x00800000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Err GNSS2 CN0 IR', transform=ax.get_yaxis_transform())
                    cnt += 1
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x03000000) >> 24))
                    if r: ax.text(labelX, -cnt * 1.5, 'BIT: Off, Running, Passed, Fault', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x04000000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Err Temperature', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x08000000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'GNSS PPS Timesync', transform=ax.get_yaxis_transform())
                    cnt += 1
                    cnt += 1

                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x10000000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Reset Backup Mode', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x20000000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Watchdog Reset', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x30000000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Software Reset', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x40000000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Hardware Reset', transform=ax.get_yaxis_transform())
                    cnt += 1
                    ax.plot(time[ind], -cnt * 1.5 + ((hStatus[ind] & 0x80000000) != 0))
                    if r: ax.text(labelX, -cnt * 1.5, 'Critical Sys Fault', transform=ax.get_yaxis_transform())
                    cnt += 1
                    cnt += 1
                
            ax.grid(True)

            self.setup_and_wire_legend()
            return self.saveFigJoinAxes(ax, axs, fig, 'GPX Hardware Status')
        except:
            print(RED + "problem plotting GPX hdwStatus: " + str(sys.exc_info()[1]) + RESET)


    def gnssStats(self, fig=None, axs=None, did_gnss_pos=DID_GNSS1_POS):
        # try:
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(5, 1, sharex=True, gridspec_kw={'height_ratios': [1, 2, 2, 2, 1]})
        did_gnss_vel = did_gnss_pos+(DID_GNSS1_VEL-DID_GNSS1_POS)
        if did_gnss_pos==DID_GNSS1_POS:
            gnss_num = 1
        else:
            gnss_num = 2
        fig.suptitle('GNSS ' + str(gnss_num) + ' Stats - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0], 'Satellites Used in Solution', '')
        self.configureSubplot(ax[1], 'CNO (dBHz)', 'dBHz')
        self.configureSubplot(ax[2], 'Position Accuracy (m)', 'm')
        self.configureSubplot(ax[3], 'Speed Accuracy: sAcc (m/s)', 'm/s')
        self.configureSubplot(ax[4], 'Status', '')

        plot_legend = 1
        for d in self.active_devs:
            r = d == self.active_devs[0]  # plot text w/ first device
            time = getTimeFromGpsTowMs(self.getData(d, did_gnss_pos, 'timeOfWeekMs'))
            indp = getValidTimeInd(time)
            velTime = getTimeFromGpsTowMs(self.getData(d, did_gnss_vel, 'timeOfWeekMs'))
            indv = getValidTimeInd(velTime)
            gStatus = self.getData(d, did_gnss_pos, 'status')

            ax[0].plot(time[indp], gStatus[indp] & 0xFF, label=self.log.serials[d])
            ax[1].plot(time[indp], self.getData(d, did_gnss_pos, 'cnoMean')[indp], label=self.log.serials[d])
            ax[2].plot(time[indp], self.getData(d, did_gnss_pos, 'hAcc')[indp], 'r', label="hAcc")
            ax[2].plot(time[indp], self.getData(d, did_gnss_pos, 'vAcc')[indp], 'b', label="vAcc")
            ax[2].plot(time[indp], self.getData(d, did_gnss_pos, 'pDop')[indp], 'm', label="pDop")
            if self.log.data[d, DID_GNSS1_RTK_POS] is not []:
                rtktime = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_RTK_POS, 'timeOfWeekMs'))
                if len(rtktime) > 0:
                    ind = getValidTimeInd(rtktime)
                    ax[2].plot(rtktime, self.getData(d, DID_GNSS1_RTK_POS, 'vAcc'), 'g', label="rtkHor")
            ax[3].plot(velTime[indv], self.getData(d, did_gnss_vel, 'sAcc')[indv], label="sAcc")

            if plot_legend:
                plot_legend = 0
                self.legends_add(ax[2].legend(ncol=2))

            cnt = 0
            ax[4].plot(time[indp], -cnt * 1.5 + ((gStatus[indp] & 0x04000000) != 0))
            p1 = ax[4].get_xlim()[0] + 0.02 * (ax[4].get_xlim()[1] - ax[4].get_xlim()[0])
            if r: ax[4].text(p1, -cnt * 1.5, 'RTK Positioning Valid')
            cnt += 1
            ax[4].plot(time[indp], -cnt * 1.5 + ((gStatus[indp] & 0x08000000) != 0))
            if r: ax[4].text(p1, -cnt * 1.5, 'RTK Compassing Valid (fix & hold)')
            cnt += 1
            ax[4].plot(time[indp], -cnt * 1.5 + ((gStatus[indp] & 0x00002000) != 0))
            if r: ax[4].text(p1, -cnt * 1.5, 'GNSS Compass Baseline BAD')
            cnt += 1
            ax[4].plot(time[indp], -cnt * 1.5 + ((gStatus[indp] & 0x00004000) != 0))
            if r: ax[4].text(p1, -cnt * 1.5, 'GNSS Compass Baseline UNSET')
            cnt += 1

        self.setPlotYSpanMin(ax[1], 5)

        self.legends_add(ax[1].legend(ncol=2))
        for a in ax:
            a.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'GNSS Stats')

    def gnss2Stats(self, fig=None, axs=None):
        self.gnssStats(fig=fig, axs=axs, did_gnss_pos=DID_GNSS2_POS)

    def rtkPosStats(self, fig=None, axs=None):
        self.rtkStats("Position", DID_GNSS1_RTK_POS_REL, fig=fig, axs=axs)

    def rtkCmpStats(self, fig=None, axs=None):
        self.rtkStats("Compassing", DID_GNSS2_RTK_CMP_REL, fig=fig, axs=axs)

    def rtkStats(self, name, relDid, fig=None, axs=None):
        # try:
        n_plots = 6
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(n_plots, 1, sharex=True)
        fig.suptitle('RTK ' + name + ' Stats - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0], 'GNSS Fix Type', '')
        self.configureSubplot(ax[1], 'Age of Differential', 's')
        self.configureSubplot(ax[2], 'AR Ratio', '')
        self.configureSubplot(ax[3], 'Base to Rover Distance', 'm')
        self.configureSubplot(ax[4], 'Base to Rover Heading', 'deg')
        self.configureSubplot(ax[5], 'Base to Rover Heading Accuracy', 'deg')

        # Fix type codes a relative RTK solution can report.  relpos() only ever sets the solution
        # status to none, float or fix, and the 2D and 3D codes do not apply to a relative solution
        # at all, so the codes are drawn on consecutive levels.  Plotting the raw codes instead
        # leaves every change confined to the top of the subplot.
        # Fix and hold is reported as a flag beside the fix code rather than as a code of its own.
        # It is only ever set together with a fix, because rtk.fix_status is recomputed every epoch
        # (1 on float, 2 on fix, 3 once holdamb() has run), so it is drawn as the level above 'Fix'.
        fixTypeCodes  = (0, 10, 11, 12)
        fixTypeLabels = ['None', 'Single', 'Float', 'Fix', 'Fix & Hold']
        fixAndHoldLevel = len(fixTypeCodes)
        fixTypeOtherLevel = len(fixTypeLabels)                      # Unexpected codes draw above 'Fix & Hold'
        fixTypeLevel = np.full(32, fixTypeOtherLevel, dtype=int)
        for level, code in enumerate(fixTypeCodes):
            fixTypeLevel[code] = level
        fixTypeUnexpected = False

        for i, d in enumerate(self.active_devs):
            rtkRelTime = getTimeFromGpsTowMs(self.getData(d, relDid, 'timeOfWeekMs'))
            if len(rtkRelTime) == 0:
                continue
            # rtkMiscTime = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_RTK_CMP_MISC, 'timeOfWeekMs'))
            ind = getValidTimeInd(rtkRelTime)
#            if not self.log.compassing:
#                gnss1PosTime = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs'), 1)
#                gnss2PosTime = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_POS, 'timeOfWeekMs'), 1)
#                if len(gnss1PosTime):
#                    indgnss = getValidTimeInd(gnss1PosTime)
#                    fixType = self.getData(d, DID_GNSS1_POS, 'status') >> 8 & 0x1F
#                    ax[0].plot(gnss1PosTime[indgnss], fixType[indgnss], label=self.log.serials[d])
#                elif len(gnss2PosTime):
#                    indgnss = getValidTimeInd(gnss2PosTime)
#                    fixType = self.getData(d, DID_GNSS2_POS, 'status') >> 8 & 0x1F
#                    ax[0].plot(gnss2PosTime[indgnss], fixType[indgnss], label=self.log.serials[d])
#            else:
            # Fix type is taken from the solution status rather than inferred from the AR ratio.
            # An AR ratio of zero means ambiguity resolution was not attempted or did not complete
            # (for example when the LAMBDA search aborts), which is not a single point solution.
            # The relative DIDs have no single point solution to report in any case.
            rtkRelStatus = self.getData(d, relDid, 'status')
            fixType = fixTypeLevel[(rtkRelStatus >> 8) & 0x1F]
            fixTypeUnexpected |= bool(np.any(fixType[ind] >= fixTypeOtherLevel))
            fixType = np.where((rtkRelStatus & GNSS_STATUS_FLAGS_RTK_FIX_AND_HOLD) != 0, fixAndHoldLevel, fixType)
            ax[0].plot(rtkRelTime[ind], fixType[ind], label=self.log.serials[d])
            ax[1].plot(rtkRelTime[ind], self.getData(d, relDid, 'differentialAge')[ind])
            if i == 0:
                ax[2].semilogy(rtkRelTime[ind], np.ones_like(rtkRelTime[ind])*3.0, 'k--')
            ax[2].semilogy(rtkRelTime[ind], self.getData(d, relDid, 'arRatio')[ind])
            dist2base = self.getData(d, relDid, 'baseToRoverDistance')
            dist2base[dist2base > 1e5] = np.nan
            ax[3].plot(rtkRelTime[ind], dist2base[ind])
            ax[4].plot(rtkRelTime[ind], self.getData(d, relDid, 'baseToRoverHeading')[ind]*180.0/np.pi)
            ax[5].plot(rtkRelTime[ind], self.getData(d, relDid, 'baseToRoverHeadingAcc')[ind]*180.0/np.pi)
            self.legends_add(ax[0].legend(ncol=2))

        self.setPlotYSpanMin(ax[1], 0.5)    # Differential age
        self.setPlotYSpanMin(ax[3], 1.0)    # Distance to base

        labels = list(fixTypeLabels) + (['Other'] if fixTypeUnexpected else [])
        ax[0].set_yticks(range(len(labels)))
        ax[0].set_yticklabels(labels)

        for a in ax:
            a.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'rtk'+name+'Stats')

    def rtkBaselineVector(self, fig=None, axs=None):
        name = "Compassing"
        relDid = DID_GNSS2_RTK_CMP_REL

        # try:
        n_plots = 2
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(n_plots, 1, sharex=True)
        fig.suptitle('RTK ' + name + ' Stats - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0], 'Base to Rover N', 'm')
        self.configureSubplot(ax[1], 'Base to Rover E', 'm')

        for i, d in enumerate(self.active_devs):
            rtkRelTime = getTimeFromGpsTowMs(self.getData(d, relDid, 'timeOfWeekMs'))
            gnss1PosTime = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs'))
            gnssLla = self.getData(d, DID_GNSS1_POS, 'lla', True)
            if len(gnssLla) == 0:
                continue
            baseToRoverECEF = self.getData(d, relDid, 'baseToRoverVector')

            if rtkRelTime.size:
                qe2n = quat_ecef2ned(gnssLla[-1,:]*np.pi/180.0)
                baselineNED = quatConjRot(qe2n, baseToRoverECEF)
                # gnssHeading = np.arctan2(baselineNED[:,1], baselineNED[:,0])

                ax[0].plot(rtkRelTime, baselineNED[:,0])
                ax[1].plot(rtkRelTime, baselineNED[:,1])

            heading = self.gpx1Heading()
            if heading is not None:
                gpxTime = heading[0]
                gpxBaselineNED = heading[1]
                gpxHeading = heading[2]

            if len(gpxTime) == 0 or len(gpxBaselineNED) == 0:
                continue

                ax[0].plot(gpxTime, gpxBaselineNED[:,0], label="GPX")
                ax[1].plot(gpxTime, gpxBaselineNED[:,1], label="GPX")

            self.legends_add(ax[0].legend(ncol=2))

        for a in ax:
            a.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'rtk'+name+'BaseToRoverVector')


    ############################################################################
    # RTK observations helper functions

    def merge_obs_epochs(self, gnss_data):
        if len(gnss_data) == 0:
            return []

        # A message holds part of one epoch, so rows sharing an observation time belong together.
        # The messages are flattened once and the rows grouped by that time, rather than walking
        # the messages one at a time and concatenating each epoch separately.
        chunks = list(gnss_data)
        # The dtype is passed explicitly.  Without it concatenate promotes the structured dtype
        # pairwise across every message, which costs more than the copy itself.  Should the messages
        # not all share one format, promotion is left to concatenate.
        dtype = chunks[0].dtype
        if any(c.dtype != dtype for c in chunks):
            dtype = None
        obs_all = np.concatenate(chunks, dtype=dtype)
        obs_all = obs_all[obs_all['time']['time'] != 0]     # Trim invalid rows
        if len(obs_all) == 0:
            return []

        t_row = obs_all['time']['time'] + obs_all['time']['sec']
        start = np.flatnonzero(np.concatenate(([True], np.abs(np.diff(t_row)) > 1e-6)))
        stop = np.concatenate((start[1:], [len(t_row)]))
        epochs = [(float(t_row[a]), obs_all[a:b]) for a, b in zip(start, stop)]

        # Drop epochs whose observation time belongs to a different time domain.  Observations
        # logged before the receiver has resolved the GPS week carry a time near the GPS epoch,
        # which stretches the x axis of every plot built from these epochs and compresses the rest
        # of the log into a vertical line at the right hand edge.
        if len(epochs) > 1:
            keep = getValidTimeInd(np.array([t for t, _ in epochs]))
            epochs = [epoch for epoch, valid in zip(epochs, keep) if valid]

        return epochs


    def build_obs_matrices(self, epochs):

        if len(epochs) == 0:
            return None
        Nf = len(epochs[0][1]['P'][0])
        Nt = len(epochs)

        # Flatten the epochs into a single set of rows, each tagged with the epoch it came from, so
        # that the matrices are filled by indexed assignment instead of by iterating over every
        # observation of every epoch.
        obs_all = np.concatenate([obs for _, obs in epochs], dtype=epochs[0][1].dtype)
        row_epoch = np.repeat(np.arange(Nt), [len(obs) for _, obs in epochs])
        t = np.array([t_epoch for t_epoch, _ in epochs], dtype=float)

        # Satellite columns.  Every satellite present is given a column, including one seen only in
        # rows that are skipped below, so that the column layout does not depend on the data.
        sat_all = obs_all['sat'].astype(int)
        sat = np.unique(sat_all)
        Nsat = len(sat)
        row_sat = np.searchsorted(sat, sat_all)

        P_all = obs_all['P']
        L_all = obs_all['L']
        D_all = obs_all['D']
        LLI_all = obs_all['LLI']

        # Skip observations with missing L1
        row_keep = (P_all[:, 0] != 0) & (L_all[:, 0] != 0)

        P = np.full((Nf, Nsat, Nt), np.nan)
        L = np.full((Nf, Nsat, Nt), np.nan)
        D = np.full((Nf, Nsat, Nt), np.nan)
        LLI = np.zeros((Nf, Nsat, Nt))

        for f in range(Nf):
            for dst, src in ((P, P_all), (L, L_all), (D, D_all)):
                valid = row_keep & (src[:, f] != 0)
                dst[f, row_sat[valid], row_epoch[valid]] = src[valid, f]
            LLI[f, row_sat[row_keep], row_epoch[row_keep]] = LLI_all[row_keep, f]

        return t, sat, P, L, D, LLI
    

    def align_epochs(self, epochs1, epochs2, eps=1e-6):

        # map time to obs
        map2 = {round(t, 6): obs for t, obs in epochs2}
        aligned = []
        for t1, obs1 in epochs1:
            key = round(t1, 6)
            if key not in map2:
                continue

            obs2 = map2[key]
            aligned.append((t1, obs1, obs2))
        return aligned
    ############################################################################


    def rtkObsGNSS1(self, fig=None, axs=None):
        if self.log.compassing:
            self.rtkObs("Compassing", DID_GNSS1_RAW, fig=fig, axs=axs)


    def rtkObsGNSS2(self, fig=None, axs=None):
        if self.log.compassing:
            self.rtkObs("Compassing", DID_GNSS2_RAW, fig=fig, axs=axs)


    def rtkObs(self, name, relDid, fig=None, axs=None):
        if len(self.active_devs) == 0:
            return

        n_plots = 8
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(n_plots, 1, sharex=True)
        fig.suptitle('GNSS Receiver Observations')
        self.configureSubplot(ax[0], 'L1 Pseudorange', 'm')
        self.configureSubplot(ax[1], 'L5 Pseudorange', 'm')
        self.configureSubplot(ax[2], 'L1 Carier Phase', 'cycles')
        self.configureSubplot(ax[3], 'L5 Carier Phase', 'cycles')
        self.configureSubplot(ax[4], 'L1 Doppler')
        self.configureSubplot(ax[5], 'L5 Doppler')
        self.configureSubplot(ax[6], 'L1 LLI')
        self.configureSubplot(ax[7], 'L5 LLI')

        for idev, d in enumerate(self.active_devs):
            gnss_data = self.log.data[d, relDid][0]
            if len(gnss_data) == 0:
                continue
            
            # Merge chunks belonging to the same epoch
            epochs = self.merge_obs_epochs(gnss_data)
            if len(epochs) == 0:
                continue

            # Build dense observation matrices
            result = self.build_obs_matrices(epochs)

            if result is None:
                continue

            t, sat, P, L, D, LLI = result
            Nsat = len(sat)

            # Plot
            for k in range(Nsat):

                ax[0].plot(t, P[0, k, :], label=f'Sat {sat[k]}')
                ax[1].plot(t, P[1, k, :])

                ax[2].plot(t, L[0, k, :])
                ax[3].plot(t, L[1, k, :])

                ax[4].plot(t, D[0, k, :])
                ax[5].plot(t, D[1, k, :])

                ax[6].plot(t, LLI[0, k, :])
                ax[7].plot(t, LLI[1, k, :])

            handles, labels = ax[0].get_legend_handles_labels()
            fig.legend(handles, labels, loc='center left', bbox_to_anchor=(0.9, 0.5), ncol=1, borderaxespad=0.)
            fig.subplots_adjust(right=0.88)

        for a in ax:
            a.grid(True)
        self.setup_and_wire_legend()

        return self.saveFigJoinAxes(ax, axs, fig, 'rtk' + name + 'obs')


    def rtkObsDoubleDiff(self, fig=None, axs=None):
        name = "Compassing"
        if len(self.active_devs) == 0:
            return
        d = self.active_devs[0]
        gnss1 = self.log.data[d, DID_GNSS1_RAW][0]
        gnss2 = self.log.data[d, DID_GNSS2_RAW][0]
        if len(gnss1) == 0 or len(gnss2) == 0:
            return
        
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(8, 1, sharex=True)
        fig.suptitle('RTK Rover-Base Double Differences')
        self.configureSubplot(ax[0], 'L1 Pseudorange Difference', 'm')
        self.configureSubplot(ax[1], 'L5 Pseudorange Difference', 'm')
        self.configureSubplot(ax[2], 'L1 Carrier Phase Difference', 'cycles')
        self.configureSubplot(ax[3], 'L5 Carrier Phase Difference', 'cycles')
        self.configureSubplot(ax[4], 'L1 Receiver-1 SNR', 'dB*Hz')
        self.configureSubplot(ax[5], 'L5 Receiver-1 SNR', 'dB*Hz')
        self.configureSubplot(ax[6], 'L1 Receiver-2 SNR', 'dB*Hz')
        self.configureSubplot(ax[7], 'L5 Receiver-2 SNR', 'dB*Hz')

        # for idev, d in enumerate(self.active_devs):
        #     gnss1 = self.log.data[d, DID_GNSS1_RAW][0]
        #     gnss2 = self.log.data[d, DID_GNSS2_RAW][0]

        # Parse data, merge chunks into observation epochs, and align the epochs
        epochs1 = self.merge_obs_epochs(gnss1)
        epochs2 = self.merge_obs_epochs(gnss2)
        epochs  = self.align_epochs(epochs1, epochs2)
        if len(epochs) == 0:
            return

        # number of frequencies
        Nf = len(epochs[0][1]['P'][0])

        sat_set = set()
        for _, obs1, obs2 in epochs:
            sat_set.update(map(int, obs1['sat']))
            sat_set.update(map(int, obs2['sat']))
        sat = np.array(sorted(sat_set))
        sat_map = {s: i for i, s in enumerate(sat)}

        Nt = len(epochs)
        Nsat = len(sat)

        t = np.empty(Nt)

        # storage arrays (double differences)
        dP = np.full((Nf, Nsat, Nt), np.nan)
        dL = np.full((Nf, Nsat, Nt), np.nan)
        snr1 = np.full((Nf, Nsat, Nt), np.nan)
        snr2 = np.full((Nf, Nsat, Nt), np.nan)

        # fill data arrays
        for it, (t_epoch, obs1, obs2) in enumerate(epochs):

            t[it] = t_epoch
            sats1 = obs1['sat']
            sats2 = obs2['sat']
            P1 = obs1['P']
            L1 = obs1['L']
            P2 = obs2['P']
            L2 = obs2['L']
            sn1 = obs1['SNR']
            sn2 = obs2['SNR']
            
            # single differences
            dP_single = {}
            dL_single = {}
            i = j = 0
            while i < len(sats1) and j < len(sats2):

                s1 = sats1[i]
                s2 = sats2[j]

                if s1 < s2:
                    i += 1
                    continue
                if s1 > s2:
                    j += 1
                    continue

                isat = sat_map[int(s1)]
                P1_i = P1[i]
                P2_j = P2[j]
                L1_i = L1[i]
                L2_j = L2[j]
                sn1_i = sn1[i]
                sn2_j = sn2[j]

                # Invalid data if L1 is missing
                if P1_i[0] == 0 or P2_j[0] == 0 or L1_i[0] == 0 or L2_j[0] == 0:
                    i += 1
                    j += 1
                    continue

                dP_i = np.full(Nf, np.nan)
                dL_i = np.full(Nf, np.nan)
                valid_any = False

                for f in range(Nf):
                    p1 = P1_i[f]
                    p2 = P2_j[f]
                    l1 = L1_i[f]
                    l2 = L2_j[f]
                    # pseudorange
                    if p1 != 0 and p2 != 0:
                        dP_i[f] = p1 - p2
                        valid_any = True
                    # carrier phase
                    if l1 != 0 and l2 != 0:
                        dL_i[f] = l1 - l2

                if valid_any:
                    dP_single[s1] = dP_i
                    dL_single[s1] = dL_i
                    idx = sat_map[int(s1)]
                    sn1_i = sn1[i]
                    sn2_j = sn2[j]
                    for f in range(Nf):
                        if sn1_i[f] != 0 and sn2_j[f] != 0:
                            snr1[f, idx, it] = sn1_i[f]
                            snr2[f, idx, it] = sn2_j[f]
                i += 1
                j += 1
            
            # double diffrences
            if len(dP_single) == 0:
                continue

            ref_sat = next(iter(dP_single.keys()))

            dP_ref = dP_single[ref_sat]
            dL_ref = dL_single[ref_sat]

            for sat_id, dP_i in dP_single.items():

                if sat_id == ref_sat:
                    continue
                isat = sat_map[int(sat_id)]
                dP[:, isat, it] = dP_i - dP_ref
                dL[:, isat, it] = dL_single[sat_id] - dL_ref

        # plot
        for k in range(Nsat):
            ax[0].plot(t, dP[0, k, :], label=f'Sat {sat[k]}')
            ax[1].plot(t, dP[1, k, :])
            ax[2].plot(t, dL[0, k, :])
            ax[3].plot(t, dL[1, k, :])
            ax[4].plot(t, snr1[0, k, :] * 0.25)
            ax[5].plot(t, snr1[1, k, :] * 0.25)
            ax[6].plot(t, snr2[0, k, :] * 0.25)
            ax[7].plot(t, snr2[1, k, :] * 0.25)

        handles, labels = ax[0].get_legend_handles_labels()
        fig.legend(handles, labels, loc='center left', bbox_to_anchor=(0.9, 0.5), ncol=1, borderaxespad=0.)
        fig.subplots_adjust(right=0.88)
        for a in ax:
            a.grid(True)
        self.setup_and_wire_legend()

        return self.saveFigJoinAxes(ax, axs, fig, 'rtk' + name + 'obs_dd')


    def rtkPosMisc(self, fig=None, axs=None):
        self.rtkMisc("Position", DID_GNSS1_RTK_POS_MISC, fig=fig, axs=axs)

    def rtkCmpMisc(self, fig=None, axs=None):
        self.rtkMisc("Position", DID_GNSS2_RTK_CMP_MISC, fig=fig, axs=axs)

    def rtkMisc(self, name, miscDid, fig=None, axs=None):
        # try:
        n_plots = 10
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(5, 2, sharex=True)
        fig.suptitle('RTK ' + name + ' Misc - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0,0], 'GPS Observation Count - Rover', '')
        self.configureSubplot(ax[0,1], 'GPS Observation Count - Base', '')
        self.configureSubplot(ax[1,0], 'Galileo Observation Count - Rover', '')
        self.configureSubplot(ax[1,1], 'Galileo Observation Count - Base', '')
        self.configureSubplot(ax[2,0], 'Beidou Observation Count - Rover', '')
        self.configureSubplot(ax[2,1], 'Beidou Observation Count - Base', '')
        self.configureSubplot(ax[3,0], 'SBAS Count Base', '')
        self.configureSubplot(ax[3,1], 'Correction checksum failure count', '')
        self.configureSubplot(ax[4,0], 'Time to First Fix', 's')
        self.configureSubplot(ax[4,1], 'Base Antenna Position Count', '')

        for i, d in enumerate(self.active_devs):
            # rtkRelTime = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_RTK_POS_REL, 'timeOfWeekMs'))
            rtkMiscTime = getTimeFromGpsTowMs(self.getData(d, miscDid, 'timeOfWeekMs'))
            if len(rtkMiscTime) == 0:
                continue
            ax[0,0].plot(rtkMiscTime, self.getData(d, miscDid, 'roverGpsObservationCount'))
            ax[0,1].plot(rtkMiscTime, self.getData(d, miscDid, 'baseGpsObservationCount'))
            ax[1,0].plot(rtkMiscTime, self.getData(d, miscDid, 'roverGalileoObservationCount'))
            ax[1,1].plot(rtkMiscTime, self.getData(d, miscDid, 'baseGalileoObservationCount'))
            ax[2,0].plot(rtkMiscTime, self.getData(d, miscDid, 'roverBeidouObservationCount'))
            ax[2,1].plot(rtkMiscTime, self.getData(d, miscDid, 'baseBeidouObservationCount'))
            ax[3,0].plot(rtkMiscTime, self.getData(d, miscDid, 'baseSbasCount'))
            ax[3,1].plot(rtkMiscTime, self.getData(d, miscDid, 'correctionChecksumFailures'))
            ax[4,0].plot(rtkMiscTime, self.getData(d, miscDid, 'timeToFirstFixMs')*0.001)
            ax[4,1].plot(rtkMiscTime, self.getData(d, miscDid, 'baseAntennaCount'))

            for a in ax:
                for b in a:
                    b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'rtk'+name+'Misc')

    def rtkRel(self, fig=None, axs=None):
        # try:
        n_plots = 3
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(3, 1, sharex=True)
        fig.suptitle('RTK Rel - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0], 'GNSS Base to Rover Heading', '')
        self.configureSubplot(ax[1], 'GNSS Base to Rover Distance', '')

        for i, d in enumerate(self.active_devs):
            rtkRelTime = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_RTK_POS_REL, 'timeOfWeekMs'))
            if len(rtkRelTime) == 0:
                continue
            ax[0].plot(rtkRelTime, self.getData(d, DID_GNSS1_RTK_POS_REL, 'baseToRoverHeading')*RAD2DEG)
            ax[1].plot(rtkRelTime, self.getData(d, DID_GNSS1_RTK_POS_REL, 'baseToRoverDistance'))

            for a in ax:
                a.grid(True)


        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'rtkRel')

    def gnssEphemeris(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        # Build array of SV present in the logs
        sv = np.empty(0, dtype = int)
        for d in self.active_devs:
            satData1 = self.log.data[d, DID_GNSS1_SAT]
            if satData1.size == 0:
                continue
            for data in satData1:
                rng = range(data['numSats'])
                gnss = data['sat'][rng]['gnssId']
                sat = data['sat'][rng]['svId']
                sat[gnss==3] = sat[gnss==3] + 32
                ind_new = ~np.isin(sat, sv)
                if any(ind_new):
                    sv = np.append(sv, sat[ind_new])
        Nsat = len(sv)
        if Nsat == 0:
            return
        sv = np.sort(sv)

        # Array of ephemeris counts (Nsat x samples x Ndevices)
        ephData = np.zeros([Nsat, len(satData1), len(self.active_devs)])
        for d in self.active_devs:
            satData1 = self.log.data[d, DID_GNSS1_SAT]
            time = getTimeFromGpsTowMs(satData1['timeOfWeekMs'], 1)
            for i, data in enumerate(satData1):
                rng = range(data['numSats'])
                status = data['sat'][rng]['status'] >> 12 & 0x7
                gnss = data['sat'][rng]['gnssId']
                sat = data['sat'][rng]['svId']
                # convert SV prn to RTKlib prn: add 32 (max number of GPS satellites) to Galileo, assuming no GLONASS satellites in the data (PRN sequence: [GPS, Galileo])
                sat[gnss==3] = sat[gnss==3] + 32
                ephData[np.isin(sv,sat),i,d] = status[rng]

        # Delete SV that have zero ephemeris entries
        ind = ephData > 0
        del_ind = []
        for j, sat in enumerate(sv):
            if not np.any(ind[j,:,:]):
                del_ind.append(j)
        sv = np.delete(sv, del_ind)
        ephData = np.delete(ephData, (del_ind), axis=0)
        Nsat = len(sv)
        if Nsat == 0:
            return

        cols = 4
        rows = math.ceil(Nsat/float(cols))
        ax = fig.subplots(rows, cols, sharex=True)
        fig.suptitle('Ephemeris Counters - ' + os.path.basename(os.path.normpath(self.log.directory)))

        for d in self.active_devs:
            for j, sat in enumerate(sv):
                ax[j % rows, j // rows].set_title('SV '+ str(sat))
                ax[j % rows, j // rows].title.set_fontsize(8)
                ax[j % rows, j // rows].plot(time, ephData[j,:,d], label=self.log.serials[d])

        self.legends_add(ax[0,0].legend(ncol=2))
        for a in ax:
            for b in a:
                b.grid(True)
                b.yaxis.set_major_locator(MaxNLocator(integer=True))


    def loadGyros(self, device, did):
        return self.loadIMU(device, accelSensor=0, did=did)
    def loadAccels(self, device, did):
        return self.loadIMU(device, accelSensor=1, did=did)
    
    def loadIMU(self, device, accelSensor, did):   # 0 = gyro, 1 = accelerometer
        imu1 = None
        imu2 = None
        imu3 = None
        imu4 = None
        imu5 = None
        imuCount = 0
        time = None
        dt = None

        if did == DID_IMUS_RAW or did == DID_IMUS_UNCAL or did == DID_IMUS:
            useImus = True
        else:
            useImus = False

        if accelSensor==0:
            imu1 = self.getData(device, did, 'theta').copy()
        else:
            imu1 = self.getData(device, did, 'vel').copy()

        if np.shape(imu1)[0] != 0 and not useImus:  # DID_PIMU
            name = self.getDidName(did)
            # time = self.getData(device, DID_IMU_RAW, 'time')     # to plot raw gyro data
            time = self.getData(device, did, 'time')
            dt = self.getData(device, did, 'dt') 
            # Convert from preintegrated IMU to IMU.
            imu1 = imu1 / dt[:, None]
            imuCount = 1

        else:
            time = self.getData(device, DID_REFERENCE_PIMU, 'time')
            name = self.getDidName(DID_REFERENCE_PIMU)

            if time.size > 5: # DID_REFERENCE_PIMU, ignore data if there are just a few RefIMU data points (logging bug?)
                dt = self.getData(device, DID_REFERENCE_PIMU, 'dt')
                if accelSensor == 0:
                    # Gyro
                    refTheta = self.getData(device, DID_REFERENCE_PIMU, 'theta')
                    ref = refTheta / dt[:,None]
                else:
                    # Accel
                    refVel = self.getData(device, DID_REFERENCE_PIMU, 'vel')
                    ref = refVel / dt[:,None]
                # Use the computed reference data directly as imu1
                imu1 = ref
                imuCount = 1

            else:
                time = self.getData(device, did, 'time')
                name = self.getDidName(did)

                if len(time) != 0 and not useImus:
                    I = self.getData(device, did, 'I')
                    dt = time[1:] - time[:-1]
                    dt = np.append(dt, dt[-1])
                    imu1 = np.array([s[accelSensor] for s in I])
                    imuCount = 1

                    if REMOVE_IMU_SLOPE:
                        for i in range(imu1.shape[1]):
                            imu1[:,i] = detrend(imu1[:,i], type='linear')

                    if REMOVE_IMU_SPIKES:
                        # Remove spikes in data by replacing with average of adjacent samples
                        # Guard against very short arrays where neighbor-based indexing would fail
                        if imu1.shape[0] >= 2:
                            for i in range(imu1.shape[1]):
                                spike_idx = np.where(abs(imu1[:,i]) >= (0.5 * DEG2RAD))[0]
                                for j in spike_idx:
                                    prev = imu1[j-1, i] if j > 0 else imu1[j+1, i]
                                    nxt  = imu1[j+1, i] if j < len(imu1)-1 else imu1[j-1, i]
                                    imu1[j, i] = (prev + nxt) / 2.0

                else:   
                    time = self.getData(device, did, 'time')
                    name = self.getDidName(did)

                    if len(time) != 0: # DID_IMUS_RAW 
                        I = self.getData(device, did, 'I')
                        imuStatus = self.getData(device, did, 'status')
                        dt = time[1:] - time[:-1]
                        dt = np.append(dt, dt[-1])
                        imu1 = np.array([s[0][accelSensor] for s in I])
                        imu2 = np.array([s[1][accelSensor] for s in I])
                        imu3 = np.array([s[2][accelSensor] for s in I])
                        imu4 = np.array([s[3][accelSensor] for s in I])
                        imu5 = np.array([s[4][accelSensor] for s in I])
                        imuCount = self.log.c_log.numImuDevices

        if self.log.serials[device] != 'Ref INS':
            time = getTimeFromGpsTow(time + self.getSysTimeToGpsTowOffset(device))
        # else: # HACK: to correct for improper SPAN INS direction and gyro scalar
        #     tmp = np.copy(imu1)   
        #     tmp *= 125.0 
        #     imu1[:,0] =  tmp[:,1]
        #     imu1[:,1] =  tmp[:,0]
        #     imu1[:,2] = -tmp[:,2]

        imus = [imu1, imu2, imu3, imu4, imu5]
        imus = imus[:imuCount]
        return (name, time, dt, imus)

    def loadReferenceImu(self, device, accelSensor):
        """Return (time, data) of DID_REFERENCE_IMU logged by a device, or (None, None) if it has none.

        time is converted to GPS time the same way as loadIMU() converts the device's own IMU time, so the reference
        overlays the device's IMU plots. data is the angular rate (rad/s, accelSensor=0) or acceleration (m/s^2,
        accelSensor=1), in the frame in which the device reports it.
        """
        time = self.getData(device, DID_REFERENCE_IMU, 'time')
        if np.size(time) == 0:
            return (None, None)
        I = self.getData(device, DID_REFERENCE_IMU, 'I')
        data = np.array([s[accelSensor] for s in I])
        if self.log.serials[device] != 'Ref INS':
            time = getTimeFromGpsTow(time + self.getSysTimeToGpsTowOffset(device))
        return (time, data)

    def imusRawPqrCombined(self, fig=None, axs=None):
        self.imuPQR(did=DID_IMUS_RAW, fig=fig, axs=axs, combineImus=True)
    def imusRawAccCombined(self, fig=None, axs=None):
        self.imuAcc(did=DID_IMUS_RAW, fig=fig, axs=axs, combineImus=True)

    def imusRawPqr(self, fig=None, axs=None):
        self.imuPQR(did=DID_IMUS_RAW, fig=fig, axs=axs, combineImus=False, matchRowYAxis=True)
    def imusRawAcc(self, fig=None, axs=None):
        self.imuAcc(did=DID_IMUS_RAW, fig=fig, axs=axs, combineImus=False, matchRowYAxis=True)
    def imusPqr(self, fig=None, axs=None):
        self.imuPQR(did=DID_IMUS, fig=fig, axs=axs, combineImus=False)
    def imusAcc(self, fig=None, axs=None):
        self.imuAcc(did=DID_IMUS, fig=fig, axs=axs, combineImus=False)
    def imusUncalPqr(self, fig=None, axs=None):
        self.imuPQR(did=DID_IMUS_UNCAL, fig=fig, axs=axs, combineImus=False)
    def imusUncalAcc(self, fig=None, axs=None):
        self.imuAcc(did=DID_IMUS_UNCAL, fig=fig, axs=axs, combineImus=False)

    def imuPQR(self, did=DID_IMU, fig=None, axs=None, combineImus=False, matchRowYAxis=False):
        if fig is None:
            fig = plt.figure()

        refTime = []
        refSnr = []
        for d in self.active_devs:
            refTime_ = self.getData(d, DID_REFERENCE_PIMU, 'time')
            # Ignore data if there are just a few RefIMU data points (logging bug?)
            if refTime_.size > 5:
                refTheta = self.getData(d, DID_REFERENCE_PIMU, 'theta')
                refDt = self.getData(d, DID_REFERENCE_PIMU, 'dt')
                refSnr.append(refTheta / refDt[:,None])
                refTime.append(refTime_)

        (name, time, dt, sensors) = self.loadGyros(0, did=did)
        if len(time) == 0:  # No DID_IMU data, try loading from DID_PIMU
            did = DID_PIMU
            (name, time, dt, sensors) = self.loadGyros(0, did=did)
        fig.suptitle(name + ' PQR - ' + os.path.basename(os.path.normpath(self.log.directory)))

        plotResidual = (len(sensors)==1 or combineImus) and self.residual
        if len(sensors):
            ax = fig.subplots(3, (2 if plotResidual else 1 if combineImus else len(sensors)), sharex=True, sharey='row' if matchRowYAxis else False, squeeze=False)
        if plotResidual:
            for d in self.active_devs:
                if self.log.serials[d] == 'Ref INS' or combineImus:
                    (name, time, dt, sensors) = self.loadGyros(d, did=did)
                    refTime = time
                    if combineImus:
                        refSnr = sum(sensors) / len(sensors)
                    else:
                        refSnr = sensors[0]
                    continue

        print('SN, Axis, mean (deg/s), std (deg/s)')
        for dev_idx, d in enumerate(self.active_devs):
            (name, time, dt, sensors) = self.loadGyros(d, did=did)
            if len(sensors):
                for i in range(3):
                    axislable = 'P' if (i == 0) else 'Q' if (i==1) else 'R'
                    for n, snr in enumerate(sensors):
                        if n<len(sensors):
                            if snr is not None and snr.size > 0 and snr.ndim == 2 and snr.shape[1] >= 3:
                                snr = quatRot(self.log.mount_bias_quat[d,:], snr)
                                mean = np.mean(snr[:, i])
                                std = np.std(snr[:, i])
                                alable = 'Gyr'
                                if len(sensors) > 1 and not combineImus:
                                    alable += '%d ' % n
                                else:
                                    alable += ' '
                                if combineImus:
                                    suffix = ["-0", "-1", "-2"] + [f"-{i}" for i in range(3, len(sensors))]
                                    label = str(self.log.serials[d]) + suffix[n]
                                else:
                                    label = str(self.log.serials[d])
                                if combineImus:
                                    n = 0
                                self.configureSubplot(ax[i, n], alable + axislable + ' (deg/s), mean: %.4g, std: %.3g' % (mean*180.0/np.pi, std*180.0/np.pi), 'deg/s')
                                print('%s, %s%s, %.4g, %.3g' % (label, alable.strip(), axislable, mean*180.0/np.pi, std*180.0/np.pi))
                                ax[i, n].plot(time, snr[:, i] * 180.0/np.pi, label=label)
                                if plotResidual and (len(refTime) != 0) and self.log.serials[d] != 'Ref INS':
                                    self.configureSubplot(ax[i,1], 'Residual', 'deg/s')
                                    intSnr = np.empty_like(refSnr)
                                    intSnr[:,i] = np.interp(refTime, time, snr[:,i], right=np.nan, left=np.nan)
                                    resSnr = intSnr - refSnr
                                    ax[i,1].plot(refTime, resSnr[:,i]*RAD2DEG, label=(label if dev_idx==0 else None))

        if not plotResidual:
            for dev_idx, d in enumerate(self.active_devs):
                if len(refTime) > 0 and len(refTime[d]) > 0: # and dev_idx == 0:    # Only plot reference IMU for first device
                    for i in range(3):
                        if dev_idx == 0:
                            plabel = 'reference'
                        else:
                            plabel = ''
                        ax[i, 0].plot(refTime[d], refSnr[d][:, i] * 180.0/np.pi, color='black', linestyle = 'dashed', label = plabel)

        if not 'ax' in locals():
            return

        if self.showReference:
            # Overlay DID_REFERENCE_IMU on every IMU column (the residual column, if shown, is left as is)
            refLabeled = False
            for d in self.active_devs:
                (refImuTime, refImuPqr) = self.loadReferenceImu(d, accelSensor=0)
                if refImuTime is None:
                    continue
                for i in range(3):
                    for col in range(1 if (combineImus or plotResidual) else len(sensors)):
                        label = 'DID_REFERENCE_IMU' if (i == 0 and not refLabeled) else None
                        ax[i, col].plot(refImuTime, refImuPqr[:, i] * RAD2DEG, color='black', linestyle='dotted', label=label)
                        if label:
                            refLabeled = True

        for i in range((1 if combineImus else len(sensors))):
            self.legends_add(ax[0][i].legend(ncol=2))
            if plotResidual:
                self.legends_add(ax[0,1].legend(ncol=2))
                for i in range(3):
                    self.setPlotYSpanMin(ax[i,1], 1.0)
        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'pqrIMU')

    def imuAcc(self, did=DID_IMU, fig=None, axs=None, combineImus=False, matchRowYAxis=False):
        if fig is None:
            fig = plt.figure()

        refTime = []
        refSnr = []
        for d in self.active_devs:
            refTime_ = self.getData(d, DID_REFERENCE_PIMU, 'time')
            if refTime_.size > 5:
                refVel = self.getData(d, DID_REFERENCE_PIMU, 'vel')
                refDt = self.getData(d, DID_REFERENCE_PIMU, 'dt')
                refSnr.append(refVel / refDt[:,None])
                refTime.append(refTime_)

        (name, time, dt, sensors) = self.loadAccels(0, did=did)
        if len(time) == 0:  # No DID_IMU data, try loading from DID_PIMU
            did = DID_PIMU
            (name, time, dt, sensors) = self.loadAccels(0, did=did)
        fig.suptitle(name + ' Accelerometer - ' + os.path.basename(os.path.normpath(self.log.directory)))

        plotResidual = (len(sensors)==1 or combineImus) and self.residual
        if len(sensors):
            ax = fig.subplots(3, (2 if plotResidual else 1 if combineImus else len(sensors)), sharex=True, sharey='row' if matchRowYAxis else False, squeeze=False)
        if plotResidual:
            for d in self.active_devs:
                if self.log.serials[d] == 'Ref INS' or combineImus:
                    (name, time, dt, sensors) = self.loadAccels(d, did=did)
                    refTime = time
                    if combineImus:
                        refSnr = sum(sensors) / len(sensors)
                    else:
                        refSnr = sensors[0]
                    continue

        for dev_idx, d in enumerate(self.active_devs):
            (name, time, dt, sensors) = self.loadAccels(d, did=did)
            if len(sensors):
                for i in range(3):
                    axislable = 'X' if (i == 0) else 'Y' if (i==1) else 'Z'
                    for n, sensor in enumerate(sensors):
                        if n<len(sensors):
                            if np.all(sensor) is not None:
                                mean = np.mean(sensor[:, i])
                                std = np.std(sensor[:, i])
                                alable = 'Acc'
                                if len(sensors) > 1 and not combineImus:
                                    alable += '%d ' % n
                                else:
                                    alable += ' '
                                if combineImus:
                                    suffix = ["-0", "-1", "-2"] + [f"-{i}" for i in range(3, len(sensors))]
                                    label = str(self.log.serials[d]) + suffix[n]
                                else:
                                    label = str(self.log.serials[d])
                                if combineImus:
                                    n = 0
                                self.configureSubplot(ax[i, n], alable + axislable + ' (m/s^2), mean: %.4g, std: %.3g' % (mean, std), 'm/s^2')
                                if did == DID_IMUS:
                                    print('%s %s%s (m/s^2), mean: %.4g, std: %.3g' % (label, alable, axislable, mean, std))
                                ax[i, n].plot(time, sensor[:, i], label=label)
                                if plotResidual and (len(refTime) != 0) and self.log.serials[d] != 'Ref INS':
                                    self.configureSubplot(ax[i,1], 'Residual', 'm/s^2')
                                    intSnr = np.empty_like(refSnr)
                                    intSnr[:,i] = np.interp(refTime, time, sensor[:,i], right=np.nan, left=np.nan)
                                    resSnr = intSnr - refSnr
                                    ax[i,1].plot(refTime, resSnr[:,i], label=(label if dev_idx==0 else None))

        if not plotResidual:
            for dev_idx, d in enumerate(self.active_devs):
                if len(refTime) > 0 and len(refTime[d]) > 0: # and dev_idx == 0:    # Only plot reference IMU for first device
                    for i in range(3):
                        if dev_idx == 0:
                            plabel = 'reference'
                        else:
                            plabel = ''
                        ax[i, 0].plot(refTime[d], refSnr[d][:, i], color='black', linestyle = 'dashed', label = plabel)

        if not 'ax' in locals():
            return

        for i in range((1 if combineImus else len(sensors))):
            self.legends_add(ax[0][i].legend(ncol=2))
            if plotResidual:
                self.legends_add(ax[0,1].legend(ncol=2))
                for i in range(3):
                    self.setPlotYSpanMin(ax[i,1], 1.0)

        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'accIMU')

    def allanDeviationImusPqr(self, fig=None, axs=None):
        self.allanDeviationPqr(did=DID_IMUS, fig=fig, axs=axs)
    def allanDeviationImusAcc(self, fig=None, axs=None):
        self.allanDeviationAcc(did=DID_IMUS, fig=fig, axs=axs)

    def allanDeviationPqr(self, did=DID_IMU, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        (name, time, dt, sensors) = self.loadGyros(0, did=did)
        if not len(sensors):
            return
        ax = fig.subplots(3, len(sensors), sharex=True, sharey='row', squeeze=False)

        # Preserve the initial sensors list for later use in subplot configuration. (This used to
        # also feed a per-log CSV export; that was replaced by the richer, cross-device
        # allan_deviation.yaml written by saveAllanDeviationYaml() below -- see its docstring.)
        initial_sensors = sensors

        sumARW = []
        sumBI = []

        # Set up the statistics lists
        for i in range(3):
            sumARW.append([])
            sumBI.append([])
            for n, pqr in enumerate(initial_sensors):
                sumARW[i].append([])
                sumBI[i].append([])

        # Each device's load-and-compute is independent of every other device's -- run them in
        # parallel, one device per forked worker process.
        included_devs_pqr = []
        for d, included, curves in _computeAllanDeviationParallel(self, self.active_devs, did, 'gyro', 1.0):
            if included:
                included_devs_pqr.append(d)
            for i, n, t2, ad, bi, rw in curves:
                ax[i, n].loglog(t2, ad * RAD2DEG * 3600, label='%s: %.2g, %.2g' % (self.log.serials[d], bi * RAD2DEG * 3600, rw * RAD2DEG * 3600/RTHR2RTS))

                sumARW[i][n].append(rw * RAD2DEG * 3600/RTHR2RTS)
                sumBI[i][n].append(bi * RAD2DEG * 3600)

        totalARW = []
        totalBI = []

        # Calculate the stats for ARW and bias instability over all units
        for i in range(3):
            axislable = 'P' if (i == 0) else 'Q' if (i==1) else 'R'
            for n, pqr in enumerate(initial_sensors):
                if np.all(pqr) != None and n<len(initial_sensors):
                    alable = 'Gyro'
                    if len(initial_sensors) > 1:
                        alable += '%d ' % n
                    else:
                        alable += ' '
                    self.configureSubplot(ax[i, n], alable + axislable + r', BI: %.3g $\degree/hr$, ARW: %.3g $\degree/\sqrt{hr}$' % (np.mean(sumBI[i][n]), np.mean(sumARW[i][n])), 'Allan Deviation (°/hr)')
                    totalARW.append(sumARW[i][n])
                    totalBI.append(sumBI[i][n])

        arw = self._aggregate_allan_metric(totalARW)
        bi = self._aggregate_allan_metric(totalBI)
        fig.suptitle(r'$\bf{PQR\ Allan\ Dev.:}$ ' + os.path.basename(os.path.normpath(self.log.directory)) + r', $\bf{BI:}$ %.3g $\degree/hr$, $\bf{ARW:}$ %.3g $\degree/\sqrt{hr}$' % (bi, arw))

        for i in range(len(initial_sensors)):
            for d in range(3):
                ax[d][i].grid(True, which='both')
                self.legends_add(ax[d][i].legend(ncol=2))

        self.setup_and_wire_legend()

        self.saveAllanDeviationYaml('gyroscope', 'individual' if did == DID_IMUS else 'combined', included_devs_pqr, len(initial_sensors), ['P', 'Q', 'R'], sumBI, 'deg/hr', sumARW, 'arw', 'deg/sqrt(hr)')

        return self.saveFigJoinAxes(ax, axs, fig, 'pqrIMU')
    
    def allanDeviationAcc(self, did=DID_IMU, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        (name, time, dt, sensors) = self.loadAccels(0, did=did)
        if not len(sensors):
            return
        ax = fig.subplots(3, len(sensors), sharex=True, sharey='row', squeeze=False)

        # Preserve initial sensors for subplot configuration. (This used to also feed a per-log
        # allan_deviation_acc.csv export; that was replaced by the richer, cross-device
        # allan_deviation.yaml written by saveAllanDeviationYaml() below -- see its docstring.)
        initial_sensors = sensors

        sumRW = []
        sumBI = []

        # Set up the statistics lists
        for i in range(3):
            sumRW.append([])
            sumBI.append([])
            for n, pqr in enumerate(initial_sensors):
                sumRW[i].append([])
                sumBI[i].append([])


        # Each device's load-and-compute is independent of every other device's -- run them in
        # parallel, one device per forked worker process.
        included_devs_acc = []
        for d, included, curves in _computeAllanDeviationParallel(self, self.active_devs, did, 'accel', 0.1):
            if included:
                included_devs_acc.append(d)
            for i, n, t2, ad, bi, rw in curves:
                ax[i, n].loglog(t2, ad * MPS2UG, label='%s: %.2g, %.2g' % (self.log.serials[d], bi * MPS2UG, rw * RTHR2RTS))

                sumRW[i][n].append(rw * RTHR2RTS)
                sumBI[i][n].append(bi * MPS2UG)

        totalVRW = []
        totalBI = []

        # Calculate the stats for VRW and bias instability over all units
        for i in range(3):
            axislable = 'X' if (i == 0) else 'Y' if (i==1) else 'Z'
            for n, pqr in enumerate(initial_sensors):
                if np.all(pqr) != None and n<len(initial_sensors):
                    alable = 'Acc'
                    if len(initial_sensors) > 1:
                        alable += '%d ' % n
                    else:
                        alable += ' '
                    self.configureSubplot(ax[i, n], alable + axislable + r', BI: %.3g $µg$, VRW: %.3g $m/s/\sqrt{hr}$' % (np.mean(sumBI[i][n]), np.mean(sumRW[i][n]) + np.std(sumRW[i][n])), 'µG')
                    totalVRW.append(sumRW[i][n])
                    totalBI.append(sumBI[i][n])

        vrw = self._aggregate_allan_metric(totalVRW, include_std=True)
        bi = self._aggregate_allan_metric(totalBI)
        fig.suptitle(r'$\bf{Accel\ Allan\ Dev.:}$ ' + os.path.basename(os.path.normpath(self.log.directory)) + r', $\bf{BI:}$ %.3g $µg$, $\bf{VRW:}$ %.3g $m/s/\sqrt{hr}$' % (bi, vrw))

        for i in range(len(initial_sensors)):
            for d in range(3):
                ax[d][i].grid(True, which='both')
                self.legends_add(ax[d][i].legend(ncol=2))

        self.setup_and_wire_legend()

        self.saveAllanDeviationYaml('accelerometer', 'individual' if did == DID_IMUS else 'combined', included_devs_acc, len(initial_sensors), ['X', 'Y', 'Z'], sumBI, 'ug', sumRW, 'vrw', 'm/s/sqrt(hr)')

        return self.saveFigJoinAxes(ax, axs, fig, 'accIMU')

    def accelPSD(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        if len(self.active_devs) == 0:
            return
        d = self.active_devs[0]
        did = DID_IMU
        (name, time, dt, sensors) = self.loadAccels(d, did=did)
        if len(time) == 0:  # No DID_IMU data, try loading from DID_PIMU
            did = DID_PIMU
            (name, time, dt, sensors) = self.loadAccels(d, did=did)
        if len(time) == 0:
            return
        ax = fig.subplots(3, len(sensors), sharex=True, sharey='row', squeeze=False)
        fig.suptitle(name + ' PSD - ' + os.path.basename(os.path.normpath(self.log.directory)))
        
        for d in self.active_devs:
            (name, time, dt, sensors) = self.loadAccels(d, did=did)
            refTime = self.getData(d, DID_REFERENCE_PIMU, 'time')
            if refTime.size > 5:
                refVel = self.getData(d, DID_REFERENCE_PIMU, 'vel')
                refDt = self.getData(d, DID_REFERENCE_PIMU, 'dt')
                refAcc = refVel / refDt[:,None]

            Fs = 1 / np.mean(dt)

            for n, acc in enumerate(sensors):
                if np.all(acc) != None and n<len(sensors):
                    for i in range(3):
                        axislable = 'X' if (i == 0) else 'Y' if (i==1) else 'Z'
                        alable = 'Acc'
                        if len(sensors) > 1:
                            alable += '%d ' % n
                        else:
                            alable += ' '
                        f, psd = welch(acc[:, i], fs=Fs)
                        self.configureSubplot(ax[i, n], alable + axislable + ' PSD', 'dB (m/s^2)^2/Hz', 'Hz')
                        ax[i][n].plot(f[1:], 10*np.log10(np.maximum(psd[1:], 1e-24)), label=self.log.serials[d])

        for i in range(len(sensors)):
            self.legends_add(ax[0][i].legend(ncol=2))
            for d in range(3):
                ax[d][i].set_xscale('log')
                ax[d][i].grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'accelPSD')

    def gyroPSD(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        if len(self.active_devs) == 0:
            return
        d = self.active_devs[0]
        did = DID_IMU
        (name, time, dt, sensors) = self.loadGyros(d, did=did)
        if len(time) == 0:  # No DID_IMU data, try loading from DID_PIMU
            did = DID_PIMU
            (name, time, dt, sensors) = self.loadGyros(d, did=did)
        if len(time) == 0:
            return
        ax = fig.subplots(3, len(sensors), sharex=True, sharey='row', squeeze=False)
        fig.suptitle(name + ' PSD - ' + os.path.basename(os.path.normpath(self.log.directory)))
        
        for d in self.active_devs:
            (name, time, dt, sensors) = self.loadGyros(d, did=did)
            refTime = self.getData(d, DID_REFERENCE_PIMU, 'time')
            if refTime.size > 5:
                refTheta = self.getData(d, DID_REFERENCE_PIMU, 'theta')
                refDt = self.getData(d, DID_REFERENCE_PIMU, 'dt')
                refGyr = refTheta / refDt[:,None]

            Fs = 1 / np.mean(dt)

            for n, pqr in enumerate(sensors):
                if np.all(pqr) != None and n<len(sensors):
                    for i in range(3):
                        axislable = 'P' if (i == 0) else 'Q' if (i==1) else 'R'
                        alable = 'Gyro'
                        if len(sensors) > 1:
                            alable += '%d ' % n
                        else:
                            alable += ' '
                        f, psd = welch(pqr[:, i] * 180.0 / np.pi, fs=Fs)
                        self.configureSubplot(ax[i, n], alable + axislable + ' PSD', 'dB dps^2/Hz', 'Hz')
                        ax[i][n].plot(f[1:], 10*np.log10(np.maximum(psd[1:], 1e-24)), label=self.log.serials[d])

        for i in range(len(sensors)):
            self.legends_add(ax[0][i].legend(ncol=2))
            for d in range(3):
                ax[d][i].set_xscale('log')
                ax[d][i].grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, None, fig, 'gyroPSD')

    def gyroFFT(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        if len(self.active_devs) == 0:
            return
        d = self.active_devs[0]
        did = DID_IMUS_RAW
        (name, time, dt, sensors) = self.loadGyros(d, did=did)
        if len(time) == 0 or len(sensors) == 0:
            return
        num_sensors = len(sensors)
        ax = fig.subplots(3, num_sensors, sharex=True, sharey='row', squeeze=False)
        fig.suptitle(name + ' Gyro FFT - ' + os.path.basename(os.path.normpath(self.log.directory)))

        for d in self.active_devs:
            (name, time, dt, sensors) = self.loadGyros(d, did=did)
            if len(time) == 0 or len(sensors) == 0:
                continue

            N = time.size
            Fs = 1.0 / np.mean(dt)
            f = np.fft.rfftfreq(N, d=1.0 / Fs)

            for n, pqr in enumerate(sensors):
                if pqr is None or np.all(pqr == None):
                    continue
                if n >= num_sensors:
                    continue
                for i in range(3):
                    axislable = 'P' if (i == 0) else 'Q' if (i == 1) else 'R'
                    alable = 'Gyro%d ' % n if num_sensors > 1 else 'Gyro '
                    sp = np.fft.rfft(pqr[:, i] * 180.0 / np.pi)
                    fft_mag = (2.0 / N) * np.abs(sp)
                    fft_mag[0] /= 2.0  # DC bin: (2.0/N) factor above is for interior bins only; halve to correct
                    if N % 2 == 0:
                        fft_mag[-1] /= 2.0  # Nyquist bin: same correction as DC
                    fft_mag_db = 20.0 * np.log10(np.maximum(fft_mag, 1e-12))
                    self.configureSubplot(ax[i, n], alable + axislable + ' FFT', 'dB dps', 'Hz')
                    ax[i][n].plot(f[1:], fft_mag_db[1:], label=self.log.serials[d])  # skip DC (0 Hz) for log scale

        for i in range(num_sensors):
            self.legends_add(ax[0][i].legend(ncol=2))
            for d in range(3):
                ax[d][i].set_xscale('log')
                ax[d][i].grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, None, fig, 'gyroFFT')

    def gyroRawPSD(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        if len(self.active_devs) == 0:
            return
        d = self.active_devs[0]
        did = DID_IMUS_RAW
        (name, time, dt, sensors) = self.loadGyros(d, did=did)
        if len(time) == 0 or len(sensors) == 0:
            return
        num_sensors = len(sensors)
        ax = fig.subplots(3, num_sensors, sharex=True, sharey='row', squeeze=False)
        fig.suptitle(name + ' Gyro PSD - ' + os.path.basename(os.path.normpath(self.log.directory)))

        for d in self.active_devs:
            (name, time, dt, sensors) = self.loadGyros(d, did=did)
            if len(time) == 0 or len(sensors) == 0:
                continue

            Fs = 1.0 / np.mean(dt)

            for n, pqr in enumerate(sensors):
                if pqr is None or np.all(pqr == None):
                    continue
                if n >= num_sensors:
                    continue
                for i in range(3):
                    axislable = 'P' if (i == 0) else 'Q' if (i == 1) else 'R'
                    alable = 'Gyro%d ' % n if num_sensors > 1 else 'Gyro '
                    f, psd = welch(pqr[:, i] * 180.0 / np.pi, fs=Fs)
                    self.configureSubplot(ax[i, n], alable + axislable + ' PSD', 'dB dps^2/Hz', 'Hz')
                    ax[i][n].plot(f[1:], 10.0 * np.log10(np.maximum(psd[1:], 1e-24)), label=self.log.serials[d])

        for i in range(num_sensors):
            self.legends_add(ax[0][i].legend(ncol=2))
            for d in range(3):
                ax[d][i].set_xscale('log')
                ax[d][i].grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, None, fig, 'gyroRawPSD')

    def accelFFT(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        if len(self.active_devs) == 0:
            return
        d = self.active_devs[0]
        did = DID_IMUS_RAW
        (name, time, dt, sensors) = self.loadAccels(d, did=did)
        if len(time) == 0 or len(sensors) == 0:
            return
        num_sensors = len(sensors)
        ax = fig.subplots(3, num_sensors, sharex=True, sharey='row', squeeze=False)
        fig.suptitle(name + ' Accel FFT - ' + os.path.basename(os.path.normpath(self.log.directory)))

        for d in self.active_devs:
            (name, time, dt, sensors) = self.loadAccels(d, did=did)
            if len(time) == 0 or len(sensors) == 0:
                continue

            N = time.size
            Fs = 1.0 / np.mean(dt)
            f = np.fft.rfftfreq(N, d=1.0 / Fs)

            for n, acc in enumerate(sensors):
                if acc is None or np.all(acc == None):
                    continue
                if n >= num_sensors:
                    continue
                for i in range(3):
                    axislable = 'X' if (i == 0) else 'Y' if (i == 1) else 'Z'
                    alable = 'Accel%d ' % n if num_sensors > 1 else 'Accel '
                    sp = np.fft.rfft(acc[:, i])
                    fft_mag = (2.0 / N) * np.abs(sp)
                    fft_mag[0] /= 2.0  # DC bin: (2.0/N) factor above is for interior bins only; halve to correct
                    if N % 2 == 0:
                        fft_mag[-1] /= 2.0  # Nyquist bin: same correction as DC
                    fft_mag_db = 20.0 * np.log10(np.maximum(fft_mag, 1e-12))
                    self.configureSubplot(ax[i, n], alable + axislable + ' FFT', 'dB m/s^2', 'Hz')
                    ax[i][n].plot(f[1:], fft_mag_db[1:], label=self.log.serials[d])  # skip DC (0 Hz) for log scale

        for i in range(num_sensors):
            self.legends_add(ax[0][i].legend(ncol=2))
            for d in range(3):
                ax[d][i].set_xscale('log')
                ax[d][i].grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, None, fig, 'accelFFT')

    def accelRawPSD(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        if len(self.active_devs) == 0:
            return
        d = self.active_devs[0]
        did = DID_IMUS_RAW
        (name, time, dt, sensors) = self.loadAccels(d, did=did)
        if len(time) == 0 or len(sensors) == 0:
            return
        num_sensors = len(sensors)
        ax = fig.subplots(3, num_sensors, sharex=True, sharey='row', squeeze=False)
        fig.suptitle(name + ' Accel PSD - ' + os.path.basename(os.path.normpath(self.log.directory)))

        for d in self.active_devs:
            (name, time, dt, sensors) = self.loadAccels(d, did=did)
            if len(time) == 0 or len(sensors) == 0:
                continue

            Fs = 1.0 / np.mean(dt)

            for n, acc in enumerate(sensors):
                if acc is None or np.all(acc == None):
                    continue
                if n >= num_sensors:
                    continue
                for i in range(3):
                    axislable = 'X' if (i == 0) else 'Y' if (i == 1) else 'Z'
                    alable = 'Accel%d ' % n if num_sensors > 1 else 'Accel '
                    f, psd = welch(acc[:, i], fs=Fs)
                    self.configureSubplot(ax[i, n], alable + axislable + ' PSD', 'dB (m/s^2)^2/Hz', 'Hz')
                    ax[i][n].plot(f[1:], 10.0 * np.log10(np.maximum(psd[1:], 1e-24)), label=self.log.serials[d])

        for i in range(num_sensors):
            self.legends_add(ax[0][i].legend(ncol=2))
            for d in range(3):
                ax[d][i].set_xscale('log')
                ax[d][i].grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, None, fig, 'accelRawPSD')

    def altitude(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(4, 1, sharex=True)

        self.configureSubplot(ax[0], 'Altitude: Barometer', 'm')
        self.configureSubplot(ax[1], 'Altitude: GNSS', 'm')
        self.configureSubplot(ax[2], 'Altitude: INS', 'm')
        self.configureSubplot(ax[3], 'Altitude: Combined', 'm')
        fig.suptitle('Altitude - ' + os.path.basename(os.path.normpath(self.log.directory)))
        
        for d in self.active_devs:
            timeBar = self.getSensorTime(d, DID_BAROMETER)
            timeGnss = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs'))
            llaGnss = self.getData(d, DID_GNSS1_POS, 'lla')
            if len(llaGnss) > 0:
                ind = getValidTimeInd(timeGnss) & (llaGnss[:,0] != 0) & \
                      self.getGnssValidInd(d, DID_GNSS1_POS, len(llaGnss))
                timeGnss = timeGnss[ind]
                altGnss = llaGnss[ind, 2]
            else:
                altGnss = []
            timeIns = self.getInsTime(d)
            lla = self.getData(d, DID_INS_2, 'lla', True)
            if len(lla) > 0:
                altIns = lla[:, 2]
            else:
                altIns = []
            mslBar = self.getData(d, DID_BAROMETER, 'mslBar')

            ax[0].plot(timeBar, mslBar, label=self.log.serials[d])
            if len(altGnss) > 0:
                ax[1].plot(timeGnss, altGnss)
            if len(timeIns) == len(altIns) and len(altIns) > 0:
                ax[2].plot(timeIns, altIns)
            if len(mslBar) > 0:
                if len(altGnss) > 0:
                    ax[3].plot(timeBar, mslBar, label=("Bar %s" % self.log.serials[d]))
                    ax[3].plot(timeGnss, altGnss, label=("GNSS %s" % self.log.serials[d]))
                elif len(mslBar) > 0:
                    ax[3].plot(timeBar, mslBar, label=("Bar %s" % self.log.serials[d]))

        self.legends_add(ax[0].legend(ncol=2))
        self.legends_add(ax[3].legend(ncol=2))
        for a in ax:
            a.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'altitude')

    def climbRate(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(3, 1, sharex=True)

        self.configureSubplot(ax[0], 'Climb Rate: Barometer', 'm/s')
        self.configureSubplot(ax[1], 'Climb Rate: GNSS', 'm/s')
        self.configureSubplot(ax[2], 'Climb Rate: INS', 'm/s')
        fig.suptitle('Climb Rate: ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            timeBar = self.getSensorTime(d, DID_BAROMETER)
            mslBar  = self.getData(d, DID_BAROMETER, 'mslBar')
            timeGnss = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs'))
            llaGnss = self.getData(d, DID_GNSS1_POS, 'lla')
            if len(llaGnss) > 0:
                altGnss = llaGnss[:, 2]
            else:
                altGnss = []
            timeIns = self.getInsTime(d)
            llaIns = self.getData(d, DID_INS_2, 'lla', True)
            if len(llaIns) > 0:
                altIns = llaIns[:, 2]
            else:
                altIns = []
            if len(timeBar) > 2:
                climbBar = np.gradient(mslBar, timeBar)
                ax[0].plot(timeBar, climbBar, label=self.log.serials[d])
            if len(timeGnss) > 2 and len(altGnss) == len(timeGnss):
                ind = getValidTimeInd(timeGnss) & (llaGnss[:,0] != 0) & \
                      self.getGnssValidInd(d, DID_GNSS1_POS, len(llaGnss))
                if np.count_nonzero(ind) > 1:
                    climbGnss = np.gradient(altGnss[ind], timeGnss[ind])
                    ax[1].plot(timeGnss[ind], climbGnss)
            if len(timeIns) > 2 and len(altIns) == len(timeIns):
                climbIns = np.gradient(altIns, timeIns)
                ax[2].plot(timeIns, climbIns)

        ax[0].legend(ncol=2)
        for a in ax:
            a.grid(True)
        return self.saveFigJoinAxes(ax, axs, fig, 'climbrate')

    def barometer(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(3, 1, sharex=True)

        self.configureSubplot(ax[0], 'Baro MSL', 'm')
        self.configureSubplot(ax[1], 'Baro Temp', 'C')
        self.configureSubplot(ax[2], 'Baro Humidity', '%%rH')
        fig.suptitle('Barometer - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            if 1:
                time = self.getSensorTime(d, DID_BAROMETER)
                mslBar = self.getData(d, DID_BAROMETER, 'mslBar')
                barTemp = self.getData(d, DID_BAROMETER, 'barTemp')
                humidity = self.getData(d, DID_BAROMETER, 'humidity')
            ax[0].plot(time, mslBar, label=self.log.serials[d])
            ax[1].plot(time, barTemp)
            ax[2].plot(time, humidity)

        ax[0].legend(ncol=2)
        for a in ax:
            a.grid(True)
        return self.saveFigJoinAxes(ax, axs, fig, 'barometer')

    def magnetometer(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(3, 1, sharex=True)

        self.configureSubplot(ax[0], 'Mag X', 'gauss')
        self.configureSubplot(ax[1], 'Mag Y', 'gauss')
        self.configureSubplot(ax[2], 'Mag Z', 'gauss')
        fig.suptitle('Magnetometer - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            if 1:
                time = self.getSensorTime(d, DID_MAGNETOMETER)
                mag = self.getData(d, DID_MAGNETOMETER, 'mag')
                magX = mag[:,0]
                magY = mag[:,1]
                magZ = mag[:,2]
            else:
                mag = self.getData(d, DID_SENSORS_UCAL, 'mag')
                magX = mag[:,0]['xyz'][:,0]
                magY = mag[:,0]['xyz'][:,1]
                magZ = mag[:,0]['xyz'][:,2]
                time = range(np.shape(magX)[0])
            ax[0].plot(time, magX, label=self.log.serials[d])
            ax[1].plot(time, magY)
            ax[2].plot(time, magZ)

            refTime = self.getData(d, DID_REFERENCE_MAGNETOMETER, 'time')
            if len(refTime)!=0:
                refMag = self.getData(d, DID_REFERENCE_MAGNETOMETER, 'mag')
                refMag = refMag
                for i in range(3):
                    ax[2*i].plot(refTime, refMag[:, i], color='red', label="reference")

        self.legends_add(ax[0].legend(ncol=2))
        for a in ax:
            a.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'magnetometer')


    def temp(self, fig=None, axs=None):
        try:
            if fig is None:
                fig = plt.figure()
            ax = fig.subplots(3, 1, sharex=True)
            fig.suptitle('Temperature - ' + os.path.basename(os.path.normpath(self.log.directory)))

            self.configureSubplot(ax[0], 'IMU Temperature (C)')
            self.configureSubplot(ax[1], 'Barometer Temperature (C)')
            self.configureSubplot(ax[2], 'MCU Temperature (C)')

            for d in self.active_devs:
                # Like the INS time of week, this is local time until the GPS time sync is valid
                tow = np.asarray(self.getData(d, DID_SYS_PARAMS, 'timeOfWeekMs'), dtype=float) * 0.001
                time = getTimeFromGpsTow(self.alignTowToGnss(d, tow))
                tempImu = self.getData(d, DID_SYS_PARAMS, 'imuTemp')
                tempBar = self.getData(d, DID_SYS_PARAMS, 'baroTemp')
                tempMcu = self.getData(d, DID_SYS_PARAMS, 'mcuTemp')

                ax[0].plot(time, tempImu, label=self.log.serials[d])
                ax[1].plot(time, tempBar)
                ax[2].plot(time, tempMcu)
            for a in ax:
                a.grid(True)

            self.setup_and_wire_legend()
            return self.saveFigJoinAxes(ax, axs, fig, 'Temp')
        except:
            print(RED + "problem plotting temp: " + str(sys.exc_info()[1]) + RESET)

    def debugfArr(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(5,2, sharex=True)
        fig.suptitle('Debug float Array - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            debug_f = self.getData(d, DID_DEBUG_ARRAY, 'f')
            for i in range(9):
                ax[i%5, i//5].set_ylabel('f[' + str(i) +']')
                ax[i%5, i//5].plot(debug_f[:,i], label=self.log.serials[d])
        self.legends_add(ax[0,0].legend(ncol=2))
        for b in ax:
            for a in b:
                a.grid(True)

    def debugiArr(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(5,2, sharex=True)
        fig.suptitle('Debug int array - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            debug_i = self.getData(d, DID_DEBUG_ARRAY, 'i')
            for i in range(9):
                ax[i%5, i//5].set_ylabel('i[' + str(i) +']')
                ax[i%5, i//5].plot(debug_i[:,i], label=self.log.serials[d])
        self.legends_add(ax[0,0].legend(ncol=2))
        for b in ax:
            for a in b:
                a.grid(True)

    def debuglfArr(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(3,1, sharex=True)
        fig.suptitle('Debug double Array - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            debug_lf = self.getData(d, DID_DEBUG_ARRAY, 'lf')
            for i in range(3):
                ax[i].set_ylabel('lf[' + str(i) +']')
                ax[i].plot(debug_lf[:,i], label=self.log.serials[d])
        self.legends_add(ax[0].legend(ncol=2))
        for a in ax:
            a.grid(True)

    def gpxDebugfArray(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(5,2, sharex=True)
        fig.suptitle('GPX Debug float Array - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            debug_f = self.getData(d, DID_GPX_DEBUG_ARRAY, 'f')
            for i in range(9):
                ax[i%5, i//5].set_ylabel('f[' + str(i) +']')
                ax[i%5, i//5].plot(debug_f[:,i], label=self.log.serials[d])
        self.legends_add(ax[0,0].legend(ncol=2))
        for b in ax:
            for a in b:
                a.grid(True)

    def gpxDebugiArray(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(5,2, sharex=True)
        fig.suptitle('GPX Debug int array - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            debug_i = self.getData(d, DID_GPX_DEBUG_ARRAY, 'i')
            for i in range(9):
                ax[i%5, i//5].set_ylabel('i[' + str(i) +']')
                ax[i%5, i//5].plot(debug_i[:,i], label=self.log.serials[d])
        self.legends_add(ax[0,0].legend(ncol=2))
        for b in ax:
            for a in b:
                a.grid(True)

    def magDec(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(2, 1, sharex=True)
        fig.suptitle('Magnetometer Declination - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0], 'Declination', 'deg')
        self.configureSubplot(ax[1], 'Inclination', 'deg')

        for d in self.active_devs:
            time = getTimeFromGpsTow(self.getData(d, DID_INL2_STATES, 'timeOfWeek'), True)
            mag_declination = 180.0/np.pi * self.getData(d, DID_INL2_STATES, 'magDec')
            mag_inclination = 180.0/np.pi * self.getData(d, DID_INL2_STATES, 'magInc')
            ax[0].plot(time, mag_declination, label=self.log.serials[d])
            ax[1].plot(time, mag_inclination)
        self.legends_add(ax[0].legend(ncol=2))

        for a in ax:
            a.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'magDec')

    def deltatime(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        refImuPresent = False
        for d in self.active_devs:
            timeRef = self.getData(d, DID_REFERENCE_PIMU, 'time')
            if np.any(timeRef):
                refImuPresent = True

        # The raw IMU delta timestamp comes from DID_IMUS_RAW, or from DID_IMU_RAW when the log has no DID_IMUS_RAW
        imusRawPresent = any(self.getData(d, DID_IMUS_RAW, 'time').size for d in self.active_devs_no_ref)
        imuRawPresent  = any(self.getData(d, DID_IMU_RAW, 'time').size for d in self.active_devs_no_ref)
        if not imusRawPresent and imuRawPresent:
            rawImuDid, rawImuName = DID_IMU_RAW, 'IMU'
        else:
            rawImuDid, rawImuName = DID_IMUS_RAW, 'IMUS'

        N = 6
        if refImuPresent:
            N = N + 2
        ax = fig.subplots(N, 1, sharex=True)

        fig.suptitle('Timestamps - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0], 'INS dt', 's')
        self.configureSubplot(ax[1], 'GNSS1 dt', 's')
        self.configureSubplot(ax[2], 'GNSS2 dt', 's')
        self.configureSubplot(ax[3], f'{rawImuName} Delta Timestamp', 's')
        self.configureSubplot(ax[4], 'PIMU Delta Timestamp', 's')
        self.configureSubplot(ax[5], 'PIMU Integration Period', 's', xlabel = 'Message Index' if self.xAxisSample else 'Time of Week')

        for d in self.active_devs_no_ref:
            # Diff on FULL-resolution time (bypassing getData's downsample decimation) for every
            # dt/delta calculation below, then decimate the RESULTING per-sample deltas for
            # display. Diffing an already-decimated time array and dividing by self.d (the old
            # behavior) measures the gap across self.d real samples and recovers only the MEAN dt
            # -- diluting real per-sample jitter/glitches by ~1/self.d and throwing off each
            # plot's auto-scaled Y-axis whenever downsample != 1 (only correct by coincidence at
            # downsample=1).
            timeIns = getTimeFromGpsTow(self.alignTowToGnss(d, self.getData(d, DID_INS_2, 'timeOfWeek', downsample=False)))
            dtIns = np.diff(timeIns)[::self.d]
            xInsFull = timeIns[1::self.d]

            timeGnss1 = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs', downsample=False))
            ind = getValidTimeInd(timeGnss1)
            timeGnss1 = timeGnss1[ind]
            dtGnss1 = np.diff(timeGnss1)[::self.d]
            xGnss1Full = timeGnss1[1::self.d]

            timeGnss2 = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_POS, 'timeOfWeekMs', downsample=False))
            ind = getValidTimeInd(timeGnss2)
            timeGnss2 = timeGnss2[ind]
            dtGnss2 = np.diff(timeGnss2)[::self.d]
            xGnss2Full = timeGnss2[1::self.d]

            towOffset = self.getSysTimeToGpsTowOffset(d)

            # Initialized here (rather than only inside the branches below) so a device that lacks
            # PIMU/IMU or IMUS_RAW data doesn't hit an UnboundLocalError building xImus/xImu below,
            # and so dtPimu doesn't leak a stale value from a previous device in this loop that did
            # have PIMU data.
            deltaTimestamp = np.array([])
            timeImu  = np.array([])
            dtPimu = np.array([])
            deltaImusTimestamp = np.array([])
            timeImusX = np.array([])
            timePimu = self.getData(d, DID_PIMU, 'time', downsample=False)
            timeIMU  = self.getData(d, DID_IMU, 'time', downsample=False)
            timeImusFull = self.getData(d, rawImuDid, 'time', downsample=False)
            if timePimu.size:
                timeImuAll = getTimeFromGpsTow(timePimu + towOffset)
                deltaTimestamp = np.diff(timePimu)[::self.d]
                timeImu = timeImuAll[1::self.d]
                # dtPimu is a raw per-sample field (not a diff), so it's sliced with the same
                # [1::self.d] stride as timeImu/deltaTimestamp above to keep all three the exact
                # same length -- rather than getData's default decimation, which no longer matches
                # now that deltaTimestamp is computed from full-resolution data first.
                dtPimu = self.getData(d, DID_PIMU, 'dt', downsample=False)[1::self.d]
            elif timeIMU.size:
                timeImuAll = getTimeFromGpsTow(timeIMU + towOffset)
                deltaTimestamp = np.diff(timeIMU)[::self.d]
                timeImu = timeImuAll[1::self.d]
            if timeImusFull.size:
                timeImusFull = getTimeFromGpsTow(timeImusFull + towOffset)
                deltaImusTimestamp = np.diff(timeImusFull)[::self.d]
                timeImusX = timeImusFull[1::self.d]

            if self.xAxisSample:
                xIns  = np.arange(0, np.shape(dtIns)[0])
                xGnss1 = np.arange(0, np.shape(dtGnss1)[0])
                xGnss2 = np.arange(0, np.shape(dtGnss2)[0])
                xImus = np.arange(0, np.shape(deltaImusTimestamp)[0])
                xImu  = np.arange(0, np.shape(deltaTimestamp)[0])
            else:
                xIns  = xInsFull
                xGnss1 = xGnss1Full
                xGnss2 = xGnss2Full
                xImus = timeImusX
                xImu  = timeImu

            ax[0].plot(xIns, dtIns, label=self.log.serials[d])
            ax[1].plot(xGnss1, dtGnss1)
            ax[2].plot(xGnss2, dtGnss2)
            if xImus.size > 0:
                ax[3].plot(xImus, deltaImusTimestamp)
            ax[4].plot(xImu, deltaTimestamp)
            if dtPimu.size:
                ax[5].plot(xImu, dtPimu)

            self.configureSubplot(ax[0], f'INS dt:   {1000.0*np.mean(dtIns):.3f} ms', 's')
            self.configureSubplot(ax[1], f'GNSS1 dt: {1000.0*np.mean(dtGnss1):.3f} ms', 's')
            self.configureSubplot(ax[2], f'GNSS2 dt: {1000.0*np.mean(dtGnss2):.3f} ms', 's')
            if deltaImusTimestamp.size > 0:
                self.configureSubplot(ax[3], f'{rawImuName} Delta Timestamp: {1000.0*np.mean(deltaImusTimestamp):.3f} ms', 's')
            self.configureSubplot(ax[4], f'PIMU Delta Timestamp: {1000.0*np.mean(deltaTimestamp):.3f} ms', 's')
            if dtPimu.size:
                self.configureSubplot(ax[5], f'PIMU Integration Period: {1000.0*np.mean(dtPimu):.3f} ms', 's', xlabel = 'Message Index' if self.xAxisSample else 'Time of Week')

        # Don't zoom in closer than 0.005s so we can easily see that the delta time is clean
        for i in range(len(ax)):
            self.setPlotYSpanMin(ax[i], 0.005)

        if refImuPresent:
            self.configureSubplot(ax[6], 'Reference IMU Integration Period', 's')
            self.configureSubplot(ax[7], 'Reference IMU Delta Timestamp', 's')
            for d in self.active_devs:
                deltaTimestampRef = 0
                timeImuRef = 0
                # towOffset must be recomputed for this device -- the towOffset left over from the
                # earlier active_devs_no_ref loop belongs to whichever device that loop last
                # processed, not necessarily this one.
                towOffset = self.getSysTimeToGpsTowOffset(d)
                timeRef = self.getData(d, DID_REFERENCE_PIMU, 'time', downsample=False)
                if np.any(timeRef):
                    # Same fix as above: diff full-resolution time, decimate the result, and slice
                    # the raw (non-diffed) 'dt' field with the same [1::self.d] stride to keep it
                    # the same length as deltaTimestampRef.
                    integrationPeriodRef = self.getData(d, DID_REFERENCE_PIMU, 'dt', downsample=False)[1::self.d]
                    deltaTimestampRef = np.diff(timeRef)[::self.d]
                    timeImuRef = getTimeFromGpsTow(timeRef[1::self.d] + towOffset)
                    # Plot into ax[6]/ax[7] -- the subplots actually configured/titled above as
                    # 'Reference IMU Integration Period'/'Reference IMU Delta Timestamp'. The
                    # previous ax[5]/ax[6] plotted reference data into the PIMU Integration Period
                    # subplot and overwrote what should have been Reference IMU Integration Period,
                    # leaving the actual Reference IMU Delta Timestamp subplot (ax[7]) empty.
                    ax[6].plot(timeImuRef, integrationPeriodRef)
                    ax[7].plot(timeImuRef, deltaTimestampRef)

        self.legends_add(ax[0].legend(ncol=2))
        for a in ax:
            a.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'deltatime')

    def gnssTime(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        refImuPresent = False
        for d in self.active_devs:
            timeRef = self.getData(d, DID_REFERENCE_PIMU, 'time')
            if np.any(timeRef):
                refImuPresent = True

        N = 5
        ax = fig.subplots(N, 1, sharex=(self.xAxisSample==0))

        fig.suptitle('Timestamps - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0], 'GNSS1 dt', 'ms')
        self.configureSubplot(ax[1], 'GNSS2 dt', 'ms')
        self.configureSubplot(ax[2], 'RTK Compassing dt', 's')
        self.configureSubplot(ax[3], 'GNSS1 TOW Offset', 's')
        self.configureSubplot(ax[4], 'GNSS2 TOW Offset', 's')

        for d in self.active_devs_no_ref:
            timeGnss1 = getTimeFromGpsTowMs(self.getData(d, DID_GNSS1_POS, 'timeOfWeekMs'))
            timeGnss2 = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_POS, 'timeOfWeekMs'))
            timeRtk2 = getTimeFromGpsTowMs(self.getData(d, DID_GNSS2_RTK_CMP_REL, 'timeOfWeekMs'))
            towOffsetGnss1 = self.getData(d, DID_GNSS1_POS, 'towOffset')
            towOffsetGnss2 = self.getData(d, DID_GNSS2_POS, 'towOffset')
            ind1 = getValidTimeInd(timeGnss1)
            timeGnss1 = timeGnss1[ind1]
            towOffsetGnss1 = towOffsetGnss1[ind1]
            ind2 = getValidTimeInd(timeGnss2)
            timeGnss2 = timeGnss2[ind2]
            towOffsetGnss2 = towOffsetGnss2[ind2]
            indr = getValidTimeInd(timeRtk2)
            timeRtk2 = timeRtk2[indr]

            dtGnss1 = np.diff(timeGnss1) / self.d * 1000.0
            dtGnss2 = np.diff(timeGnss2) / self.d * 1000.0
            dtRtk2 = np.diff(timeRtk2) / self.d

            if self.xAxisSample:
                xGnss1 = np.arange(0, np.shape(dtGnss1)[0])
                xGnss2 = np.arange(0, np.shape(dtGnss2)[0])
                xRtk2 = np.arange(0, np.shape(dtRtk2)[0])
            else:
                xGnss1 = timeGnss1[1:]
                xGnss2 = timeGnss2[1:]
                xRtk2 = timeRtk2[1:]

            ax[0].plot(xGnss1, dtGnss1)
            ax[1].plot(xGnss2, dtGnss2)
            ax[2].plot(xRtk2, dtRtk2)
            ax[3].plot(xGnss1, towOffsetGnss1[1:])
            ax[4].plot(xGnss2, towOffsetGnss2[1:])

            if dtGnss1.size:
                self.configureSubplot(ax[0],  f'GNSS1 dt: {np.mean(dtGnss1):.0f}ms (min: {np.min(dtGnss1):.0f}ms, max: {np.max(dtGnss1):.0f}ms)', 'ms')
            if dtGnss2.size:
                self.configureSubplot(ax[1],  f'GNSS2 dt: {np.mean(dtGnss2):.0f}ms (min: {np.min(dtGnss2):.0f}ms, max: {np.max(dtGnss2):.0f}ms)', 'ms')
            self.configureSubplot(ax[2],  f'RTK Compassing dt: {np.mean(dtRtk2):.3f}s', 's')


        # Don't zoom in closer than 5ms (0.005s) so we can easily see that the delta time is clean.
        # ax[0]/ax[1] (GNSS1/GNSS2 dt) are plotted in ms, the rest in s, so the floor is scaled per axis.
        for i in range(len(ax)):
            self.setPlotYSpanMin(ax[i], 5.0 if i in (0, 1) else 0.005)

        self.legends_add(ax[0].legend(ncol=2))
        for a in ax:
            a.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'gnsstime')

    def gnssRawTime(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(6, 1, sharex=True)
        fig.suptitle('Timestamps - ' + os.path.basename(os.path.normpath(self.log.directory)))
        self.configureSubplot(ax[0], 'GNSS1 Raw dt', 's')
        self.configureSubplot(ax[1], 'GNSS2 Raw dt', 's')
        self.configureSubplot(ax[2], 'GNSS Base Raw dt', 's')
        self.configureSubplot(ax[3], 'GNSS1 Raw Number of Satellites Observed', 's')
        self.configureSubplot(ax[4], 'GNSS2 Raw Number of Satellites Observed', 's')
        self.configureSubplot(ax[5], 'GNSS Base Raw Number of Satellites Observed', 's')

        for d in self.active_devs:
            N1 = len(self.log.data[d, DID_GNSS1_RAW][0])
            N2 = len(self.log.data[d, DID_GNSS2_RAW][0])
            NB = len(self.log.data[d, DID_GNSS_BASE_RAW][0])
            tgnss1 = np.zeros(N1)
            nsat1 = np.zeros(N1)
            tgnss2 = np.zeros(N2)
            nsat2 = np.zeros(N2)
            tgnssB = np.zeros(NB)
            nsatB = np.zeros(NB)
            cnt = 0
            t0_prev = 0
            for iobs in range(N1):
                ns = round(len(self.log.data[d, DID_GNSS1_RAW][0][iobs]) * 0.5) # 0.5 because there is a bug that pads half of the data with zeros
                t0 = self.log.data[d, DID_GNSS1_RAW][0][iobs]['time']['time'][-1] + \
                     self.log.data[d, DID_GNSS1_RAW][0][iobs]['time']['sec'][-1]
                if t0 < t0_prev:
                    # bad time stamp due to receiver reset (?)
                    continue
                t0_prev = t0
                nsat1[cnt] = nsat1[cnt] + ns
                tgnss1[cnt] = t0
                if iobs < N1 - 1:
                    t1 = self.log.data[d, DID_GNSS1_RAW][0][iobs + 1]['time']['time'][-1] + \
                         self.log.data[d, DID_GNSS1_RAW][0][iobs + 1]['time']['sec'][-1]
                    if t1 > t0 + 0.01:
                        cnt = cnt + 1
            tgnss1 = tgnss1[0: cnt + 1]
            nsat1 = nsat1[0: cnt + 1]
            cnt = 0
            t0_prev = 0
            for iobs in range(N2):
                ns = round(len(self.log.data[d, DID_GNSS2_RAW][0][iobs]) * 0.5) # 0.5 because there is a bug that pads half of the data with zeros
                t0 = self.log.data[d, DID_GNSS2_RAW][0][iobs]['time']['time'][-1] + \
                     self.log.data[d, DID_GNSS2_RAW][0][iobs]['time']['sec'][-1]
                if t0 < t0_prev:
                    # bad time stamp due to receiver reset (?)
                    continue
                t0_prev = t0
                nsat2[cnt] = nsat2[cnt] + ns
                tgnss2[cnt] = t0
                if iobs < N2 - 1:
                    t1 = self.log.data[d, DID_GNSS2_RAW][0][iobs + 1]['time']['time'][-1] + \
                         self.log.data[d, DID_GNSS2_RAW][0][iobs + 1]['time']['sec'][-1]
                    if t1 > t0 + 0.01:
                        cnt = cnt + 1
            tgnss2 = tgnss2[0: cnt + 1]
            nsat2 = nsat2[0: cnt + 1]
            cnt = 0
            t0_prev = 0
            for iobs in range(NB):
                ns = round(len(self.log.data[d, DID_GNSS_BASE_RAW][0][iobs]) * 0.5) # 0.5 because there is a bug that pads half of the data with zeros
                t0 = self.log.data[d, DID_GNSS_BASE_RAW][0][iobs]['time']['time'][-1] + \
                     self.log.data[d, DID_GNSS_BASE_RAW][0][iobs]['time']['sec'][-1]
                if t0 < t0_prev:
                    # bad time stamp due to receiver reset (?)
                    continue
                t0_prev = t0
                nsatB[cnt] = nsatB[cnt] + ns
                tgnssB[cnt] = t0
                if iobs < NB - 1:
                    t1 = self.log.data[d, DID_GNSS_BASE_RAW][0][iobs + 1]['time']['time'][-1] + \
                         self.log.data[d, DID_GNSS_BASE_RAW][0][iobs + 1]['time']['sec'][-1]
                    if t1 > t0 + 0.01:
                        cnt = cnt + 1
            tgnssB = tgnssB[0: cnt + 1]
            nsatB = nsatB[0: cnt + 1]

            ind1 = getValidTimeInd(tgnss1)
            ind2 = getValidTimeInd(tgnss2)
            indB = getValidTimeInd(tgnssB)
            tgnss1 = tgnss1[ind1]
            tgnss2 = tgnss2[ind2]
            tgnssB = tgnssB[indB]

            dtGnss1 = np.diff(tgnss1)
            dtGnss2 = np.diff(tgnss2)
            dtGnssB = np.diff(tgnssB)

            ax[0].plot(tgnss1[1:], dtGnss1, label=self.log.serials[d])
            ax[1].plot(tgnss2[1:], dtGnss2)
            ax[2].plot(tgnssB[1:], dtGnssB)
            ax[3].plot(tgnss1, nsat1[ind1], label=self.log.serials[d])
            ax[4].plot(tgnss2, nsat2[ind2])
            ax[5].plot(tgnssB, nsatB[indB])

        self.setPlotYSpanMin(ax[0], 2.0)
        self.setPlotYSpanMin(ax[1], 2.0)
        self.setPlotYSpanMin(ax[2], 2.0)
        self.setPlotYSpanMin(ax[3], 25)
        self.setPlotYSpanMin(ax[4], 25)
        self.setPlotYSpanMin(ax[5], 25)

        self.legends_add(ax[0].legend(ncol=2))
        for a in ax:
            a.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'gnssRawTime')

    def ekfBiases(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(4, 2, sharex=True)
        self.configureSubplot(ax[0,0], 'bias P', 'deg/s')
        self.configureSubplot(ax[1,0], 'bias Q', 'deg/s')
        self.configureSubplot(ax[2,0], 'bias R', 'deg/s')
        self.configureSubplot(ax[3,0], 'bias Barometer', 'm')

        self.configureSubplot(ax[0,1], 'bias acc X', 'm/s^2')
        self.configureSubplot(ax[1,1], 'bias acc Y', 'm/s^2')
        self.configureSubplot(ax[2,1], 'bias acc Z', 'm/s^2')
        self.configureSubplot(ax[3,1], 'mag declination', 'deg')
        fig.suptitle('EKF Biases - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            time = getTimeFromGpsTow(self.getData(d, DID_INL2_STATES, 'timeOfWeek'), True)
            ax[0,0].plot(time, self.getData(d, DID_INL2_STATES, 'biasPqr')[:, 0]*180.0/np.pi, label=self.log.serials[d])
            ax[1,0].plot(time, self.getData(d, DID_INL2_STATES, 'biasPqr')[:, 1]*180.0/np.pi)
            ax[2,0].plot(time, self.getData(d, DID_INL2_STATES, 'biasPqr')[:, 2]*180.0/np.pi)
            ax[3,0].plot(time, self.getData(d, DID_INL2_STATES, 'biasBaro'), label=self.log.serials[d])

            ax[0,1].plot(time, self.getData(d, DID_INL2_STATES, 'biasAcc')[:, 0], label=self.log.serials[d])
            ax[1,1].plot(time, self.getData(d, DID_INL2_STATES, 'biasAcc')[:, 1])
            ax[2,1].plot(time, self.getData(d, DID_INL2_STATES, 'biasAcc')[:, 2])
            ax[3,1].plot(time, self.getData(d, DID_INL2_STATES, 'magDec')*180.0/np.pi, label=self.log.serials[d])

        self.legends_add(ax[0,0].legend(ncol=2))
        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'ekfBiases')

    def ekfSigma(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(3, 3, sharex=True)
        self.configureSubplot(ax[0,0], 'sigma att roll', 'deg')
        self.configureSubplot(ax[0,1], 'sigma att pitch', 'deg')
        self.configureSubplot(ax[0,2], 'sigma att yaw', 'deg')

        self.configureSubplot(ax[1,0], 'sigma vel N', 'm/s')
        self.configureSubplot(ax[1,1], 'sigma vel E', 'm/s')
        self.configureSubplot(ax[1,2], 'sigma vel D', 'm/s')

        self.configureSubplot(ax[2,0], 'sigma pos N', 'm')
        self.configureSubplot(ax[2,1], 'sigma pos E', 'm')
        self.configureSubplot(ax[2,2], 'sigma pos D', 'm')
        fig.suptitle('EKF Sigma - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            timeMs = self.getData(d, DID_INL2_VARIANCE, 'timeOfWeekMs')
            if len(timeMs) == 0:
                continue
            time = getTimeFromGpsTowMs(timeMs, True)
            sigmaPos = self.getData(d, DID_INL2_VARIANCE, 'StdPosNed')
            sigmaVel = self.getData(d, DID_INL2_VARIANCE, 'StdVelNed')
            sigmaAtt = self.getData(d, DID_INL2_VARIANCE, 'StdAttNed')*180.0/np.pi
            ax[0,0].plot(time, sigmaAtt[:, 0], label=self.log.serials[d])
            ax[0,1].plot(time, sigmaAtt[:, 1])
            ax[0,2].plot(time, sigmaAtt[:, 2])

            ax[1,0].plot(time, sigmaVel[:, 0])
            ax[1,1].plot(time, sigmaVel[:, 1])
            ax[1,2].plot(time, sigmaVel[:, 2])

            ax[2,0].plot(time, sigmaPos[:, 0])
            ax[2,1].plot(time, sigmaPos[:, 1])
            ax[2,2].plot(time, sigmaPos[:, 2])

        self.legends_add(ax[0,0].legend(ncol=2))
        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'ekfSigma')

    def ekfSigmaBiases(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        ax = fig.subplots(4, 2, sharex=True)
        self.configureSubplot(ax[0,0], 'sigma bias P', 'deg/s')
        self.configureSubplot(ax[1,0], 'sigma bias Q', 'deg/s')
        self.configureSubplot(ax[2,0], 'sigma bias R', 'deg/s')
        self.configureSubplot(ax[3,0], 'sigma bias Barometer', 'm')

        self.configureSubplot(ax[0,1], 'sigma bias acc X', 'm/s^2')
        self.configureSubplot(ax[1,1], 'sigma bias acc Y', 'm/s^2')
        self.configureSubplot(ax[2,1], 'sigma bias acc Z', 'm/s^2')
        self.configureSubplot(ax[3,1], 'sigma mag declination', 'deg')
        fig.suptitle('EKF Sigma Biases - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            timeMs = self.getData(d, DID_INL2_VARIANCE, 'timeOfWeekMs')
            if len(timeMs) == 0:
                continue
            time = getTimeFromGpsTowMs(timeMs, True)
            sigmaGyrBias = self.getData(d, DID_INL2_VARIANCE, 'StdGyrBias')*180.0/np.pi
            sigmaAccBias = self.getData(d, DID_INL2_VARIANCE, 'StdAccBias')
            ax[0,0].plot(time, sigmaGyrBias[:, 0], label=self.log.serials[d])
            ax[1,0].plot(time, sigmaGyrBias[:, 1])
            ax[2,0].plot(time, sigmaGyrBias[:, 2])
            ax[3,0].plot(time, self.getData(d, DID_INL2_VARIANCE, 'StdBarBias'))

            ax[0,1].plot(time, sigmaAccBias[:, 0])
            ax[1,1].plot(time, sigmaAccBias[:, 1])
            ax[2,1].plot(time, sigmaAccBias[:, 2])
            ax[3,1].plot(time, self.getData(d, DID_INL2_VARIANCE, 'StdMagDeclination')*180.0/np.pi)

        self.legends_add(ax[0,0].legend(ncol=2))
        for a in ax:
            for b in a:
                b.grid(True)

        self.setup_and_wire_legend()
        return self.saveFigJoinAxes(ax, axs, fig, 'ekfSigmaBiases')

    def rtkResiduals(self, type, page, fig=None,  axs=None):
        if fig is None:
            fig = plt.figure()

        if type == 'phase':
            did = DID_RTK_PHASE_RESIDUAL
        elif type == 'code':
            did = DID_RTK_CODE_RESIDUAL

        sat_ids = np.unique(self.log.data[0, did]['sat_id_j'])
        sat_ids = sat_ids[sat_ids != 0][page*6:(page+1)*6]

        ax = fig.subplots(6, 1, sharex=True)
        fig.suptitle(type + ' Residuals Page ' + str(page+1) + ' - ' + os.path.basename(os.path.normpath(self.log.directory)))

        for i, id in enumerate(sat_ids):
            if id == 0: continue
            ax[i].set_ylabel(str(id))
            for d in self.active_devs:
                idx = np.where(self.getData(d, did, 'sat_id_j') == id)
                time_idx = idx[0]
                sat_state_idx = idx[1]
                time = np.array(getTimeFromGTime(self.getData(d, did, 'time')))[time_idx]
                residuals = self.getData(d, did, 'v')[time_idx, sat_state_idx]
                residuals[np.abs(residuals) > 1e6] = np.nan
                ax[i].plot(time, residuals, label=self.log.serials[d])
        self.legends_add(ax[0].legend(ncol=2))
        return self.saveFigJoinAxes(ax, axs, fig, 'rtkResiduals')

    def rtkDebugP1(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        rtkData = self.log.data[0, DID_RTK_DEBUG]
        if rtkData.size == 0:
            return 
        fields = list(rtkData.dtype.names)
        fields.remove('time')
        num_plots = 0
        for f in range(0, math.ceil(len(fields)/2)):
            field = fields[f]
            dat = rtkData[field][0]
            if isinstance(dat, np.ndarray):
                num_plots += len(dat)
            else:
                num_plots += 1

        cols = 4
        rows = math.ceil(num_plots/float(cols))
        ax = fig.subplots(rows, cols, sharex=True)
        fig.suptitle('RTK Debug Counters - ' + os.path.basename(os.path.normpath(self.log.directory)))

        for d in self.active_devs:
            time = np.array(getTimeFromGTime(self.getData(d, DID_RTK_DEBUG, 'time')))
            valid = time > datetime.datetime.strptime('2017', "%Y")

            # Use index rather than time
            if 0:
                time = np.arange(0, len(time))

            i = 0
            for f in range(0, math.ceil(len(fields)/2)):
                field = fields[f]
                data = self.getData(d, DID_RTK_DEBUG, field)[valid]
                if (len(data) == 0):
                    continue
                if isinstance(data[0], np.ndarray):
                    for j in range(len(data[0])):
                        ax[ i%rows, i//rows].set_title(field + "_" + str(j))
                        ax[ i % rows, i // rows ].plot(time[valid], data[:,j], label=self.log.serials[d])
                        i += 1
                else:
                    ax[i % rows, i // rows].set_title(field)
                    ax[i % rows, i // rows].title.set_fontsize(8)
                    # for item in ax[i % rows, i // rows].get_yticklabels():
                        # item.set_fontsize(8)
                    ax[i % rows, i // rows].plot(time[valid], data, label=self.log.serials[d])
                    i += 1
        self.legends_add(ax[0,0].legend(ncol=2))
        for a in ax:
            for b in a:
                b.grid(True)

    def rtkDebugP2(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        rtkData = self.log.data[0, DID_RTK_DEBUG]
        if rtkData.size == 0:
            return 
        fields = list(rtkData.dtype.names)
        fields.remove('time')
        num_plots = 0
        for f in range(math.ceil(len(fields)/2), len(fields)):
            field = fields[f]
            dat = rtkData[field][0]
            if isinstance(dat, np.ndarray):
                num_plots += len(dat)
            else:
                num_plots += 1

        cols = 4
        rows = math.ceil(num_plots/float(cols))
        ax = fig.subplots(rows, cols, sharex=True)
        fig.suptitle('RTK Debug Counters - ' + os.path.basename(os.path.normpath(self.log.directory)))

        for d in self.active_devs:
            time = np.array(getTimeFromGTime(self.getData(d, DID_RTK_DEBUG, 'time')))
            valid = time > datetime.datetime.strptime('2017', "%Y")

            # Use index rather than time
            if 0:
                time = np.arange(0, len(time))

            i = 0
            for f in range(math.ceil(len(fields)/2), len(fields)):
                field = fields[f]
                data = self.getData(d, DID_RTK_DEBUG, field)[valid]
                if (len(data) == 0):
                    continue
                if isinstance(data[0], np.ndarray):
                    for j in range(len(data[0])):
                        ax[ i%rows, i//rows].set_title(field + "_" + str(j))
                        ax[ i % rows, i // rows ].plot(time[valid], data[:,j], label=self.log.serials[d])
                        i += 1
                else:
                    ax[i % rows, i // rows].set_title(field)
                    ax[i % rows, i // rows].title.set_fontsize(8)
                    # for item in ax[i % rows, i // rows].get_yticklabels():
                        # item.set_fontsize(8)
                    ax[i % rows, i // rows].plot(time[valid], data, label=self.log.serials[d])
                    i += 1
        self.legends_add(ax[0,0].legend(ncol=2))
        for a in ax:
            for b in a:
                b.grid(True)

    def rtkDebug2(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(6, 4, sharex=True)

        rtkDebug2 = self.getData(0, DID_RTK_DEBUG_2, 'num_biases')
        if not np.any(rtkDebug2):
            return
        max_num_biases = rtkDebug2[-1]
        for r in range(0,6):
            for c in range(0,4):
                self.configureSubplot(ax[r,c])

        fig.suptitle('RTK Debug2 - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            time = np.array(getTimeFromGTime(self.getData(d, DID_RTK_DEBUG_2, 'time')))
            ib = 0
            for r in range(0, 6):
                for c in range(0, 4):
                    if ib < max_num_biases:
                        ax[r,c].plot(time, self.getData(d, DID_RTK_DEBUG_2, 'satBiasFloat')[:, c + r * 4], label=self.log.serials[d])
                        r1 = r
                        c1 = c
                    ib = ib + 1

        # Show serial numbers
        self.legends_add(ax[r1,c1].legend(ncol=2))

        for a in ax:
            for b in a:
                b.grid(True)

    def rtkDebug2Sat(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(6, 4, sharex=True)

        rtkDebug2 = self.getData(0, DID_RTK_DEBUG_2, 'num_biases')
        if not np.any(rtkDebug2):
            return
        max_num_biases = rtkDebug2[-1]
        for r in range(0,6):
            for c in range(0,4):
                self.configureSubplot(ax[r,c])

        fig.suptitle('RTK Debug2 - Sat# - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            time = np.array(getTimeFromGTime(self.getData(d, DID_RTK_DEBUG_2, 'time')))
            ib = 0
            for r in range(0, 6):
                for c in range(0, 4):
                    if ib < max_num_biases:
                        ax[r,c].plot(time, self.getData(d, DID_RTK_DEBUG_2, 'sat')[:, c + r * 4], label=self.log.serials[d])
                        r1 = r
                        c1 = c
                    ib = ib + 1

        # Show serial numbers
        self.legends_add(ax[r1,c1].legend(ncol=2))

        for a in ax:
            for b in a:
                b.grid(True)

    def rtkDebug2Std(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(6, 4, sharex=True)

        rtkDebug2 = self.getData(0, DID_RTK_DEBUG_2, 'num_biases')
        if not np.any(rtkDebug2):
            return
        max_num_biases = rtkDebug2[-1]
        for r in range(0,6):
            for c in range(0,4):
                self.configureSubplot(ax[r,c])

        fig.suptitle('RTK Debug 2 - Sat Bias Std - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            time = np.array(getTimeFromGTime(self.getData(d, DID_RTK_DEBUG_2, 'time')))
            ib = 0
            for r in range(0, 6):
                for c in range(0, 4):
                    if ib < max_num_biases:
                        ax[r,c].plot(time, self.getData(d, DID_RTK_DEBUG_2, 'satBiasStd')[:, c + r * 4], label=self.log.serials[d])
                        r1 = r
                        c1 = c
                    ib = ib + 1

        # Show serial numbers
        self.legends_add(ax[r1,c1].legend(ncol=2))

        for a in ax:
            for b in a:
                b.grid(True)

    def rtkDebug2Lock(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        ax = fig.subplots(6, 4, sharex=True)

        rtkDebug2 = self.getData(0, DID_RTK_DEBUG_2, 'num_biases')
        if not np.any(rtkDebug2):
            return
        max_num_biases = rtkDebug2[-1]
        for r in range(0,6):
            for c in range(0,4):
                self.configureSubplot(ax[r,c])

        fig.suptitle('RTK Debug 2 - Lock Count - ' + os.path.basename(os.path.normpath(self.log.directory)))
        for d in self.active_devs:
            time = np.array(getTimeFromGTime(self.getData(d, DID_RTK_DEBUG_2, 'time')))
            ib = 0
            for r in range(0, 6):
                for c in range(0, 4):
                    if ib < max_num_biases:
                        ax[r,c].plot(time, self.getData(d, DID_RTK_DEBUG_2, 'satLockCnt')[:, c + r * 4], label=self.log.serials[d])
                        r1 = r
                        c1 = c
                    ib = ib + 1

        # Show serial numbers
        self.legends_add(ax[r1,c1].legend(ncol=2))

        for a in ax:
            for b in a:
                b.grid(True)

    def wheelEncoder(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        fig.suptitle('Wheel Encoder - ' + os.path.basename(os.path.normpath(self.log.directory)))
        ax = fig.subplots(4, 1, sharex=True)
        titles = ['Left Wheel Angle', 'Right Wheel Angle', 'Left Wheel Velocity', 'Right Wheel Velocity']
        fields = ['theta_l', 'theta_r', 'omega_l', 'omega_r']

        for d in self.active_devs:
            time = getTimeFromGpsTow(self.getData(d, DID_WHEEL_ENCODER, 'timeOfWeek'), True)
            if len(time) == 0:
                # No sensor data in the log
                continue
            for i, a in enumerate(ax):
                a.plot(time, self.getData(d, DID_WHEEL_ENCODER, fields[i]), label=self.log.serials[d])
                if i == 0:
                    self.legends_add(a.legend(ncol=2))

        for i, a in enumerate(ax):
            a.set_ylabel(fields[i])
            a.set_title(titles[i])
            a.grid(True)

    def groundVehicleStatus(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        fig.suptitle('Ground Vehicle - ' + os.path.basename(os.path.normpath(self.log.directory)))
        ax = fig.subplots(3, 2, sharex=True)

        ax[0,0].set_title('Learning Enabled')
        ax[0,1].set_title('Dead Reckoning')
        ax[1,0].set_title('Kinematic Calibration Good')
        ax[1,1].set_title('Learning Converged')
        ax[2,0].set_title('Learning Needed')
        ax[2,1].set_title('Mode')

        for d in self.active_devs:
            time = getTimeFromGpsTowMs(self.getData(d, DID_GROUND_VEHICLE, 'timeOfWeekMs'), True)
            if len(time) == 0:
                # No sensor data in the log
                continue
            ind = getValidTimeInd(time)
            wheelConfig = self.getData(d, DID_GROUND_VEHICLE, 'wheelConfig')
            iStatus = self.getData(d, DID_GROUND_VEHICLE, 'status')
            ax[0,0].plot(time[ind], (iStatus[ind] & 0x00000001) != 0) # Kinematic learing is solving for the translation from IMU to wheel (wheel_config)
            ax[0,1].plot(time[ind], (iStatus[ind] & 0x01000000) != 0) # Navigation is running without GNSS input
            ax[1,0].plot(time[ind], (iStatus[ind] & 0x02000000) != 0) # Vehicle kinematic parameters agree with GNSS
            ax[1,1].plot(time[ind], (iStatus[ind] & 0x04000000) != 0) # Vehicle kinematic learning has converged and is complete
            ax[2,0].plot(time[ind], (iStatus[ind] & 0x08000000) != 0) # Vehicle kinematic learning data (wheel_config_t) is missing
            ax[2,1].plot(time[ind], self.getData(d, DID_GROUND_VEHICLE, 'mode')[ind])

        # Show serial numbers
        ax[0,0].legend(ncol=2)

        for a in ax:
            for b in a:
                b.grid(True)

    def groundVehicle(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        fig.suptitle('Ground Vehicle - ' + os.path.basename(os.path.normpath(self.log.directory)))
        ax = fig.subplots(7, 2, sharex=True)

        ax[0,0].set_title('e_b2w')
        ax[0,1].set_title('e_b2w_sigma')
        ax[3,0].set_title('t_b2w')
        ax[3,1].set_title('t_b2w_sigma')
        ax[6,0].set_title('Radius')
        ax[6,1].set_title('Track Width')

        for d in self.active_devs:
            time = getTimeFromGpsTowMs(self.getData(d, DID_GROUND_VEHICLE, 'timeOfWeekMs'), True)
            if len(time) == 0:
                # No sensor data in the log
                continue
            wheelConfig = self.getData(d, DID_GROUND_VEHICLE, 'wheelConfig')
            ax[0,0].plot(time, wheelConfig['transform']['e_b2w'][:, 0], label=self.log.serials[d])
            ax[1,0].plot(time, wheelConfig['transform']['e_b2w'][:, 1])
            ax[2,0].plot(time, wheelConfig['transform']['e_b2w'][:, 2])
            ax[0,1].plot(time, wheelConfig['transform']['e_b2w_sigma'][:, 0], label=self.log.serials[d])
            ax[1,1].plot(time, wheelConfig['transform']['e_b2w_sigma'][:, 1])
            ax[2,1].plot(time, wheelConfig['transform']['e_b2w_sigma'][:, 2])

            ax[3,0].plot(time, wheelConfig['transform']['t_b2w'][:, 0], label=self.log.serials[d])
            ax[4,0].plot(time, wheelConfig['transform']['t_b2w'][:, 1])
            ax[5,0].plot(time, wheelConfig['transform']['t_b2w'][:, 2])
            ax[3,1].plot(time, wheelConfig['transform']['t_b2w_sigma'][:, 0], label=self.log.serials[d])
            ax[4,1].plot(time, wheelConfig['transform']['t_b2w_sigma'][:, 1])
            ax[5,1].plot(time, wheelConfig['transform']['t_b2w_sigma'][:, 2])

            ax[6,0].plot(time, wheelConfig['radius'])
            ax[6,1].plot(time, wheelConfig['track_width'])

        # Show serial numbers
        self.legends_add(ax[0,0].legend(ncol=2))

        for a in ax:
            for b in a:
                b.grid(True)

    def wheelControllerTime(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        fig.suptitle('Wheel Controller Time - ' + os.path.basename(os.path.normpath(self.log.directory)))
        ax = fig.subplots(4, 1, sharex=True)

        ax[0].set_title('effOut - Left')
        ax[1].set_title('Wheel Velocity - Left')
        ax[2].set_title('effOut - Right')
        ax[3].set_title('Wheel Velocity - Right')

        for d in self.active_devs:
            time = self.getData(d, DID_EVB_LUNA_VELOCITY_CONTROL, 'timeMs') * 0.001
            if len(time) == 0:
                # No data
                continue
            effAct_l = self.getData(d, DID_EVB_LUNA_VELOCITY_CONTROL, 'effDuty_l')
            effAct_r = self.getData(d, DID_EVB_LUNA_VELOCITY_CONTROL, 'effDuty_r')
            vel_l = self.getData(d, DID_EVB_LUNA_VELOCITY_CONTROL, 'vel_l')
            vel_r = self.getData(d, DID_EVB_LUNA_VELOCITY_CONTROL, 'vel_r')

            ax[0].plot(time, effAct_l)
            ax[1].plot(time, vel_l)
            ax[2].plot(time, effAct_r)
            ax[3].plot(time, vel_r)

        for a in ax:
            a.grid(True)

    def wheelControllerVel(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()

        fig.suptitle('Wheel Controller Velocity - ' + os.path.basename(os.path.normpath(self.log.directory)))
        ax = fig.subplots(2, 1, sharex=True)

        ax[0].set_title('Velocity vs effOut - Left')
        ax[1].set_title('Velocity vs effOut - Right')

        for a in ax:
            a.set_xlabel('Velocity (rad/s)')
            a.set_ylabel('effOut')

        for d in self.active_devs:
            time = self.getData(d, DID_EVB_LUNA_VELOCITY_CONTROL, 'timeMs') * 0.001
            if len(time) == 0:
                # No data
                continue
            eff_l = self.getData(d, DID_EVB_LUNA_VELOCITY_CONTROL, 'effDuty_l')
            eff_r = self.getData(d, DID_EVB_LUNA_VELOCITY_CONTROL, 'effDuty_r')
            vel_l = self.getData(d, DID_EVB_LUNA_VELOCITY_CONTROL, 'vel_l')
            vel_r = self.getData(d, DID_EVB_LUNA_VELOCITY_CONTROL, 'vel_r')
            actuatorTrim_l = 0.545               # (duty) Angle that sets left actuator zero velocity (center) position relative to home point
            actuatorTrim_r = 0.625               # (duty) Angle that sets right actuator zero velocity (center) position relative to home point
            eff_l -= actuatorTrim_l
            eff_r -= actuatorTrim_r
            # deadbandDuty_l = 0.045
            deadbandDuty_r = 0.0335
            deadbandDuty_l = deadbandDuty_r # match left and right
            deadbandVel = 0.05
            c_l = self.solveInversePlant(ax[0], vel_l, eff_l, deadbandVel, deadbandDuty_l, "left ")
            c_r = self.solveInversePlant(ax[1], vel_r, eff_r, deadbandVel, deadbandDuty_r, "right")
            # string = []
            # for element in c_l:
            #     string.append("{:.9f}".format(element))
            # string = "[" + ", ".join(string) + "]"
            # # print(label, "inverse plant:" , string, " deadband:", deadbandDuty)
            print("\nADD TO MODEL FILE:")
            print("  InversePlant_l: [%.9f, %.9f, %.9f, %.9f, %.9f]" % (c_l[4], c_l[3], c_l[2], c_l[1], c_l[0]))
            print("  InversePlant_r: [%.9f, %.9f, %.9f, %.9f, %.9f]" % (c_r[4], c_r[3], c_r[2], c_r[1], c_r[0]))
            print("  actuatorDeadbandDuty_l: %.9f # (duty) Left  control effort angle from zero (trim) before wheels start spinning." % (deadbandDuty_l))
            print("  actuatorDeadbandDuty_r: %.9f # (duty) Right control effort angle from zero (trim) before wheels start spinning." % (deadbandDuty_r))
            print("  actuatorDeadbandVel: %.9f    # (rad/s) Commanded velocity" % (deadbandVel))

        for a in ax:
            a.grid(True)

    def solveInversePlant(self, ax, vel, eff, deadbandVel, deadbandDuty, label):
            effMod = eff.copy()

            for i in range(len(effMod)):
                if effMod[i] >= 0:
                    effMod[i] = effMod[i] - deadbandDuty
                else:
                    effMod[i] = effMod[i] + deadbandDuty

            c = np.polyfit(vel, effMod, 4)

            velLin = np.linspace(np.min(vel)-1, np.max(vel)+1, 1000)
            effEst = np.polyval(c, velLin)

            for i in range(len(velLin)):
                if velLin[i] > deadbandVel:
                    effEst[i] += deadbandDuty
                elif velLin[i] < -deadbandVel:
                    effEst[i] -= deadbandDuty
                else:
                    effEst[i] += deadbandDuty/deadbandVel * velLin[i]

            ax.plot(vel, eff, '.')
            # ax.plot(vel, effMod, 'g')
            ax.plot(velLin, effEst, 'r')

            return c

    def sensorCompGyrTemp(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        self.sensorCompGen(fig, 'pqr', useTemp=True)

    def sensorCompAccTemp(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        self.sensorCompGen(fig, 'acc', useTemp=True)

    def sensorCompMagTemp(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        self.sensorCompGen(fig, 'mag', useTemp=True)

    def sensorCompGyr(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        self.sensorCompGen(fig, 'pqr')

    def sensorCompAcc(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        self.sensorCompGen(fig, 'acc')

    def sensorCompMag(self, fig=None, axs=None):
        if fig is None:
            fig = plt.figure()
        self.sensorCompGen(fig, 'mag')

    def sensorCompGen(self, fig, name, useTemp=False):
        fig.suptitle('Sensor Comp ' + name + ' - ' + os.path.basename(os.path.normpath(self.log.directory)))
        numSensors = 5
        if name=='mag':
            numSensors = 1
        ax = fig.subplots(4, numSensors, sharex=True, squeeze=False)

        useSampleNumber = 1
        noData = True

        for i in range(numSensors):
            ax[0, i].set_title('X %s %d' % (name, i))
            ax[1, i].set_title('Y %s %d' % (name, i))
            ax[2, i].set_title('Z %s %d' % (name, i))
            if useTemp:
                ax[3, i].set_title('Temperature %s %d' % (name, i))
            else:
                ax[3, i].set_title('Magnitude %s %d' % (name, i))            
            for a in range(3):
                if useTemp:
                    ax[a,i].set_xlabel("Temperature (C)")
                else:
                    if useSampleNumber:
                        ax[a,i].set_xlabel("Sample")
                    else:
                        ax[a,i].set_xlabel("Time (s)")
                if name=='pqr':
                    ax[a,i].set_ylabel("Gyro (deg/s)")
                elif name=='acc':
                    ax[a,i].set_ylabel("Accel (m/s^2)")
                elif name=='mag':
                    ax[a,i].set_ylabel("Mag")

        for a in self.active_devs:
            time = 0.001 * self.getData(a, DID_SCOMP, 'timeMs')
            if np.any(time):
                noData = False

                ucalSensor = None
                ucalSensorLpf = None
                ucalX = None
                if self.showUcal and (name == 'acc' or name == 'pqr'):
                    ucalImus = self.getData(a, DID_SENSORS_UCAL, 'imus')
                    if len(ucalImus) != 0:
                        ucalSensor = ucalImus['I'][name]
                        ucalDt = np.median(np.diff(ucalImus['time']))
                        if ucalDt > 0 and np.isfinite(ucalDt):
                            ucalSensorLpf = savgol_lowpass_filter(ucalSensor, fs=1.0/ucalDt, cutoff=0.0002, polyorder=1, axis=0)
                        if useTemp:
                            ucalX = self.getData(a, DID_SENSORS_UCAL, 'temp')
                        elif useSampleNumber:
                            ucalX = np.arange(ucalSensor.shape[0])
                        else:
                            ucalX = ucalImus['time']

                imu = self.getData(a, DID_SCOMP, name)
                status = self.getData(a, DID_SCOMP, 'status')

                if name=='mag':
                    refVal = self.getData(a, DID_SCOMP, 'referenceMag')
                else:
                    refImu = self.getData(a, DID_SCOMP, 'referenceImu')
                    refImu = refImu
                    refVal = refImu[name]

                print("Serial#: SN" + str(self.log.serials[a]) + " " + name + ": ")
                for i in range(numSensors):
                    temp = imu[:,i]['lpfTemp']
                    sensor = imu[:,i]['lpfLsb']

                    if name=='pqr':
                        scalar = RAD2DEG
                        yspan = 2.5 # deg/s
                    else:   # 'acc'
                        scalar = 1.0
                        yspan = 0.5 # m/s^2 

                    if useTemp:
                        x = temp
                    else:
                        if useSampleNumber:
                            x = np.arange(len(sensor[:,0]))
                        else:
                            x = time

                    if ucalSensor is not None:
                        ux = ucalX[:,i] if useTemp else ucalX
                        ax[0,i].plot(ux, ucalSensor[:,i,0]*scalar, color='0.6', label="UCAL" if i==0 else None)
                        ax[1,i].plot(ux, ucalSensor[:,i,1]*scalar, color='0.6')
                        ax[2,i].plot(ux, ucalSensor[:,i,2]*scalar, color='0.6')

                    # ax[0,i].plot(x, sensor[:,0], label=self.log.serials[d] if i==0 else None)
                    ax[0,i].plot(x, sensor[:,0]*scalar, label=self.log.serials[a])
                    ax[1,i].plot(x, sensor[:,1]*scalar)
                    ax[2,i].plot(x, sensor[:,2]*scalar)
                    if not useTemp:
                        ax[3,i].plot(x, temp)
                    else:
                        if name=='acc':
                            ax[3,i].plot(x, np.linalg.norm(sensor, axis=1)*scalar)

                    # Print mean and last value
                    xstr = "IMU" + str(i) + ", Mean: ["
                    for j in range(3):
                        xstr += format(np.mean(sensor[:,j])*scalar, '10.6f')
                        if j < 2:
                            xstr += ","
                    xstr += "],  "
                    xstr += "Last: ["
                    for j in range(3):
                        xstr += format(sensor[-1,j]*scalar, '10.6f')
                        if j < 2:
                            xstr += ","
                    xstr += "]"
                    print(xstr)

                    if self.showReference:
                        # Show sensor valid status bit
                        if name=='acc':
                            valid = 0.0 + ((status & 0x00000200) != 0) * scalar * 0.25
                        else:
                            valid = 0.0 + ((status & 0x00000100) != 0) * scalar * 0.25
                        ax[0,i].plot(x, valid * np.max(sensor[:,0]), color='y', label="Sensor Valid")
                        ax[1,i].plot(x, valid * np.max(sensor[:,1]), color='y')
                        ax[2,i].plot(x, valid * np.max(sensor[:,2]), color='y')

                        for j in range(3):
                            ax[j, i].plot(x, refVal[:, j] * scalar, color='red', label="reference")

                    if ucalSensorLpf is not None:
                        ux = ucalX[:,i] if useTemp else ucalX
                        ax[0,i].plot(ux, ucalSensorLpf[:,i,0]*scalar, color='m', label="UCAL SavGol 0.0002Hz" if i==0 else None)
                        ax[1,i].plot(ux, ucalSensorLpf[:,i,1]*scalar, color='m')
                        ax[2,i].plot(ux, ucalSensorLpf[:,i,2]*scalar, color='m')

        if noData:
            return

        # Show serial numbers
        self.legends_add(ax[0,0].legend(ncol=2))

        for a in ax:
            for b in a:
                b.grid(True)
                lim = b.get_ylim()
                mid = 0.5 * (lim[0] + lim[1])
                span = lim[1] - lim[0]
                span = max(span, yspan)
                b.set_ylim([mid-span/2, mid+span/2])

    def linearityAcc(self, fig=None, axs=None):
        fig.suptitle('Accelerometer Linearity - ' + os.path.basename(os.path.normpath(self.log.directory)))
        numImus = 5
        ax = fig.subplots(3, numImus)

        for a in range(numImus):
            ax[0, a].set_title('Acc%d X' % (a))
            ax[1, a].set_title('Acc%d Y' % (a))
            ax[2, a].set_title('Acc%d Z ' % (a))
            for d in range(3):
                ax[d,a].set_xlabel("ref m/s^2")
                ax[d,a].set_ylabel("residual m/s^2")

        for d in self.active_devs:
            sampleCount = self.getData(d, DID_SCOMP, 'sampleCount')
            # imu = self.getData(d, DID_SCOMP, 'pqr')
            imu = self.getData(d, DID_SCOMP, 'acc')
            reference = self.getData(d, DID_SCOMP, 'referenceImu')

            for i in range(numImus):
                for a in range(3): # range through axes
                    data = imu[:,i]['lpfLsb'][:,a]
                    refdata = reference['acc'][:,a]
                    residual = [a - b for a, b in zip(refdata, data)]
                    if a == 0:
                        ax[a,i].plot(refdata, residual, label=self.log.serials[d])
                    else:
                        ax[a,i].plot(refdata, residual)


        # Show serial numbers
        self.legends_add(ax[0,0].legend(ncol=2))

        yspan = 0.5 # m/s^2 

        for a in ax:
            for b in a:
                b.grid(True)
                # lim = b.get_ylim()
                # mid = 0.5 * (lim[0] + lim[1])
                # span = lim[1] - lim[0]
                # span = max(span, yspan)
                # b.set_ylim([mid-span/2, mid+span/2])

    def linearityGyr(self, fig=None, axs=None):
        fig.suptitle('Gyro Linearity - ' + os.path.basename(os.path.normpath(self.log.directory)))
        numImus = 5
        ax = fig.subplots(3, numImus)

        for a in range(numImus):
            ax[0, a].set_title('Gyr%d P' % (a))
            ax[1, a].set_title('Gyr%d Q' % (a))
            ax[2, a].set_title('Gyr%d R ' % (a))
            for d in range(3):
                ax[d,a].set_xlabel("ref rad/s")
                ax[d,a].set_ylabel("residual rad/s")

        for d in self.active_devs:
            sampleCount = self.getData(d, DID_SCOMP, 'sampleCount')
            imu = self.getData(d, DID_SCOMP, 'pqr')
            # imu = self.getData(d, DID_SCOMP, 'acc')
            reference = self.getData(d, DID_SCOMP, 'referenceImu')

            for i in range(numImus):
                for a in range(3): # range through axes
                    data = imu[:,0]['lpfLsb'][:,a]
                    refdata = reference['pqr'][:,a]
                    residual = [a - b for a, b in zip(refdata, data)]
                    if a == 0:
                        ax[a,i].plot(refdata, residual, label=self.log.serials[d])
                    else:
                        ax[a,i].plot(refdata, residual)


        # Show serial numbers
        self.legends_add(ax[0,0].legend(ncol=2))

        yspan = 0.5 # m/s^2 

        for a in ax:
            for b in a:
                b.grid(True)
                # lim = b.get_ylim()
                # mid = 0.5 * (lim[0] + lim[1])
                # span = lim[1] - lim[0]
                # span = max(span, yspan)
                # b.set_ylim([mid-span/2, mid+span/2])

    def showFigs(self):
        if self.show:
            plt.show()


def main():
    np.set_printoptions(linewidth=200)
    home = expanduser("~")
    file = open(home + "/Documents/Inertial_Sense/log_inspector.yaml", 'r')
    config = yaml.load(file)
    directory = config["directory"]
    directory = "/home/superjax/Code/IS-inertialsense/cpp/SDK/cltool/build/IS_logs"
    directory = r"C:\Users\quaternion\Downloads\20181218_Compass_Drive\20181218 Compass Drive\20181218_101023"
    serials = config['serials']

    log2 = Log()
    log2.load(directory, serials)

    plotter = logPlot(True, True, 'svg', log2)
    plotter.setDownSample(5)
    # plotter.deltatime()
    # plotter.debugfArr()
    # plotter.debugiArr()
    # plotter.debuglfArr()
    # plotter.gnssStats()
    # plotter.rtkStats()
    # plotter.insStatus()
    # plotter.hdwStatus()
    # plotter.temp()
    # plotter.att()
    # plotter.lla()
    # plotter.uvw()
    # plotter.ned()
    # plotter.nedMap()
    # plotter.magDec()
    plotter.rtkDebug()
    # plotter.wheelEncoder()
    # plotter.groundVehicle()

    plotter.showFigs()

if __name__ == '__main__':
    main()