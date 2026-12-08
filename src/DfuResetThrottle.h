/**
 * @file DfuResetThrottle.h
 * @brief Spaces out USB resets of DFU devices across all threads in this process.
 *
 * Boards programmed in parallel finish within a moment of each other, so without this a fixture resets
 * and re-enumerates all at once. That burst behind a shared hub has been seen to precede xHCI host
 * controller failures ("HC died"), which also takes out every other device on that controller.
 *
 * The gate is used by the DFU bootloader and firmware updater around each write that makes a device reset. The wait it
 * imposes is computed by a pure function of the deadline and the current time, so it can be tested without a clock.
 *
 * @author Walt Johnson on 2026-11-06
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#ifndef DFU_RESET_THROTTLE_H
#define DFU_RESET_THROTTLE_H

#include <chrono>
#include <mutex>
#include <thread>

#define DFU_USB_RESET_SPACING_MS    250     // (ms) minimum quiet time between USB resets of DFU devices

/**
 * Scoped gate around any operation that makes a DFU device reset and re-enumerate. Construction blocks until
 * this caller's turn; the operation runs while the gate is held, and destruction starts the spacing interval.
 *
 * Holding the lock through the operation is deliberate: pre-reserved time slots only space out the deadlines,
 * so callers delayed past theirs (scheduling, or an earlier reset running long) could still reset back-to-back.
 * Measuring from when the operation actually finished guarantees the spacing. A lone caller does not wait.
 *
 * Keep the scope to the reset-triggering call only: everything else waits on the shared lock meanwhile. The lock
 * is not recursive, so never nest gates.
 */
class DfuUsbResetGate
{
public:
    using clock = std::chrono::steady_clock;

    /**
     * Takes the shared lock, then waits until the spacing interval started by the previous gate has elapsed.
     *
     * The wait is computed by waitTime() from the current time, so a caller arriving after the interval has expired does
     * not wait at all.
     */
    DfuUsbResetGate() : m_lock(state().mutex) { std::this_thread::sleep_for(waitTime(state().nextAllowed, clock::now())); }

    /** Starts the spacing interval from the moment the reset-triggering operation finished, then releases the lock. */
    ~DfuUsbResetGate() { state().nextAllowed = clock::now() + std::chrono::milliseconds(DFU_USB_RESET_SPACING_MS); }

    /**
     * Computes how long a gate must wait before its operation may start.
     *
     * @param nextAllowed the earliest time the next reset may start, set when the previous gate was destroyed
     * @param now the current time
     * @return the time remaining until @p nextAllowed, or zero when it has already passed
     */
    static clock::duration waitTime(clock::time_point nextAllowed, clock::time_point now) { return (nextAllowed > now) ? (nextAllowed - now) : clock::duration::zero(); }

    DfuUsbResetGate(const DfuUsbResetGate&) = delete;
    DfuUsbResetGate& operator=(const DfuUsbResetGate&) = delete;

private:
    /** The state shared by every gate in the process. */
    struct State
    {
        std::mutex mutex;               //!< serializes the gated operations
        clock::time_point nextAllowed;  //!< earliest time the next gated operation may start
    };

    /**
     * Returns the process-wide gate state, created on first use.
     * @return the shared state
     */
    static State& state()
    {
        static State s;
        return s;
    }

    std::lock_guard<std::mutex> m_lock;    //!< held for the gate's lifetime
};

#endif // DFU_RESET_THROTTLE_H
