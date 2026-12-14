/**
 * @file ISBFirmwareUpdater.cpp
 * @brief Firmware updater for IMX-5 devices through the ISB bootloader (ISbl).
 *
 * The updater resets a device running its application into ISbl, waits for the bootloader to enumerate, checks the
 * image against the target's writable flash window, and transfers it. It is one of the target-specific updaters driven
 * by ISFirmwareUpdater.
 *
 * @author Kyle Mallory on 5/29/24.
 * @copyright Copyright (c) 2024-2026 Inertial Sense, Inc. All rights reserved.
 */

#include "ISBFirmwareUpdater.h"
#include "InertialSense.h"

// IMX-5 (STM32L4) flash geometry — mirrors the bootloader constants in
// hw-libs/mcu/STM32L4/drivers/d_flash.h. Used to bound-check an image against the
// target ISbl's writable flash window before erasing (SN-8314).
#define IMX5_FLASH_START_ADDR       0x08000000u
#define IMX5_LOGICAL_PAGE_SIZE      0x10000u    //!< 64K ISbl "logical page" (select_page granularity)
#define IMX5_ISBL_PAGES_LEGACY      7           //!< v6g and earlier expose logical pages 0..6
#define IMX5_ISBL_PAGES_EXPANDED    8           //!< v6j and later expose logical pages 0..7
#define IMX5_WRP_RESERVED           0x8000u     //!< top 32K of the 8-page window is WRP calibration/config (not app-writable; see SN-8313)

/**
 * Longest a reboot wait may be held open by the keep-alive, measured from last_reboot.
 *
 * The keep-alive suppresses the host's 20 s watchdog, so it MUST be bounded -- an unbounded keep-alive
 * turns a genuine stall into a hang instead of a failure. Matches the 20 s give-up budget the UPDATE_DONE
 * path already applies to the same wait, so the session's worst case is this budget plus the host's 20 s
 * silence watchdog.
 */
#define ISB_REBOOT_KEEPALIVE_BUDGET_MS   20000u

/**
 * Silence (ms) required on the port before the erase sequence begins. It must exceed the longest round trip to the
 * device, so that every reply to an earlier, re-sent command has arrived and been discarded first. A link through a
 * relay shows round trips of several hundred milliseconds.
 */
#define ISB_ERASE_QUIET_MS               500u

/**
 * Longest the wait for a device to reach ISbl may be held open, measured from the FIRST reboot attempt
 * rather than the latest. The retry in the INITIALIZING step re-issues rebootToISB() every 10-20 s, and
 * that call restamps last_reboot -- so a bound derived from last_reboot can never expire, and a device
 * that never reaches ISbl is waited on forever instead of failing. Generous enough for several retries.
 */
#define ISB_ISBL_PHASE_BUDGET_MS         60000u


/**
 * This is an internal method used to send an update message to the host system regarding the status of the update process
 * This variation allows for printf-based string formatting
 * @param level the criticality/severity of this message (0 = Critical, 1 = Error, 2 = Warning, 3 = Info, 4 = Debug, etc)
 * @param message the actual message to be sent to the host
 * @
 * @return true if the message was sent, false if there was an error
 */
bool ISBFirmwareUpdater::fwUpdate_sendProgressFormatted(int level, const char* message, ...) {
    static char buffer[256];
    size_t msg_len = 0;

    memset(buffer, 0, sizeof(buffer));
    if (message) {
        va_list ap;
        va_start(ap, message);
        msg_len = vsnprintf(buffer, sizeof(buffer) - 1, message, ap) + 1;
        va_end(ap);
    }

    if (msg_len >= sizeof(buffer)-1)
        return false;

    fwUpdate::payload_t msg;
    msg.hdr.target_device = fwUpdate::TARGET_HOST; // progress messages always go back to the host.
    msg.hdr.msg_type = fwUpdate::MSG_UPDATE_PROGRESS;
    msg.data.progress.session_id = session_id;
    msg.data.progress.status = session_status;

    // We have a few different steps that we need to monitor; transfer, erase, write, and possible verify
    // We really should update the protocol to address its shortcoming, and handle multiple states, but that would be A LOT of work
    // instead, rather than reporting actual chunks, we'll report an arbitrary number of chunks that is derived from the total steps

    msg.data.progress.totl_chunks = 1000;
    uint16_t numChunks = _MAX(0, _MIN(session_total_chunks, last_chunk_id+1));
    transferProgress = (float)numChunks / (float)session_total_chunks;
    msg.data.progress.num_chunks = (uint16_t)(((transferProgress * 0.1) + (eraseProgress * 0.2) + (writeProgress * 0.7)) * 1000);

    msg.data.progress.msg_level = level;
    msg.data.progress.msg_len = msg_len;
    msg.data.progress.message = 0;

    msg_len = fwUpdate_packPayload(build_buffer, sizeof(build_buffer), msg, buffer);
    return fwUpdate_writeToWire((fwUpdate::target_t) msg.hdr.target_device, build_buffer, msg_len);
}


/**
 * Same as fwUpdate_sendProgressFormatted() but allows overriding the progress total/num chunks for this progress message.
 * Normally, you shouldn't use this, but some update mechanisms need a way to send additional progress, such as during
 * finalization, etc.
 * @param level
 * @param total_chunks
 * @param num_chunks
 * @param message
 * @param ...
 * @return
 */
bool ISBFirmwareUpdater::fwUpdate_sendProgressFormatted(int level, int total_chunks, int num_chunks, const char* message, ...) {
    static char buffer[256];
    size_t msg_len = 0;

    if ((session_id == 0) || (session_status == fwUpdate::NOT_STARTED))
        return false;

    if (message) {
        va_list ap;
        va_start(ap, message);
        msg_len = vsnprintf(buffer, sizeof(buffer) - 1, message, ap);
        va_end(ap);
    } else
        memset(buffer, 0, sizeof(buffer));

    if (msg_len >= sizeof(buffer)-1)
        return false;

    fwUpdate::payload_t msg;
    msg.hdr.target_device = fwUpdate::TARGET_HOST; // progress messages always go back to the host.
    msg.hdr.msg_type = fwUpdate::MSG_UPDATE_PROGRESS;
    msg.data.progress.session_id = session_id;
    msg.data.progress.status = session_status;
    msg.data.progress.totl_chunks = total_chunks;
    msg.data.progress.num_chunks = _MAX(0, _MIN(total_chunks, num_chunks));
    msg.data.progress.msg_level = level;
    msg.data.progress.msg_len = msg_len;
    msg.data.progress.message = 0;

    msg_len = fwUpdate_packPayload(build_buffer, sizeof(build_buffer), msg, buffer);
    return fwUpdate_writeToWire((fwUpdate::target_t) msg.hdr.target_device, build_buffer, msg_len);
}


// this is called internally by processMessage() to do the things to do, it should also be called periodically to send status updated, etc.
bool ISBFirmwareUpdater::fwUpdate_step(fwUpdate::msg_types_e msg_type, bool processed) {
    if (session_status == fwUpdate::NOT_STARTED)
        return false;

    // This allows suspending the fwUpdate for until a set time - usually during instances such as
    // device reboots, where we don't want to try and spin while devices
    if (nextStepMs && ((int32_t)(current_timeMs() - nextStepMs) < 0))  // suspending the fwUpdate execution until this time
        return false;
    nextStepMs = 0; // always reset back to 0 when elapsed so we don't get held up if the clock rolls over

    // SN-8514: keep-alive, hoisted above every device lookup and early return below.
    //
    // The host treats ANY received message as a keep-alive (FirmwareUpdate.cpp:708 -> resetTimeout) and
    // its watchdog is 20s (FirmwareUpdate.h:445). The two per-state heartbeats further down both sit
    // *after* a getDevice(ENCODE_DEV_INFO_TO_UNIQUE_ID(target_devInfo)) lookup whose failure path exits
    // early -- and a miss also nulls `device`, which then trips the `if (!device) return false` below on
    // every later call. That would silence the keep-alive in exactly the window it exists to cover: while
    // the device is mid-reboot and momentarily unfindable. A keep-alive must never depend on the thing it
    // is covering for.
    //
    // Only INITIALIZING/FINALIZING need this: those are the two states that wait on a rebooting device
    // and produce no other traffic. Erase/write/verify already emit progress that resets the watchdog.
    // It shares `nextProgressReport` with those per-state heartbeats so the two can never double-emit,
    // and it reuses their exact wording so log-based tooling reads the same strings as before.
    // The (now - last_reboot) bound is load-bearing, not defensive: the keep-alive suppresses the host's
    // watchdog, so without a bound a device that never comes back is waited on forever instead of
    // failing. Once the budget is spent we deliberately fall silent and let the watchdog do its job.
    // INITIALIZING is measured from the phase start, not from last_reboot: its own retry restamps
    // last_reboot, which would make that age never expire.
    uint32_t keepAliveSince = (session_status == fwUpdate::INITIALIZING) ? isblPhaseStartMs : last_reboot;
    uint32_t keepAliveBudget = (session_status == fwUpdate::INITIALIZING) ? ISB_ISBL_PHASE_BUDGET_MS
                                                                         : ISB_REBOOT_KEEPALIVE_BUDGET_MS;
    if ((progress_interval > 0) && (nextProgressReport < current_timeMs()) &&
        ((session_status == fwUpdate::INITIALIZING) || (session_status == fwUpdate::FINALIZING)) &&
        (keepAliveSince != 0) && ((current_timeMs() - keepAliveSince) <= keepAliveBudget)) {
        nextProgressReport = current_timeMs() + progress_interval;
        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_INFO, "Waiting for device [%s] to reboot into %s mode.",
                                       ISDevice::getIdAsString(target_devInfo).c_str(),
                                       (session_status == fwUpdate::INITIALIZING) ? "ISbl" : "APP");
    }

    if (!device)    // nothing to do without a valid device
        return false;

    FnProfiler fn("ISBFirmwareUpdater::fwUpdate_step() [" + device->getIdAsString() + "]", 30000);

    // if we're running ISBootloader, so we need to make sure that we have EXPLICIT_READ access to the port - so that the ISComm parser doesn't try and pull data...
    if (portIsValid(device->port) && (portType(device->port) & PORT_TYPE__COMM)) {
        if (device->devInfo.hdwRunState == HDW_STATE_BOOTLOADER)
            COMM_PORT(device->port)->flags |= COMM_PORT_FLAG__EXPLICIT_READ;
        else
            COMM_PORT(device->port)->flags &= ~COMM_PORT_FLAG__EXPLICIT_READ;
    }

    if (session_status == fwUpdate::INITIALIZING) {
        // if we are INITIALIZING, its because fwUpdate_startUpdate() was called, we've successfully issued
        // a RESET_INTO_BOOTLOADER, and we're waiting for the device to become available again, but in
        // BOOTLOADER mode.  Its possible, if we are connected via a USB port, that we will get a new port
        // id, so we need to scan ports to see if that device becomes available through a new port. Once we
        // have the expected SN# and the device is reporting as running in HDW_STATE_BOOTLOADER, then we can
        // advance to ready. The ISFirmwareUpdater should handle most of this for us, we just need to tell it
        // to look for new ISDevices.

        // NOTE: Because fwUpdate_step() can be called very frequently, this can bog-down the OS if we try
        // and open ports too quickly, before they are ready.  If attempt to connect() fails, we should throttle
        // back this and return

        // Hold the incoming (constructor-supplied) handle across the lookup: assigning the lookup result
        // directly to the member would drop the last reference to the parent device on a miss, both
        // discarding the fallback this error's own text implies was intended and leaving a null `device`
        // for the next fwUpdate_step() to dereference.
        device_handle_t parentDevice = device;
        uint64_t targetId = ENCODE_DEV_INFO_TO_UNIQUE_ID(target_devInfo);
        device = deviceManager.getDevice(targetId);
        if (!device) {   // nothing to do without a valid device -- This is a bigger error and we should probably log the error
            device = parentDevice;
            // Report BOTH sides of the failed comparison. getDevice() recomputes each device's unique id
            // from its *live* devInfo, so a miss means either target_devInfo was never populated (a zeroed
            // id) or the registry's copy of this device diverged from the app-mode snapshot taken in
            // fwUpdate_startUpdate() -- notably ISDevice::validate() zeroes hdwId/devInfo for the duration
            // of a query, so a device mid-validate is momentarily unfindable by id. Only emitted when the
            // target id changes: fwUpdate_step() runs very frequently, and dumping the registry on every
            // step would both flood the log and perturb the timing being diagnosed.
            if (targetId != lastMissingTargetId) {
                lastMissingTargetId = targetId;
                std::string candidates;
                for (auto candidate : deviceManager.getDevicesAsVector()) {
                    if (!candidate) continue;
                    char line[192];
                    snprintf(line, sizeof(line), "\n    %s uid=0x%016llx hdwType=%u hdwVer=%u.%u sn=%u runState=%d",
                             candidate->getIdAsString().c_str(),
                             (unsigned long long)ENCODE_DEV_INFO_TO_UNIQUE_ID(candidate->devInfo),
                             candidate->devInfo.hardwareType, candidate->devInfo.hardwareVer[0],
                             candidate->devInfo.hardwareVer[1], candidate->devInfo.serialNumber,
                             candidate->devInfo.hdwRunState);
                    candidates += line;
                }
                if (candidates.empty())
                    candidates = "\n    (DeviceManager is empty)";
                log_error(IS_LOG_FWUPDATE, "ISBFirmwareUpdater target device %s (uid=0x%016llx hdwType=%u hdwVer=%u.%u sn=%u runState=%d) cannot be located in DeviceManager, but is also not the parent device (%s). Registry holds:%s",
                          ISDevice::getIdAsString(target_devInfo).c_str(), (unsigned long long)targetId,
                          target_devInfo.hardwareType, target_devInfo.hardwareVer[0], target_devInfo.hardwareVer[1],
                          target_devInfo.serialNumber, target_devInfo.hdwRunState,
                          parentDevice ? parentDevice->getIdAsString().c_str() : "none",
                          candidates.c_str());
            }
            return false;
        }

        if (portIsValid(device->port) && !device->isConnected()) {
            log_debug(IS_LOG_FWUPDATE, "Device %s is disconnected... Attempting to reconnect.", device->getIdAsString().c_str());
            if (!device->connect(false)) {   // we will revalidate below, asynchronously
                log_warn(IS_LOG_FWUPDATE,"Device %s failed to reconnect.", device->getIdAsString().c_str());
                // SLEEP_MS(100);
            }
        }

        if (device->isConnected()) {
            if (!device->hasDeviceInfo() && (device->validateAsync() != 1))
                return true;    // we'll keep in our current state until we can validate the device

            if (device->devInfo.hdwRunState == HDW_STATE_BOOTLOADER) {
                fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_INFO, "Rediscovered %s running in ISbl (v%1d%c) mode.", device->getIdAsString().c_str(), device->devInfo.firmwareVer[0], device->devInfo.firmwareVer[1]);

                for (int retry = 3; retry > 0; retry--) {
                    if (fetch_device_info_and_signature() == IS_OP_OK) {
                        break;
                    }
                }

                session_status = fwUpdate::READY;
                isblPhaseStartMs = 0;       // phase complete; a later phase starts its own clock
            }

            if (session_status != fwUpdate::READY)
            { // device or no device -- we can still do this check.
                // Give up on the PHASE, not just on a retry. Retrying forever cannot be right: the
                // keep-alive above suppresses the host's watchdog, so without this the session would wait
                // on a device that never reaches ISbl indefinitely.
                if ((isblPhaseStartMs != 0) &&
                    ((current_timeMs() - isblPhaseStartMs) > ISB_ISBL_PHASE_BUDGET_MS)) {
                    fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_ERROR,
                        "Device [%s] never reached ISbl mode within %us; giving up.",
                        ISDevice::getIdAsString(target_devInfo).c_str(), ISB_ISBL_PHASE_BUDGET_MS / 1000);
                    session_status = fwUpdate::ERR_TIMEOUT;
                    fn.mark("Finished INITIALIZING step.");
                    return false;
                }
                if ((current_timeMs() - last_reboot) > (device->hdwId == IS_HARDWARE_IMX_5_0 ? 10000 : 20000)) {
                    rebootToISB();  // try rebooting the device again.
                }
                if ((progress_interval > 0) && (nextProgressReport < current_timeMs())) {
                    nextProgressReport = current_timeMs() + progress_interval;
                    fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_INFO, "Waiting for device [%s] to reboot into ISbl mode.", ISDevice::getIdAsString(target_devInfo).c_str()); // note we use target_devInfo since we don't have a good device yet
                }
            }
        }
        fn.mark("Finished INITIALIZING step.");
    }

    if ((session_status >= fwUpdate::READY) && (session_status <= fwUpdate::FINALIZING)) {
        switch (updateState) {
            case UPLOADING: // transfer
                if (transferProgress >= 1.0f) {
                    // SN-8314: Preflight the fully-buffered image against the target ISbl's writable
                    // flash window BEFORE erasing. Erasing invalidates the existing APP; if the new
                    // image then can't be written (e.g. it needs a logical page this bootloader
                    // rejects), the device would be stranded in ISbl with no valid firmware. This is
                    // the earliest point at which BOTH the ISbl version and the complete image are known.
                    uint32_t imageTop = calcFinalImageTopAddress();
                    uint32_t flashTop = getWritableFlashTopAddress();
                    if (imageTop > flashTop) {
                        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_ERROR,
                            "(ISB) Firmware image is too large for %s bootloader (ISbl v%1d%c): image writes up to 0x%08X, but writable flash ends at 0x%08X (%u bytes over). Aborting before erase; flash is left unmodified.",
                            device->getIdAsString().c_str(),
                            device->devInfo.firmwareVer[0], device->devInfo.firmwareVer[1],
                            imageTop, flashTop, (unsigned)(imageTop - flashTop));
                        // NOTE: The device is left in ISbl and cannot be returned to APP from here. On
                        // entry to ISbl the bootloader invalidates the app-validity header (hash), and
                        // it is only re-validated by an actual write -- there is no protocol command to
                        // re-hash the existing (unmodified) flash. Recover by flashing a compatible
                        // (smaller) image. See SN-8314.
                        session_status = fwUpdate::ERR_NOT_ENOUGH_MEMORY;
                        break;
                    }
                    updateState = ERASING;
                }
                session_status = fwUpdate::IN_PROGRESS;
                break;
            case ERASING: // prepare for erase
                eraseState = eraseFlash_step();
                if (eraseState >= ERASE_DONE)
                    updateState = WRITING;
                fn.mark("Finished ERASING step.");
                break;
            case WRITING: // prepare for write
                writeState = writeFlash_step(writeTimeout);
                if (writeState >= WRITE_DONE)
                    updateState = VERIFYING;
                fn.mark("Finished WRITING step.");
                break;
            case VERIFYING: // waiting for write to finish
                if (doVerify) {
                    // do some verify step??
                } else {
                    updateState = REBOOT_TO_APP;
                }
                break;
            case REBOOT_TO_APP:
                if (device->devInfo.hdwRunState == HDW_STATE_BOOTLOADER)
                    rebootToAPP(false);
                session_status = fwUpdate::FINALIZING;
                last_reboot = current_timeMs();
                nextStepMs = last_reboot + 2000;  // give device 2s to start rebooting
                updateState = UPDATE_DONE;
                break;
            case UPDATE_DONE: {
                // Async wait: device is rebooting from bootloader to APP mode.
                // Keep session_status == FINALIZING until device is rediscovered in APP mode.

                // Heartbeat: emit a progress message at progress_interval regardless of
                // which sub-branch we take below. The host (ISFirmwareUpdater) treats any
                // received message as a keep-alive (FirmwareUpdate.cpp:708 → resetTimeout);
                // without it, session_status flips to ERR_TIMEOUT after 20s and the parent
                // reports "No Response from device" while the device is genuinely rebooting.
                // Bounded for the same reason as the INITIALIZING/FINALIZING keep-alive: because it
                // suppresses that watchdog, an unbounded keep-alive would wait on a device that never
                // comes back forever instead of failing.
                if ((progress_interval > 0) && (nextProgressReport < current_timeMs()) &&
                    ((current_timeMs() - last_reboot) <= ISB_REBOOT_KEEPALIVE_BUDGET_MS)) {
                    nextProgressReport = current_timeMs() + progress_interval;
                    fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_INFO,
                        "Waiting for device [%s] to reboot into APP mode.",
                        ISDevice::getIdAsString(target_devInfo).c_str());
                }

                // One deadline governing every wait below. The image is fully written by this point, so
                // no branch may block indefinitely on the device coming back -- the per-branch checks
                // remain for their specific messages.
                bool appWaitExpired = ((current_timeMs() - last_reboot) > ISB_REBOOT_KEEPALIVE_BUDGET_MS);

                // Periodically trigger port rediscovery
                if (current_timeMs() > nextPortCheck) {
                    portManager.discoverPorts();
                    nextPortCheck = current_timeMs() + 1000;
                }

                // Re-fetch device (port may have changed after USB re-enumeration). Hold the current
                // handle across the lookup: assigning the result straight to the member drops the last
                // reference on a miss, and every later fwUpdate_step() then returns at the `if (!device)`
                // guard near the top -- silencing the keep-alive and letting the host's 20s watchdog fail
                // an upload that had completed. Same as the lookup in the INITIALIZING block above.
                device_handle_t priorDevice = device;
                device = deviceManager.getDevice(ENCODE_DEV_INFO_TO_UNIQUE_ID(target_devInfo));
                if (!device) {
                    device = priorDevice;
                    // Device not yet rediscovered — keep waiting (heartbeat above)
                    if (appWaitExpired) {
                        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_WARN,
                            "Timed out waiting for device [%s] to reboot into APP mode. Upload was successful.",
                            ISDevice::getIdAsString(target_devInfo).c_str());
                        // Fall through to finish — the upload itself succeeded
                    } else {
                        break;  // keep waiting
                    }
                } else {
                    // Device found — try to connect and validate
                    if (portIsValid(device->port) && !device->isConnected()) {
                        if (!device->connect(false) && !appWaitExpired)
                            break;  // retry next cycle; once the budget is spent, report below
                    }

                    if (device->isConnected()) {
                        if (!device->hasDeviceInfo() && (device->validateAsync() != 1) && !appWaitExpired)
                            break;  // keep waiting for validation; a spent budget falls to the state check

                        if (device->devInfo.hdwRunState != HDW_STATE_APP) {
                            // Still in bootloader or unknown — keep waiting
                            if (appWaitExpired) {
                                fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_WARN,
                                    "Device [%s] rebooted but not in APP mode (state=%d). Upload was successful.",
                                    device->getIdAsString().c_str(), device->devInfo.hdwRunState);
                                // Fall through to finish
                            } else {
                                break;
                            }
                        } else {
                            fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_INFO,
                                "Device [%s] confirmed running in APP mode.",
                                device->getIdAsString().c_str());
                        }
                    } else if (!appWaitExpired) {
                        break;  // not yet connected
                    } else {
                        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_WARN,
                            "Device [%s] did not reopen its port after reboot. Upload was successful.",
                            ISDevice::getIdAsString(target_devInfo).c_str());
                        // Fall through to finish — the upload itself succeeded
                    }
                }

                // Finalize — either confirmed APP mode or timed out (upload was successful either way)
                if (imgStream) { delete imgStream; imgStream = nullptr; }
                if (imgBuffer) { delete imgBuffer; imgBuffer = nullptr; }
                session_status = fwUpdate::FINISHED;
                fn.mark("Finished UPDATE_DONE step.");
                break;
            }
        }
        fn.mark("Finished non-initializing steps.");
    }

#ifdef DEBUG_INFO
    char prog_msg[256];
        memset(prog_msg, 0, sizeof(prog_msg)); // clear any messages...
        if (msg->hdr.msg_type == fwUpdate::MSG_UPDATE_CHUNK)
            snprintf(prog_msg, sizeof(prog_msg), "DEV :: Received MSG %s (Chunk %d)...\n", MSG_TYPES[msg->hdr.msg_type], msg->data.chunk.chunk_id);
        else
            snprintf(prog_msg, sizeof(prog_msg), "DEV :: Received MSG %s...\n", MSG_TYPES[msg->hdr.msg_type]);
        PRINTF("%s", prog_msg);
    if (result)ISFirmware
        sendProgress(3, (const char *)prog_msg);
#endif // DEBUG_INFO

    if ((session_status < fwUpdate::NOT_STARTED) || (session_status != last_session_status)) {
        last_session_status = session_status;
        fwUpdate_sendProgress();
    }

    return true;
}


// called internally to perform a system reset of various severity per reset_flags (HARD, SOFT, etc)
bool ISBFirmwareUpdater::fwUpdate_performReset(fwUpdate::target_t target_id, fwUpdate::reset_flags_e reset_flags) {
/*
    RESET_SOFT = 0,             // typically, a software reset (start the program over, but don't remove power or clear RAM)
    RESET_HARD = 1,             // a hard reset, in which the device is power-cycled; this may not always be possible since generally software on a device can't remove its own power
    RESET_INTO_BOOTLOADER = 2,  // indicates that the device should reset into the bootloader (this may not always be possible)
    RESET_CONFIG = 4,           // indicates that the device should clear its configuration before performing the reset (Ie, factory reset?)
    RESET_UPSTREAM = 8,         // indicates that this device should reset all of its upstream devices, in addition to itself
*/

    if (reset_flags == fwUpdate::RESET_SOFT) {
        if (device->devInfo.hdwRunState == HDW_STATE_BOOTLOADER) {
            rebootToAPP(true);
            SLEEP_MS(250);
        }
        return true;
    }

    if (reset_flags == fwUpdate::RESET_INTO_BOOTLOADER) {
        rebootToISB();
        SLEEP_MS(250);
        return true;
    }

    return false;
}

// called internally (by the receiving device) to populate the dev_info_t struct for the requested device
bool ISBFirmwareUpdater::fwUpdate_queryVersionInfo(fwUpdate::target_t target_id, dev_info_t& dev_info) {
    if (device->isConnected() && device->hasDeviceInfo() && device->matchesHdwId(IS_HARDWARE_IMX_5_0)) {
        dev_info = device->DeviceInfo();
        return true;
    }
    return false;
}

/**
 * This is called by fwUpdate_handleInitialize() (via fwUpdate_processMessage()) when the REQ_UPDATE message is received.
 * This initializes the session to begin receiving firmware image chunks for the target device, and includes other
 * parameters such as image slot, image size, and report interval, etc.
 *
 * It is expected that this function should return a fwUpdate::update_status_e, indicating the state of the session is
 * valid by returning INITIALIZING (session is good, but don't start sending data) or READY (start sending data), or
 * that there was a problem by an fwUpdate::ERR_* status. If the message is invalid and otherwise ignored, this should
 * return fwUpdate::NOT_STARTED (this will cause the remote to likely try again).
 */

fwUpdate::update_status_e ISBFirmwareUpdater::fwUpdate_startUpdate(const fwUpdate::payload_t& msg) {
    session_image_size = msg.data.req_update.file_size;

    if (msg.hdr.target_device != fwUpdate::TARGET_ISB_IMX5)
        return fwUpdate::ERR_INVALID_TARGET;

    FnProfiler fn("ISBFirmwareUpdater::fwUpdate_startUpdate() [" + ( device ? device->getIdAsString() : "") + "]");

    if ((session_status < fwUpdate::NOT_STARTED) || (session_status >= fwUpdate::READY))
        return session_status;  // the session has already been started; we probably shouldn't allow it to be interrupted
        // TODO: the above it tricky, because if the session gets stuck, it can't be restarted again.
        //   in a sense, the purpose here is to allow the session to be reset BACK to INITIALIZING or READY

    if (device && device->hasDeviceInfo())
        target_devInfo = device->DeviceInfo();

    if (!imgBuffer) // don't leak memory
        imgBuffer = new ByteBuffer(session_image_size);
    if (!imgStream) // don't leak memory
        imgStream = new ByteBufferStream(*imgBuffer);

    if (device->devInfo.hdwRunState == HDW_STATE_APP) {
        rebootToISB();
        fn.mark("Booting to ISBootloader.");
        SLEEP_MS(100);
        return fwUpdate::INITIALIZING;
    }

    if (device->devInfo.hdwRunState == HDW_STATE_BOOTLOADER) {
        if (fetch_device_info_and_signature() == IS_OP_OK) { // this call will validate the ISbootloader version and populate m_isb_props necessary for a successful update.
            fn.mark("Booted to ISBootloader & validated.");
            return fwUpdate::READY;
        }
    }

    return fwUpdate::ERR_INVALID_TARGET;
}

// writes the indicated block of data (of len bytes) to the target and device-specific image slot, and with the specified offset
fwUpdate::update_status_e  ISBFirmwareUpdater::fwUpdate_writeImageChunk(fwUpdate::target_t target_id, int slot_id, int offset, int len, uint8_t *data) {
    imgBuffer->insert(offset, data, len);
    return fwUpdate::IN_PROGRESS;
}

// this marks the finish of the upgrade, that all image bytes have been received, the md5 sum passed, the device can complete the requested upgrade, and perform any device-specific finalization
fwUpdate::update_status_e  ISBFirmwareUpdater::fwUpdate_finishUpdate(fwUpdate::target_t target_id, int slot_id, int flags) {

    // First: confirm our image has the correct checksum

    // Second: confirm our image is a valid ISbootloader signature/image

    // Sixth: cleanup, and return FINISHED
    if (updateState <= 4) {
        return fwUpdate::FINALIZING;
    }

    return fwUpdate::FINISHED;
    // return fwUpdate::ERR_INVALID_SESSION;
}


// called internally to transmit data to back to the host
bool ISBFirmwareUpdater::fwUpdate_writeToWire(fwUpdate::target_t target, uint8_t* buffer, int buff_len) {
    while (buff_len--)
        toHost.push_back(*buffer++);

    return true;
}

is_operation_result ISBFirmwareUpdater::fetch_device_info_and_signature(eImageSignature* out_signature)
{
    m_isb_props.isValid = false;
    if (!portIsValid(device->port))
        return IS_OP_ERROR;

    // Go through ISDevice::connect() rather than a bare portOpen(): on an asynchronous transport (TCP)
    // portOpen() reports PORT_ERROR__NONE while the connect handshake is still in flight and leaves
    // PORT_FLAG__OPENED clear, so a single unpolled call leaves the port "opened" but not actually open.
    // Everything below then fails silently -- queryDeviceInfoISbl() returns false at its own
    // !portIsOpened() guard without even sending the query. connect() polls until the port really is
    // open, and already no-ops when the port is valid and open; revalidate=false so it will not clear
    // the devInfo we still need here.
    device->connect();

    if (portType(device->port) & PORT_TYPE__COMM) {
        COMM_PORT(device->port)->flags |= COMM_PORT_FLAG__EXPLICIT_READ;
    }

    if (device->matchesHdwId(IS_HARDWARE_IMX_5_0)) m_isb_props.processor = IS_PROCESSOR_STM32L4;
    else if (device->matchesHdwId(IS_HARDWARE_GPX_1_0)) m_isb_props.processor = IS_PROCESSOR_STM32U5;
    else if (device->matchesHdwId(IS_HARDWARE_IMX_6_0)) m_isb_props.processor = IS_PROCESSOR_STM32U5;
    else if (device->matchesHdwId(IS_HARDWARE_UINS_3_2)) m_isb_props.processor = IS_PROCESSOR_SAMx70;
    else if (device->matchesHdwId(IS_HARDWARE_EVB_2_0)) m_isb_props.processor = IS_PROCESSOR_SAMx70;
    else m_isb_props.processor = IS_PROCESSOR_UNKNOWN;

    if (device->devInfo.hdwRunState != HDW_STATE_BOOTLOADER)
        return IS_OP_ERROR; // there is nothing more we can do if we're not talking to the bootloader

    // The app offset below is selected from the ISbl MAJOR version, so it has to come from the
    // bootloader itself. devInfo can be populated entirely from a discovery hint without the device
    // ever being probed -- RelayPortFactory seeds hdwRunState/serialNumber/hardwareType and synthesizes
    // protocolVer, which is enough to satisfy ISDevice::hasDeviceInfo() and let validation be skipped --
    // and a hint carries no parsable ISbl version ("ISbl.v6j **BOOTLOADER**" yields 0). Left unchecked
    // that lands in the else below and aborts recovery with ERR_INVALID_TARGET, so a device sitting in
    // the bootloader could never be reflashed automatically. Ask the bootloader directly when the major
    // looks unset; unlike validate() this does not clear devInfo if the probe fails.
    if (device->devInfo.firmwareVer[0] == 0) {
        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_INFO, "(ISB) no ISbl version in devInfo (likely hint-seeded); querying the bootloader directly.");
        device->queryDeviceInfoISbl(1000);
    }

    // Determine app offset based on version
    if (device->devInfo.firmwareVer[0] == 1) {
        m_isb_props.app_offset = 8192;
    } else if (device->devInfo.firmwareVer[0] >= 2 && device->devInfo.firmwareVer[0] <= 5) {
        m_isb_props.app_offset = 16384;
    } else if (device->devInfo.firmwareVer[0] >= 6) {
        m_isb_props.app_offset = 24576;
    } else {
        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_ERROR, "(ISB) fetch_device_info_and_signature invalid m_isb_major: %d", device->devInfo.firmwareVer[0]);
        return IS_OP_ERROR;
    }

#if PLATFORM_IS_WINDOWS
    m_isb_props.verify_size = 125;
#else
    m_isb_props.verify_size = MAX_VERIFY_CHUNK_SIZE;
#endif

    // Determine valid image signatures
    uint32_t valid_signatures = IS_IMAGE_SIGN_IMX_5p0;

    if (device->devInfo.firmwareVer[0] >= 6) {
        if (m_isb_props.processor == IS_PROCESSOR_SAMx70) {
            valid_signatures |= m_isb_props.is_evb ? IS_IMAGE_SIGN_EVB_2_24K : IS_IMAGE_SIGN_UINS_3_24K;
            if (m_isb_props.rom_available)
                valid_signatures |= IS_IMAGE_SIGN_ISB_SAMx70_16K | IS_IMAGE_SIGN_ISB_SAMx70_24K;
        } else if (m_isb_props.processor == IS_PROCESSOR_STM32L4) {
            valid_signatures |= IS_IMAGE_SIGN_IMX_5p0;
            if (m_isb_props.rom_available)
                valid_signatures |= IS_IMAGE_SIGN_ISB_STM32L4;
        }
    } else {
        valid_signatures |= IS_IMAGE_SIGN_EVB_2_16K | IS_IMAGE_SIGN_UINS_3_16K;
        if (m_isb_props.rom_available)
            valid_signatures |= IS_IMAGE_SIGN_ISB_SAMx70_16K | IS_IMAGE_SIGN_ISB_SAMx70_24K;
    }

    if (valid_signatures == 0) {
        fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) fetch_device_info_and_signature no valid signature.");
    }

    if (out_signature)
        *out_signature = static_cast<eImageSignature>(valid_signatures);
    m_isb_props.isValid = true;
    return IS_OP_OK;
}


/**
 * Instructs the Firmware to reset into the ROM DFU bootloader. This will generally
 * reinitialize the device, forcing a drop of the serial connection. If this device
 * is connected via USB, the device will likely enumerate as a USB DFU device, and
 * will not appear as a regular CDC/Uart serial port.
 * @return true on success, otherwise false
 */
bool ISBFirmwareUpdater::rebootToRomDfu()
{
    fwUpdate_sendProgress(IS_LOG_LEVEL_INFO, "(ISB) Rebooting to Bootloader (ROM-DFU)...");

    if (device->devInfo.hdwRunState == HDW_STATE_APP) {
        // In case we are in program mode, try and send the commands to go into bootloader mode
        for (size_t loop = 0; loop < 10; loop++) {
            if (!portWriteAscii(device->port, "STPB", 4)) break;     // If the write fails, assume the device is now in bootloader mode.
            if (!portWriteAscii(device->port, "BLEN", 4)) break;
            uint8_t c = 0;
            if (portReadCharTimeout(device->port, &c, 13) == 1) {
                if (c == '$') {
                    // done, we got into bootloader mode
                    return true;
                }
            }
            else portFlush(device->port);
        }
    } else if (device->devInfo.hdwRunState == HDW_STATE_BOOTLOADER) {
        if (portWrite(device->port, (unsigned char*)":020000040700F3", 15) == 15)
            return true;
        if (portWrite(device->port, (unsigned char*)":020000040500F5", 15) == 15)
            return true;
    }

    // we never received a valid response.  We are in an unknown state.
    return false;
}

/**
 * Instructs the Firmware to reset into the ISbootloader. The device will reinitialize
 * the serial port, forcing a drop of the serial connection. If this device is connected
 * via USB, the USB port may get re-enumerated by the oS and assigned a new port.
 * @return true on success, otherwise false
 *
 * Note that this function may regularly return false, despite executing correctly, since
 * particularly in the USB-CDC case, the device may become unreachable before it can get
 * a confirmation that the device reset into Bootloader, before the port was lost.
 *
 * TODO: It may make some sense for this function to perform the discovery check to
 *   relocate the device, and to confirm that its in ISB mode, before returning.
 *   Currently, this is handled by the fwUpdate_step() function as part of INITIALIZING
 */
bool ISBFirmwareUpdater::rebootToISB()
{
    fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_INFO, "Resetting %s into Bootloader (ISbl)...", device->getIdAsString().c_str());

    if (device->devInfo.hdwRunState == HDW_STATE_BOOTLOADER) {
        // we're already in the bootloader, so just issue a reset to the bootloader (we should stay in bootloader)  TODO - Should we issue a reset, if we're already where we want to be??
        if (device->SendRaw(":020000040500F5", 15) == 15)
            return true;
    } else if (device->devInfo.hdwRunState == HDW_STATE_APP) {
        // In case we are in program mode, try and send the commands to go into bootloader mode.
        //
        // SendNmea() and SetSysCmd() both return 0 on success and -1 on failure: SendNmea() returns the
        // value of SendRaw(), which comManagerSendRaw() normalizes to that convention rather than a byte
        // count. Both are tested against 0. The SYS_CMD is the fallback for an NMEA write the port would
        // not take.
        //
        // A failed write is ambiguous rather than fatal: on USB-CDC the device can drop the port as it
        // reboots, so a write failing is one of the normal ways for this to have worked. Proceed either
        // way, but record which command the port accepted.
        bool nmeaSent = false, sysCmdSent = false;
        for (size_t loop = 0; loop < 3; loop++) {
            nmeaSent = (device->SendNmea("STPB") == 0) && (device->SendNmea("BLEN") == 0);
            if (nmeaSent)
                break;

            SLEEP_MS(10);
            sysCmdSent = (device->SetSysCmd(SYS_CMD_ENABLE_BOOTLOADER_AND_RESET) == 0);
            if (sysCmdSent)
                break;
        }

        if (!nmeaSent && !sysCmdSent) {
            // Not proof of failure (see above), but the only case in which nothing we sent was
            // accepted -- worth saying out loud when a device then never appears in ISbl.
            log_debug(IS_LOG_FWUPDATE, "(ISB) No reset-to-ISbl command was accepted by the port for %s; proceeding anyway, since a port dropped by a rebooting device looks the same.",
                      device->getIdAsString().c_str());
        }

        last_reboot = current_timeMs();
        if (isblPhaseStartMs == 0)
            isblPhaseStartMs = last_reboot;    // first attempt of this phase -- the clock the phase is bounded by
        nextStepMs = last_reboot + 2000;   // Give a chance to reboot - don't attempt to process this device again for another 2 seconds.
        device->disconnect(true);  // close AND invalidate the port; this port will have to be rediscovered to be used again.
        log_debug(IS_LOG_FWUPDATE, "Disconnecting after reboot; Waiting 2 seconds for device to return.");
        // portManager.releasePort(device->port);  //
        // SLEEP_MS(50);
        // portManager.discoverPorts(); // if we are a USB connection, and do a force a quick discoverPorts() to discover if our USB port was lost.
    } else {
        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_WARN, "(ISB) Unable to reset device to ISbl because the current device state is unknown (%d).", device->devInfo.hdwRunState);
        return false;
    }

    // we never received a valid response.  We are in an unknown state.
    device->devInfo.hdwRunState = HDW_STATE_UNKNOWN;
    device->clearDevInfoConfirmed();    // whatever devInfo held described the device before this reset
    return false;
}

/**
 * Instructs the ISBootloader to boot back into APP mode. This effectively
 * sets the ISB boot flag, and then causes the bootloader to load and jump
 * to the application space. By default, this call will close the serial
 * port connection to the device once completed.
 * @param keepPortOpen if true, the port will remain open after the command is issued.
 * @return true if successful, otherwise false
 */
bool ISBFirmwareUpdater::rebootToAPP(bool keepPortOpen) {
    if (!device || !portIsOpened(device->port) || device->devInfo.hdwRunState != HDW_STATE_BOOTLOADER)
        return false;

    fwUpdate_sendProgress(IS_LOG_LEVEL_INFO, "(ISB) Rebooting to APP mode...");

    // Send the "reboot to program mode" command and the device should restart in program mode
    // However, depending on the port type, this may or may not result in the port/device connection being lost
    // We'll just send the "Boot Up" command a time or 3 - if the portWrite() fails, we'll assume we succeeded,
    // otherwise, send a few extra times for good measure, and then assume we succeeded -- either way, success!
    int retry = 0;
    do {
        int writeCnt = portWrite(device->port, (unsigned char *) ":020000040300F7\r\n", 17);
        if (writeCnt == 17) {
            fwUpdate_sendProgress(IS_LOG_LEVEL_DEBUG, "(ISB) Sent 'BOOT UP' command.");
        } else {
            // if we didn't send the entire string, we probably lost the connection - probably because it rebooted.
            if (!retry)     // if retry == 0 the we failed on the first attempt - this isn't so good, so let's notify someone.
                fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_WARN, "(ISB) Failed to send 'JUMP-TO-APP' command to port: %s [%d]", portName(device->port), writeCnt);
            break;
        }
        SLEEP_MS(10);
    } while (++retry < 3);

    device->devInfo.hdwRunState = HDW_STATE_UNKNOWN;    // clear this so we don't get confused about the state of the device.
    if ((portType(device->port) & PORT_TYPE__COMM) == PORT_TYPE__COMM) {
        // ISbl can put a port in EXPLICIT READ mode; we need to clear that flag
        COMM_PORT(device->port)->flags &= ~COMM_PORT_FLAG__EXPLICIT_READ;
    }

    if (portIsOpened(device->port)) {
        if (!keepPortOpen) {
            fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_DEBUG, "(ISB) Disconnecting device: %s", device->getIdAsString().c_str());
            device->disconnect(true);
            nextStepMs = current_timeMs() + 2000;   // Sometimes we can be a little aggressive after a breakup - let's take a hot minute before we try and reconnect
            log_debug(IS_LOG_FWUPDATE, "Disconnecting after reboot; Waiting 2 seconds for device to return.");
        } else {
            portFlush(device->port);
        }
    }

    return true;    // since with a UART port, we won't actually know if the device boots to APP, so we just return true
}


/**
 * Helper function which generates/appends a Intel HEX format checksum to the end of an buffer
 * This is actually a really strange function and is probably ripe with issues; or maybe I just
 * don't understand its brilliance.  In any case, take what you see here with a dash of salt.
 *
 * @param checkSum a starting checksum "seed" (this would also be the result of a previous call which was not the final call).
 * @param ptr a pointer to the data buffer
 * @param start an offset into the data buffer from which to start calculating the checksum
 * @param end an offset into the data buffer, specifying when to stop calculating the checksum
 * @param checkSumPosition an offset into the data buffer (usually the very end), where the resulting checksum will be set
 * @param finalCheckSum a bool indicating if this is the final checksum() call to be made on this buffer
 * @return
 */
int ISBFirmwareUpdater::checksum(int checkSum, uint8_t* ptr, int start, int end, int checkSumPosition, int finalCheckSum)
{
    uint8_t c1, c2;
    uint8_t* currentPtr = (uint8_t*)(ptr + start);
    uint8_t* endPtr = (uint8_t*)(ptr + end - 1);
    uint8_t b;

    while (currentPtr < endPtr)
    {
        c1 = *(currentPtr++) | 0x20;
        c1 = (c1 <= '9' ? c1 + 0xD0 : c1 + 0xA9);
        c2 = *(currentPtr++) | 0x20;
        c2 = (c2 <= '9' ? c2 + 0xD0 : c2 + 0xA9);
        b = (c1 << 4) | c2;
        checkSum += b;
    }

    if (finalCheckSum) checkSum = (uint8_t)(~checkSum + 1);
    if (checkSumPosition != 0) SNPRINTF((char*)(ptr + checkSumPosition), 3, "%.2X", checkSum);

    return checkSum;
}

bool ISBFirmwareUpdater::sendCmd(const std::string& cmd, int chksumPos) {
    if (!device || !device->port)
        return false;

    unsigned char cmdBuffer[36];
    memset(cmdBuffer, 0, sizeof(cmdBuffer));

    if (chksumPos == -1) chksumPos = cmd.length() - 2;
    memcpy(cmdBuffer, cmd.c_str(), cmd.length());
    checksum(0, cmdBuffer, 1, chksumPos, chksumPos, 1);
    return (portWrite(device->port, cmdBuffer, cmd.length()) >= 0);
}

/**
 * Helper functions which waits for a particular acknowledgement response from the remote device, and generates periodic status
 * reports while it waits.  This function calculates (and returns via 'progress') a percentage progress as an indication of
 * time elapsed between elapsed and maxTimeout. The implementation for progress is non-linear (exponential).
 * @param ackStr the string to look for, which indicates an acknowledgement
 * @param progressMsg a message to report when sending periodic status updates
 * @param maxTimeout the maximum number of milliseconds to wait for the acknowledgement
 * @param elapsedTime the number of milliseconds that have elapsed since submitting the operation that is waiting for the acknowledgement
 * @param progress  a calculated percentage (0-1.0) indicating a "progress" toward a timeout occurring
 * @return true if the acknowledgement has been received, otherwise false
 */
bool ISBFirmwareUpdater::waitForAck(const std::string& ackStr, const std::string& progressMsg, uint32_t maxTimeout, uint32_t& elapsedTime, float& progress) {
    if (!device || !device->isConnected())
        return false;

    int count = portRead(device->port, rxWorkBufPtr, ackStr.length());
    if (count > 0) {
        rxWorkBufPtr += count;
    }

    // Update progress and send periodic reports regardless of whether data was received.
    // portRead() returns -1 (EAGAIN/EWOULDBLOCK) on non-blocking TCP sockets when no data
    // is available — this is expected during long operations like flash erase, and should
    // not prevent progress reporting.
    progress = (float)(1.0 - std::pow((double)(maxTimeout - elapsedTime) / (double)maxTimeout, 4));
    if ((progress_interval > 0) && (nextProgressReport < current_timeMs())) {
        nextProgressReport = current_timeMs() + progress_interval;
        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_INFO, progressMsg.c_str());
    }

    // This loop here looks for our 'ack' string in the rxWorkBuf (a queue), which gets appended
    // to with any received data. Any data which is not our ack string gets pulled from the start
    // of the buffer.  As soon as our ack string is found anywhere in the work buffer, we will
    // denote our progress at 100%, and return true.
    while ((rxWorkBufPtr - rxWorkBuf) >= (int)ackStr.length()) {
        if (memcmp(rxWorkBuf, ackStr.c_str(), ackStr.length()) == 0) {
            // Consume only the acknowledgement. Bytes behind it belong to the next reply, which a pipelined
            // write window can already have in flight.
            const size_t remaining = (size_t)(rxWorkBufPtr - rxWorkBuf) - ackStr.length();
            memmove(rxWorkBuf, rxWorkBuf + ackStr.length(), remaining);
            rxWorkBufPtr = rxWorkBuf + remaining;
            memset(rxWorkBufPtr, 0, sizeof(rxWorkBuf) - remaining);
            progress = 1.0f;
            elapsedTime = 0;
            return true;
        }
        rxWorkBufPtr--;
        memmove(rxWorkBuf, rxWorkBuf+1, (size_t)(rxWorkBufPtr - rxWorkBuf));
        *rxWorkBufPtr = 0;
    }

    // If we're here, then we're still waiting to receive our ack string.
    return false;
}

/**
 * Discards received bytes until the port has been silent for a given period, so that the next command's acknowledgement
 * cannot be confused with a reply to an earlier command.
 *
 * The bootloader acknowledges every command with the same ".\r\n", so an acknowledgement cannot be matched to the
 * command it answers by content. A command that was re-sent because its reply was late produces one reply per send, and
 * the surplus replies reach the host after the exchange that caused them has completed. Left in the receive stream, a
 * surplus reply is accepted as the acknowledgement of the next command, which leaves every following acknowledgement
 * one command early. The period must exceed the longest round trip the link can show.
 *
 * This function does not block: it reads what is available, and reports whether the quiet period has elapsed. It is
 * called repeatedly until it returns true, and then re-arms itself for the next use.
 * @param quietMs the length of time (ms) the port must show no received data
 * @return true if the port has been silent for quietMs and the acknowledgement work buffer has been cleared, otherwise
 *   false (call again)
 */
bool ISBFirmwareUpdater::drainUntilQuiet(uint32_t quietMs) {
    if (!device || !device->port)
        return true;        // nothing can be received, so nothing can be stale

    const uint32_t now = current_timeMs();
    if (quietSinceMs == 0)
        quietSinceMs = now;

    uint8_t scratch[64];
    while (portRead(device->port, scratch, sizeof(scratch)) > 0)
        quietSinceMs = now;

    if ((now - quietSinceMs) < quietMs)
        return false;

    rxWorkBufPtr = rxWorkBuf;
    memset(rxWorkBuf, 0, sizeof(rxWorkBuf));
    quietSinceMs = 0;
    return true;
}

/**
 * Performs an incremental ERASE operation in a non-blocking fashion.  This function is intended to be
 * called multiple times, until it indicates that the operation has been completed.
 * @param timeout the maximum number of milliseconds to wait for each acknowledgement
 * @return the erase state reached; ERASE_DONE indicates that the operation has finished, any other
 *   value that it is still in progress.
 */
ISBFirmwareUpdater::eraseState_t ISBFirmwareUpdater::eraseFlash_step(uint32_t timeout) {
    static const std::string SET_LOCATION = ":03000006030000F4CC";
    static const std::string ERASE_FLASH = ":0200000400FFFBCC";

    float setLocProgress = 0.0f;  // use this instead of eraseProgress in ERASE_INITIALIZE, so it doesn't 'glitch' our progress
    switch (eraseState) {
        default:
            eraseElapsed = 0;
            eraseStartedMs = 0;
            quietSinceMs = 0;
            eraseState = ERASE_INITIALIZE;
            // fallthrough - any other state should reset back to the init state
        case ERASE_INITIALIZE:
            // load erase location
            if (eraseStartedMs == 0) {
                if (!drainUntilQuiet(ISB_ERASE_QUIET_MS))
                    break;      // replies to earlier commands may still be in flight; keep discarding them
                fwUpdate_sendProgress(IS_LOG_LEVEL_DEBUG, "Initializing flash erase: " + SET_LOCATION);
                if (sendCmd(SET_LOCATION))
                    eraseStartedMs = current_timeMs();
                SLEEP_MS(10); // give a moment for the device to respond to the command (but not too long).
            }

            eraseElapsed = current_timeMs() - eraseStartedMs;
            if (!waitForAck(".\r\n", "Erasing flash", timeout, eraseElapsed, setLocProgress)) {
                if (eraseElapsed > timeout) {
                    fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "Error while erasing flash (timeout after set_location)");
                    session_status = fwUpdate::ERR_FLASH_WRITE_FAILURE;
                    eraseState = ERASE_TIMEOUT;
                    return eraseState;
                }
            } else {
                eraseStartedMs = 0;
                eraseState = ERASE;
            }
            break;
        case ERASE:
            // load erase location
            if (eraseStartedMs == 0) {
                fwUpdate_sendProgress(IS_LOG_LEVEL_DEBUG, "Initiating flash erase: " + ERASE_FLASH);
                if (sendCmd(ERASE_FLASH))
                    eraseStartedMs = current_timeMs();
                SLEEP_MS(10); // give a moment for the device to respond to the command (but not too long).
            }

            eraseElapsed = current_timeMs() - eraseStartedMs;
            if (!waitForAck(".\r\n", "Erasing flash", timeout, eraseElapsed, eraseProgress)) {
                if (eraseElapsed > timeout) {
                    fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "Error while erasing flash (timeout after erase_flash)");
                    session_status = fwUpdate::ERR_FLASH_WRITE_FAILURE;
                    eraseState = ERASE_TIMEOUT;
                }
            } else {
                eraseState = ERASE_FINALIZE;
                rxWorkBufPtr = rxWorkBuf;
            }
            break;
        case ERASE_FINALIZE:
            eraseState = ERASE_DONE;
            break;
        case ERASE_DONE:
            fwUpdate_sendProgress(IS_LOG_LEVEL_DEBUG, "Flash erase complete.");
            eraseProgress = 1.0f;
            break;
    }
    return eraseState;
}

is_operation_result ISBFirmwareUpdater::select_page(int page)
{
    if (drainPendingPageWrite() != IS_OP_OK)
        return IS_OP_ERROR;     // an outstanding pipelined write must be settled before a blocking exchange

    // Atmel select page command (0x06) is 4 bytes and the data is always 0301xxxx where xxxx is a 16 bit page number in hex
    unsigned char changePage[24];

    // Change page
    fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_DEBUG, "Selecting flash page %d.", page);
    SNPRINTF((char*)changePage, 24, ":040000060301%04XCC", page);
    checksum(0, changePage, 1, 17, 17, 1);

    // this is an operation we can retry if needed...
    for (int retry = 3; retry > 0; retry--) {
        if (portWriteAndWaitForTimeout(device->port, changePage, 19, (unsigned char *) ".\r\n", 3, BOOTLOADER_TIMEOUT_DEFAULT) != 0) {
            return IS_OP_OK;
        }
        portFlush(device->port);
        SLEEP_MS(15);
    }

    fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "Failed to select page");
    return IS_OP_ERROR;
}

is_operation_result ISBFirmwareUpdater::begin_program_for_current_page(int startOffset, int endOffset)
{
    if (drainPendingPageWrite() != IS_OP_OK)
        return IS_OP_ERROR;     // an outstanding pipelined write must be settled before a blocking exchange

    // Atmel begin program command is 0x01, different from standard intel hex where command 0x01 is end of file
    // After the 0x01 is a 00 which means begin writing program
    // The begin program command uses the current page and specifies two 16 bit addresses that specify where in the current page
    // the program code will be written
    unsigned char programPage[24];

    // Select offset
    fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_DEBUG, "Setting \"Begin Program\" for current flash page (%d, %04X >= %04X).", currentPage, startOffset, endOffset);
    SNPRINTF((char*)programPage, 24, ":0500000100%04X%04XCC", startOffset, endOffset);
    checksum(0, programPage, 1, 19, 19, 1);
    if (portWriteAndWaitForTimeout(device->port, programPage, 21, (unsigned char*)".\r\n", 3, BOOTLOADER_TIMEOUT_DEFAULT) == 0)
    {
        fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Failed to start programming page");
        return IS_OP_ERROR;
    }

    return IS_OP_OK;
}

int ISBFirmwareUpdater::is_isb_read_line(ByteBufferStream& byteStream, char line[HEX_BUFFER_SIZE])
{
    char c;
    char* currentPtr = line;
    char* endPtr = currentPtr + 1023;

    while (currentPtr != endPtr)
    {
        // read one char
        c = (char)byteStream.get();
        if (c == '\r') continue;                        // eat '\r' chars
        else if (c == '\n' || c == (char)EOF) break;    // newline char, we have a line
        *currentPtr++ = c;
    }

    *currentPtr = '\0';

    // TODO: Figure out why ARM64 bootloader hits this...
    if (currentPtr - line == 1023)
    {
        return 0;
    }
    return (int)(currentPtr - line);
}

/** Characters in a record header: ':', byte count (2), offset (4), record type (2). */
#define ISB_RECORD_HEADER_CHARS   9
/** Maximum hex characters of data in one record (255 bytes). */
#define ISB_RECORD_MAX_DATA_CHARS 510
/** Characters in a record checksum. */
#define ISB_RECORD_CHECKSUM_CHARS 2

/**
 * Formats and sends a single record (upto 255 bytes, or 510 characters) of HEX data to the
 * receiving device on the current page, and waits for confirmation back that the data was
 * successfully received.
 * @param hexData the hex data (a string of hexadecimal digits)
 * @param byteCount the number of binary bytes the hexData string represents (should be strlen(hexData) / 2)
 * @param pipelined if true, the write is issued without waiting for its acknowledgement
 * @return is_operation_result IS_OP_OK if no error, otherwise IS_OP_ERROR
 */
is_operation_result ISBFirmwareUpdater::upload_hex_page(unsigned char* hexData, uint8_t byteCount, bool pipelined)
{
    if (byteCount == 0)
    {
        return IS_OP_OK;
    }

    const bool issueAhead = pipelined && ISB_PIPELINED_PAGE_WRITES;
    if (!issueAhead) {
        // A blocking exchange would otherwise consume a pending write's acknowledgement rather than its own.
        if (drainPendingPageWrite() != IS_OP_OK)
            return IS_OP_ERROR;
    } else {
        // Make room in the window of unacknowledged writes.
        while (pendingCount >= writeWindow) {
            is_operation_result r = reapPendingPageWrite();
            if (r == IS_OP_ERROR)
                return IS_OP_ERROR;
            if (r == IS_OP_RETRY)
                SLEEP_US(200);
        }
    }

    // The header is built from the offset after every write already issued, which is ahead of the committed
    // currentOffset while acknowledgements are outstanding.
    const int writeOffset = nextWriteOffset();

    // The header, hex data and checksum are assembled into one buffer and sent with a single write, so
    // a stream transport such as TCP carries the record as one burst rather than three small segments
    // that each wait on the peer's acknowledgement of the previous one.
    unsigned char record[ISB_RECORD_HEADER_CHARS + ISB_RECORD_MAX_DATA_CHARS + ISB_RECORD_CHECKSUM_CHARS + 1];

    // create a program request with just the hex characters that will fit on this page
    SNPRINTF((char*)record, ISB_RECORD_HEADER_CHARS + 1, ":%02X%04X00", byteCount, writeOffset);

    // add the previously written chars to the checksum
    int checkSum = checksum(0, record, 1, ISB_RECORD_HEADER_CHARS, 0, 0);

    // append all of the hex chars
    int charsForThisPage = byteCount * 2;
    memcpy(record + ISB_RECORD_HEADER_CHARS, hexData, charsForThisPage);

    int newVerifyChecksum = pendingCount ? issueVerifyCheckSum : verifyCheckSum;

    // calculate verification checksum for this data
    for (int i = 0; i < charsForThisPage; i++)
    {
        newVerifyChecksum = ((newVerifyChecksum << 5) + newVerifyChecksum) + hexData[i];
    }

    checkSum = checksum(checkSum, hexData, 0, charsForThisPage, 0, 1);
    unsigned char* checkSumHex = record + ISB_RECORD_HEADER_CHARS + charsForThisPage;
    SNPRINTF((char*)checkSumHex, ISB_RECORD_CHECKSUM_CHARS + 1, "%02X", checkSum);
    const int recordLength = ISB_RECORD_HEADER_CHARS + charsForThisPage + ISB_RECORD_CHECKSUM_CHARS;

    if (pipelined && ISB_PIPELINED_PAGE_WRITES) {
        // Issue the write and return WITHOUT waiting. reapPendingPageWrite() collects the ack at the top
        // of the next step, so the round-trip overlaps whatever the step loop does in between, including issuing further
        // writes up to the window depth.
        //
        // The commit is deferred with it: currentOffset only advances once the device has accepted a write,
        // while issueOffset tracks where the next header is built from.
        if (portWrite(device->port, record, recordLength) != recordLength) {
            fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Error in upload_hex_page(): Failed to write record to device");
            return IS_OP_ERROR;
        }

        pendingPageWrite_t& pw = pendingWrites[(pendingHead + pendingCount) % ISB_WRITE_WINDOW_MAX];
        pw.active         = true;
        pw.seq            = ++pageWriteSeq;
        pw.page           = currentPage;
        pw.offset         = writeOffset;
        pw.byteCount      = byteCount;
        pw.verifyCheckSum = newVerifyChecksum;
        pw.deadline       = current_timeMs() + BOOTLOADER_TIMEOUT_DEFAULT;
        pw.elapsed        = 0;
        pendingCount++;
        issueOffset         = writeOffset + byteCount;
        issueVerifyCheckSum = newVerifyChecksum;
        return IS_OP_OK;
    }

    if (!portWriteAndWaitForTimeout(device->port, record, recordLength, (unsigned char *) ".\r\n", 3, BOOTLOADER_TIMEOUT_DEFAULT)) {
        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_ERROR,
                                       "(ISB) Error in upload_hex_page(): Failed to write record to device (page %d, offset 0x%04X, %u bytes)",
                                       currentPage, currentOffset, byteCount);
        return IS_OP_ERROR;
    }

    totalBytes += byteCount;
    currentOffset += byteCount;
    verifyCheckSum = newVerifyChecksum;

    return IS_OP_OK;
}

/**
 * Waits until every unacknowledged page write has been acknowledged and committed.
 *
 * Repeatedly reaps the oldest pending write, yielding briefly while its acknowledgement has not arrived, so the
 * window is empty on return and the committed offset and verify checksum are current.
 * @return IS_OP_OK when no write remains pending, or IS_OP_ERROR if a pending write timed out
 */
is_operation_result ISBFirmwareUpdater::drainPendingPageWrite()
{
    while (pendingCount > 0) {
        is_operation_result r = reapPendingPageWrite();
        if (r == IS_OP_ERROR) return IS_OP_ERROR;
        if (r == IS_OP_RETRY) SLEEP_US(200);
    }
    return IS_OP_OK;
}

/**
 * Collects the acknowledgement of the oldest pending page write, if it has arrived.
 *
 * On an acknowledgement the write is committed (byte count, offset and verify checksum) and removed from the
 * window. If its deadline passes first, the write is reported with its retained context and the window is reset.
 * @return IS_OP_OK if nothing was pending or the oldest write was acknowledged, IS_OP_RETRY if it is still
 *   outstanding, or IS_OP_ERROR if it timed out
 */
is_operation_result ISBFirmwareUpdater::reapPendingPageWrite()
{
    if (pendingCount == 0)
        return IS_OP_OK;

    pendingPageWrite_t& pw = pendingWrites[pendingHead];
    float ackProgress = 0.0f;
    if (waitForAck(".\r\n", "Writing Flash", BOOTLOADER_TIMEOUT_DEFAULT, pw.elapsed, ackProgress)) {
        totalBytes    += pw.byteCount;
        currentOffset  = pw.offset + pw.byteCount;
        verifyCheckSum = pw.verifyCheckSum;
        pw.active = false;
        pendingHead = (pendingHead + 1) % ISB_WRITE_WINDOW_MAX;
        pendingCount--;
        return IS_OP_OK;
    }

    if (current_timeMs() >= pw.deadline) {
        // Report the write that actually failed. It left the stack long before its outcome was known, so
        // without the retained context this could only be blamed on wherever the stream had moved on to.
        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_ERROR,
                                       "(ISB) No ack for page write #%u (page %d, offset 0x%04X, %u bytes) within %u ms.",
                                       pw.seq, pw.page, pw.offset,
                                       (unsigned)pw.byteCount, (unsigned)BOOTLOADER_TIMEOUT_DEFAULT);
        resetPendingPageWrites();
        return IS_OP_ERROR;
    }

    return IS_OP_RETRY;     // not in yet -- yield this rotation and check again next step
}

/**
 * Discards the record of every unacknowledged page write and selects the window depth for the link.
 *
 * The window is deeper than one only on TCP links, whose round-trip time dominates a write; see
 * ISB_WRITE_WINDOW_TCP for the receive-buffer limit that bounds it.
 */
void ISBFirmwareUpdater::resetPendingPageWrites()
{
    for (auto& pw : pendingWrites)
        pw = pendingPageWrite_t();
    pendingHead = 0;
    pendingCount = 0;
    writeWindow = (device && device->port && portClass(device->port) == PORT_TYPE__TCP) ? ISB_WRITE_WINDOW_TCP : 1;
}

/**
 * Sends a run of hex characters to the device as page-write records, splitting it at the end of the current page.
 *
 * A run that crosses the page boundary writes the part that fits as a blocking exchange, then issues the remainder
 * through the pipelined path, since nothing after the final write depends on its commit landing before return.
 * @param hexData the hex characters of the payload
 * @param charCount the number of hex characters in hexData (two per byte), at most MAX_SEND_COUNT
 * @param dataSent set to true if at least one record was written or issued
 * @return IS_OP_OK on success, IS_OP_ERROR if charCount is too large, the page split is invalid, or a write fails
 */
is_operation_result ISBFirmwareUpdater::upload_hex(unsigned char* hexData, uint16_t charCount, bool& dataSent)
{
    dataSent = false;
    if (charCount > MAX_SEND_COUNT)
    {
        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_ERROR, "(ISB) Error in upload_hex(): charCount (%d) exceeded MAX_SEND_COUNT (%d).", charCount, MAX_SEND_COUNT);
        return IS_OP_ERROR;
    }
    else if (charCount == 0)
    {
        return IS_OP_OK;
    }

    int byteCount = charCount / 2;

    // check if we will overrun the current page
    const int startOffset = nextWriteOffset();
    if (startOffset + byteCount > FLASH_PAGE_SIZE)
    {
        int pageByteCount = FLASH_PAGE_SIZE - startOffset;
        if ((pageByteCount < 0) || (pageByteCount > 255) || (upload_hex_page(hexData, pageByteCount) != IS_OP_OK))
        {
            fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_ERROR, "(ISB) Error in upload_hex(): pageByteCount (%d) invalid or upload overruns current page.", pageByteCount);
            return IS_OP_ERROR;
        }

        hexData += (pageByteCount * 2);
        charCount -= (pageByteCount * 2);
        dataSent = true;
    }

    if (charCount != 0)
    {
        // Pipelined: this is the last (usually only) page this call emits, so nothing after it depends
        // on the commit landing before we return. The page-straddling branch above must stay blocking.
        if (upload_hex_page(hexData, charCount / 2, true) != IS_OP_OK) {
            fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Error in upload_hex(): Unknown!!");
            return IS_OP_ERROR;
        }
        dataSent = true;
    }

    return IS_OP_OK;
}

is_operation_result ISBFirmwareUpdater::fill_current_page()
{
    if (drainPendingPageWrite() != IS_OP_OK)
        return IS_OP_ERROR;     // an outstanding pipelined write must be settled before a blocking exchange

    if (currentPage >= 7)
    {
        int i = 0;
        i++;
    }

    if (currentOffset < FLASH_PAGE_SIZE)
    {
        unsigned char hexData[256];
        memset(hexData, 'F', 256);

        fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_DEBUG, "Filling remainder of page %d with 0xFF (%d bytes).", currentPage, FLASH_PAGE_SIZE - currentOffset);
        while (currentOffset < FLASH_PAGE_SIZE)
        {
            if (currentPage == 7 && currentOffset >= 36480)
            {   // The last (7th) page of flash memory on the IMX-5 (STM32L4) is restricted to 36480 bytes.  We should NOT fill beyond this point on the 7th page.
                break;
            }

            int byteCount = (FLASH_PAGE_SIZE - currentOffset) * 2;
            if (byteCount > 256)
            {
                byteCount = 256;
            }
            memset(hexData, 'F', byteCount);

            if (upload_hex_page(hexData, byteCount / 2) != IS_OP_OK)
            {
                fwUpdate_sendProgress(IS_LOG_LEVEL_DEBUG, "(ISB) Failed to fill page with bytes");
                return IS_OP_ERROR;
            }
        }
    }

    return IS_OP_OK;
}

/**
 * This function processes an Intel HEX stream, line by line, and re-encodes it into a slightly more
 * compact format, by combining short, contiguous but discrete records into a single larger record,
 * before sending it over the wire to the device. This function will process as many records as it
 * can until a record is sent to the device, at which point it will return.  This function is intended
 * to be called repeatedly until the entire file is processed.
 * @param byteStream
 * @return one of IS_OP_* indicating the status of the processing of the stream.
 *    IS_OP_OK if a record was sent to the device
 *    IS_OP_CLOSED is the entire stream has been processed and there is no more data
 *    IS_OP_ERROR if an error occurred while trying to process the stream
 */
is_operation_result ISBFirmwareUpdater::process_hex_stream(ByteBufferStream& byteStream)
{
    int lineLength;
    // m_update_progress = 0.0f;
    char line[HEX_BUFFER_SIZE];
    int outputSize = 0;
    int pad;
    unsigned char tmp[5];
    int subOffset = 0, i = 0;
    bool recordSent = false;

    if (lastSubOffset < 0) {
        lastSubOffset = currentOffset;
        outputPtr = output;
    }

    while (!recordSent && (lineLength = is_isb_read_line(byteStream, line)) != 0) {

        if (lineLength > 12 && line[7] == '0' && line[8] == '0') {
            if (lineLength > HEX_BUFFER_SIZE * 4) {
                fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) hex file line length too long");
                return IS_OP_ERROR;
            }

            // we need to know the offset that this line was supposed to be stored at so we can check if offsets are skipped
            memcpy(tmp, line + 3, 4);
            tmp[4] = '\0';
            subOffset = strtol((char*)tmp, 0, 16);

            // check if we skipped an offset, the intel hex file format can do this, in which case we need to make sure
            // that the bytes that were skipped get set to something
            if (subOffset > lastSubOffset) {

                // pad with FF bytes, this is an internal implementation detail to how the device stores unused memory
                pad = (subOffset - lastSubOffset);
                if (outputPtr + pad >= outputPtrEnd) {
                    if ((currentPage != 0) || (lastSubOffset != 0)) {
                        fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) FF padding overflowed buffer");
                        return IS_OP_ERROR;
                    }

                    lastSubOffset = m_isb_props.app_offset;
                    pad = (subOffset - lastSubOffset);
                }

                while (pad-- != 0) {
                    *outputPtr++ = 'F';
                    *outputPtr++ = 'F';
                }
            }

            // skip the first 9 chars which are not data, then take everything else minus the last two chars which are a checksum
            // check for overflow
            pad = lineLength - 11;
            if (outputPtr + pad >= outputPtrEnd) {
                fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Line data overflowed output buffer");
                return IS_OP_ERROR;
            }

            for (i = 9; i < lineLength - 2; i++) {
                *outputPtr++ = line[i];
            }

            // set the end offset so we can check later for skipped offsets
            lastSubOffset = subOffset + ((lineLength - 11) / 2);
            outputSize = (int)(outputPtr - output);

            // we try to send the most allowed by this hex file format
            if (outputSize < MAX_SEND_COUNT) {
                // keep buffering
                continue; // return IS_OP_OK;
            }

            // upload this chunk
            if (upload_hex(output, _MIN(MAX_SEND_COUNT, outputSize), recordSent) != IS_OP_OK) {
                fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Error in upload chunk");
                return IS_OP_ERROR;
            }

            outputSize -= MAX_SEND_COUNT;

            if (outputSize < 0 || outputSize > HEX_BUFFER_SIZE) {
                fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Output size was too large (1)");
                return IS_OP_ERROR;
            }

            if (outputSize > 0) {
                // move the left-over data to the beginning
                memmove(output, output + MAX_SEND_COUNT, outputSize);
            }

            // reset output ptr back to the next chunk of data
            outputPtr = output + outputSize;
        } else if (strncmp(line, ":020000040", 10) == 0 && strlen(line) >= 13) {
            memcpy(tmp, line + 12, 3);      // Only support up to 10 pages currently
            tmp[1] = '\0';
            int newPage = strtol((char*)tmp, 0, 16);
            fwUpdate_sendProgressFormatted(IS_LOG_LEVEL_DEBUG, "(ISB) flash page changed (%d) in stream.", newPage);

            if (newPage == 0) {
                lastSubOffset = currentOffset = m_isb_props.app_offset;
                continue; // return IS_OP_OK;   // we've updated the page offset, let's keep going....
            }

            lastSubOffset = 0;
            outputSize = (int)(outputPtr - output);

            if (outputSize < 0 || outputSize > HEX_BUFFER_SIZE) {
                fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Output size was too large (2)");
                return IS_OP_ERROR;
            }

            // flush the remainder of data to the current page
            if (upload_hex(output, outputSize, recordSent) != IS_OP_OK) {
                fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Error in upload hex");
                return IS_OP_ERROR;
            }

            // fill remainder of the current page, the next time that bytes try to be written the page will be automatically incremented
            if (fill_current_page() != IS_OP_OK) {
                fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Error in fill page");
                return IS_OP_ERROR;
            }

            // change to the next page
            currentPage = newPage;
            currentOffset = 0;
            if (select_page(currentPage) != IS_OP_OK || begin_program_for_current_page(0, FLASH_PAGE_SIZE - 1) != IS_OP_OK) {
                fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Failed to issue select page or to start programming");
                return IS_OP_ERROR;
            }

            // set the output ptr back to the beginning, no more data is in the queue
            outputPtr = output;
        }
        else if (lineLength > 10 && line[7] == '0' && line[8] == '1')
        {   // End of last page (end of file marker)
            fwUpdate_sendProgress(IS_LOG_LEVEL_DEBUG, "(ISB) End of last page/file.");
            outputSize = (int)(outputPtr - output);

            // flush the remainder of data to the page
            if (upload_hex(output, outputSize, recordSent) != IS_OP_OK) {
                fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Error in upload hex (last)");
                return IS_OP_ERROR;
            }
            if (nextWriteOffset() != 0 && fill_current_page() != IS_OP_OK) {
                fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "(ISB) Error in fill page (last)");
                return IS_OP_ERROR;
            }

            outputPtr = output;
        }
    }

    return (lineLength == 0 ? IS_OP_CLOSED : IS_OP_OK);
}


/**
 * Scans the buffered Intel-HEX image for the highest absolute flash address that will be written.
 * See the header declaration for the full rationale. The scan seeks to the start of the buffered
 * image, reads it record-by-record, and restores the original stream position on exit so it does
 * not disturb the subsequent write pass.
 *
 * @return the exclusive top absolute flash address written by the image, or 0 if no image is buffered.
 */
uint32_t ISBFirmwareUpdater::calcFinalImageTopAddress() {
    if (!imgStream)
        return 0;

    const std::size_t savedPos = imgStream->tellg();    // preserve the write pass's read position
    imgStream->clear();
    imgStream->seekg(0);

    /** Parses n hex digits at p into an unsigned value (n <= 8). */
    auto parseHex = [](const char* p, int n) -> uint32_t {
        char tmp[9];
        memcpy(tmp, p, n);
        tmp[n] = '\0';
        return (uint32_t)strtoul(tmp, nullptr, 16);
    };

    char line[HEX_BUFFER_SIZE];
    uint32_t ela = 0;           // current Extended-Linear-Address (upper 16 bits of the flash address)
    uint32_t topAddr = 0;       // highest exclusive end address seen so far
    int lineLength;

    // Intel-HEX record: ':' LL(2) AAAA(4) TT(2) DATA(2*LL) CC(2) -- minimum valid length is 11 chars.
    while ((lineLength = is_isb_read_line(*imgStream, line)) != 0) {
        if ((lineLength < 11) || (line[0] != ':'))
            continue;

        uint32_t byteCount = parseHex(line + 1, 2);
        uint32_t offset16  = parseHex(line + 3, 4);
        uint32_t recType   = parseHex(line + 7, 2);

        if (recType == 0x04) {          // Extended Linear Address: sets the page base for following data
            ela = parseHex(line + 9, 4);
        } else if (recType == 0x00) {   // Data: contributes (ela<<16 | offset16) .. +byteCount
            uint32_t end = ((ela << 16) | offset16) + byteCount;
            if (end > topAddr)
                topAddr = end;
        }
    }

    imgStream->clear();
    imgStream->seekg(savedPos);
    return topAddr;
}

/**
 * Determines the writable APP flash window for the targeted device from its bootloader version.
 * Only IMX-5 (STM32L4) has a version-dependent window; for any other target this returns the full
 * 8-page window so the caller's bounds check is effectively a no-op.
 *
 * The IMX-5 ISbl gates page selection on a number-of-pages derived from its compiled application
 * size: v6g (and earlier) expose 7 logical pages (0..6, top 0x08070000); v6j (and later) expose 8
 * (0..7). v6h/v6i were never released, so anything past v6g is treated as the expanded window. For
 * the expanded window the top 32K is write-protected calibration/config (see SN-8313) and is
 * therefore excluded from the app-writable region.
 *
 * @return the exclusive top absolute address of writable APP flash for the current target.
 */
uint32_t ISBFirmwareUpdater::getWritableFlashTopAddress() {
    if (m_isb_props.processor != IS_PROCESSOR_STM32L4)
        return IMX5_FLASH_START_ADDR + (IMX5_ISBL_PAGES_EXPANDED * IMX5_LOGICAL_PAGE_SIZE);

    const uint8_t major = device->devInfo.firmwareVer[0];
    const uint8_t minor = device->devInfo.firmwareVer[1];

    if ((major < 6) || ((major == 6) && (minor <= 'g')))
        return IMX5_FLASH_START_ADDR + (IMX5_ISBL_PAGES_LEGACY * IMX5_LOGICAL_PAGE_SIZE);    // 0x08070000

    return IMX5_FLASH_START_ADDR + (IMX5_ISBL_PAGES_EXPANDED * IMX5_LOGICAL_PAGE_SIZE) - IMX5_WRP_RESERVED;   // 0x08078000
}


/**
 * Processes an Intel hex file, one chunk/line at a time. This function is meant to be called
 * repeatedly (in a step/thread, minimal-blocking fashion) until the entire file is processed.
 * @param timeout the maximum number of milliseconds to wait for each acknowledgement
 * @return the write state reached; WRITE_DONE indicates that the entire file has been processed,
 *   any other value that the call should be repeated.
 */
ISBFirmwareUpdater::writeState_t ISBFirmwareUpdater::writeFlash_step(uint32_t timeout) {
    switch (writeState) {
        case WRITE_INITIALIZE:
            fwUpdate_sendProgress(IS_LOG_LEVEL_DEBUG, "Initializing flash write.");
            resetPendingPageWrites();       // a restart invalidates any outstanding page writes
            currentPage = 0;
            currentOffset = m_isb_props.app_offset;
            totalBytes = 0; // FIXME??  Why was this: m_isb_props.app_offset;
            verifyCheckSum = 5381;
            writeState = WRITE;
            select_page(currentPage);
            begin_program_for_current_page(currentOffset, FLASH_PAGE_SIZE - 1);
            break;
        case WRITE:
        {
            // Collect every acknowledgement that has already landed BEFORE emitting the next write. By the
            // time this device is serviced again the acks have normally arrived, so the round-trip costs
            // nothing instead of blocking the step loop. Writes are issued until the window is full.
            while (pendingCount > 0) {
                is_operation_result r = reapPendingPageWrite();
                if (r == IS_OP_RETRY)
                    break;                          // the oldest ack is not in yet
                if (r == IS_OP_ERROR) {
                    writeState = WRITE_ERROR;
                    session_status = fwUpdate::ERR_FLASH_WRITE_FAILURE;
                    return writeState;
                }
            }
            if (pendingCount >= writeWindow)
                return writeState;                  // window full; give the rotation back

            switch (process_hex_stream(*imgStream)) {
                case IS_OP_OK:  // normal operation, and still more data to process
                    writeState = WRITE;
                    break;
                case IS_OP_CLOSED:  // normal operation, all data sent w/ no errors
                    writeState = WRITE_FINALIZE;
                    session_status = fwUpdate::FINALIZING;
                    break;
                case IS_OP_CANCELLED:   // user cancelled the update??  (currently, no mechanism for this)
                    writeState = WRITE_DONE;
                    session_status = fwUpdate::ERR_UPDATER_CLOSED;
                    return writeState;
                case IS_OP_RETRY:   // something requested that we start over again??
                    SLEEP_MS(200);
                    writeState = WRITE_INITIALIZE;
                    break;
                case IS_OP_INCOMPATIBLE:    // data is valid, but not for this device (should not happen at this point)
                    session_status = fwUpdate::ERR_INVALID_TARGET;
                    return writeState;
                case IS_OP_ERROR:   // an error; invalid HEX data, etc
                    writeState = WRITE_ERROR;
                    session_status = fwUpdate::ERR_FLASH_WRITE_FAILURE;
                    return writeState;
                default:
                    break;
            }
            break;
        }
        case WRITE_TIMEOUT:
        case WRITE_ERROR:
            fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "Error while writing to flash.");
            // whoops...
            break;
        case WRITE_FINALIZE:
            fwUpdate_sendProgress(IS_LOG_LEVEL_DEBUG, "Finalizing flash write.");
            if (drainPendingPageWrite() != IS_OP_OK) {
                writeState = WRITE_ERROR;
                session_status = fwUpdate::ERR_FLASH_WRITE_FAILURE;
                return writeState;
            }
            writeState = WRITE_DONE;
            break;
        case WRITE_DONE:
            fwUpdate_sendProgress(IS_LOG_LEVEL_DEBUG, "Flash write completed.");
            break;
    }

    writeProgress = _MIN((float)imgStream->tellg() / (float)session_image_size, 1.0f);
    if ((progress_interval > 0) && (nextProgressReport < current_timeMs())) {
        session_status = fwUpdate::IN_PROGRESS;
        fwUpdate_sendProgress(IS_LOG_LEVEL_INFO, "Writing Flash");
        nextProgressReport = current_timeMs() + progress_interval;
    }

    return writeState;
}


is_operation_result ISBFirmwareUpdater::download_data(int startOffset, int endOffset)
{
    // Atmel download data command is 0x03, different from standard intel hex where command 0x03 is start segment address
    unsigned char programLine[25];
    int n;
    n = SNPRINTF((char*)programLine, 24, ":0500000300%.4X%.4XCC", startOffset, endOffset);
    programLine[n] = 0;
    checksum(0, programLine, 1, 19, 19, 1);
    if (portWrite(device->port, programLine, 21) != 21)
    {
        fwUpdate_sendProgress(IS_LOG_LEVEL_ERROR, "Failed to download");
        return IS_OP_ERROR;
    }

    return IS_OP_OK;
}
/**
 * Returns a fwUpdate-compatible target type (fwUpdate::target_t) appropriate for this DFU device,
 * given the parsed hardware id, where available.
 * @return determined fwUpdate::target_t is detectable, otherwise TARGET_UNKNOWN
 */
fwUpdate::target_t ISBFirmwareUpdater::getTargetType() {
    switch (DECODE_HDW_TYPE(device->hdwId)) {
        case IS_HARDWARE_TYPE_IMX:
            if ((DECODE_HDW_MAJOR(device->hdwId) == 5) && (DECODE_HDW_MINOR(device->hdwId) == 0)) return fwUpdate::TARGET_IMX5;
            // else if ((DECODE_HDW_MAJOR(hardwareId) == 5) && (DECODE_HDW_MINOR(hardwareId) == 1)) return fwUpdate::TARGET_IMX51;
            break;
        case IS_HARDWARE_TYPE_GPX:
            if ((DECODE_HDW_MAJOR(device->hdwId) == 1) && (DECODE_HDW_MINOR(device->hdwId) == 0)) return fwUpdate::TARGET_GPX1;
            break;
    }

    return fwUpdate::TARGET_UNKNOWN;
}