/**
 * @file ISFirmwareUpdater.h
 * @brief High-level firmware update policy/orchestration: parses manifest-driven update
 *        scripts (a sequence of target/upload/waitfor/policy steps), applies per-target update
 *        policy (skip/if-newer/force), and drives the underlying device-specific updater
 *        (ISBFirmwareUpdater or ISDFUFirmwareUpdater) through the fwUpdate wire protocol.
 *
 * @author Kyle Mallory on 8/18/23.
 * @copyright Copyright (c) 2023-2026 Inertial Sense, Inc. All rights reserved.
 */

#ifndef SDK_ISFIRMWAREUPDATER_H
#define SDK_ISFIRMWAREUPDATER_H

#include <fstream>
#include <algorithm>
#include <deque>
#include <map>
#include <mutex>

#include "ISConstants.h"

#include "ISDevice.h"
#include "ISFileManager.h"
#include "ISUtilities.h"
#include "PortManager.h"
#include "util/md5.h"
#include "protocol/FirmwareUpdate.h"

#include "miniz.h"

#if PLATFORM_IS_EMBEDDED == 0
    #include "yaml-cpp/yaml.h"
    #include "ISDFUFirmwareUpdater.h"
    #include "ISBootloaderBase.h"
#endif


extern "C"
{
    // [C COMM INSTRUCTION]  Include data_sets.h and com_manager.h
    #include "data_sets.h"
    #include "com_manager.h"
    #include "serialPortPlatform.h"
}

#if !defined(ISDevice)
    class ISDevice;
    typedef std::shared_ptr<ISDevice> device_handle_t;  //!< fallback forward-declaration if ISDevice.h wasn't already included
#endif


/**
 * Defines the update policy for a firmware update step/target.
 */
enum update_policy_e : int8_t {
    UPDATE_POLICY_DEFAULT   = 0,   //!< inherit from updater-level default (backward compat)
    UPDATE_POLICY_SKIP      = 1,   //!< skip this target's step entirely
    UPDATE_POLICY_IF_NEWER  = 2,   //!< upload only if image version > target's current version
    UPDATE_POLICY_FORCE     = 3,   //!< always upload (current behavior)
};

/**
 * Stores the update policy and image version metadata for a single step/target.
 */
struct step_policy_t {
    update_policy_e policy = UPDATE_POLICY_DEFAULT;  //!< the resolved update policy for this step/target
    uint8_t imageVersion[4] = {};  //!< parsed from manifest "version: x.y.z.w"
    bool hasImageVersion = false;  //!< true if imageVersion was explicitly set
};


/**
 * A single queued/executing/completed step in a firmware update session's command queue
 * (parsed from a manifest step, e.g. "target=IMX5", "upload,filename=..."). Tracks the
 * command's arguments, status, and timing.
 */
class ISFwUpdaterCmd {
public:
    /** Execution status of a queued command. */
    enum cmd_status_e : int8_t {
        CMD_CANCELLED = -3,                                 //!< command was canceled (by the user) before it could complete
        CMD_NOT_EXECUTED = -2,                              //!< command was queued, but ultimately never executed (was skipped due to jumps, etc)
        CMD_ERROR = -1,                                     //!< command failed to execute successfully
        CMD_QUEUED = 0,                                     //!< command is queued, and waiting to be executed
        CMD_IN_PROCESS = 1,                                 //!< command has start execution, but has not completed
        CMD_SUCCESS = 2,                                    //!< command had successfully completed
        CMD_SUSPENDED = 3,                                  //!< command has been suspended (by the user) - must be moved back into IN_PROCESS to resume
    };
    /** Bitmask of capabilities common to all commands. */
    enum cmd_flags_e : int16_t {
        CMD_FLAGS__PAUSABLE = 1 << 0,                       //!< command can be paused/suspended
        CMD_FLAGS__CANCELABLE = 1 << 1,                     //!< command can be canceled (by the user)
    };

    std::string step;                                           //!< the step label that this command is executed under
    std::string cmd;                                        //!< the name of the command
    cmd_status_e status = CMD_QUEUED;                       //!< a code indicating the state of the command: PENDING, IN_PROCESS, SUCCESS, ERROR, etc.
    std::map<std::string, std::string> args;                //!< a set of parameters (key-value pairs) to be used by the command
    cmd_flags_e flags;                                      //!< a bitmask of flags that apply to this command (which are common to all commands)

    std::string resultMsg;                                  //!< an optional message to be reported/displayed reflecting the active/last-known state of the command (ie, can still be used when the cmd is in progress).
    std::vector<std::tuple<uint8_t, std::string>> msgs;     //!< a list of messages that occurred doing the execution of this cmd
    std::chrono::system_clock::time_point timeQueued;       //!< wall-clock time when this command was queued
    std::chrono::system_clock::time_point timeStarted;      //!< wall-clock time when this command started execution
    std::chrono::system_clock::time_point timeFinished;     //!< wall-clock time when this command finished execution (error or success)

    /** Constructs an empty, unlabeled command (used as a static "null" placeholder command). */
    explicit ISFwUpdaterCmd() { }

    /**
     * @param _step the step label this command executes under
     * @param _cmd the name of the command
     */
    ISFwUpdaterCmd(const std::string& _step, const std::string& _cmd) : step(_step), cmd(_cmd) {
        status = CMD_QUEUED;
        timeQueued = std::chrono::system_clock::now();
    }

    /**
     * Constructs a command and parses its comma-separated argument string into named args,
     * either as explicit "key=value" pairs, positionally against _keyNames, or (if neither
     * applies) against a built-in default key list for well-known command names.
     * @param _step the step label this command executes under
     * @param _cmd the name of the command
     * @param _args a comma-separated argument string, e.g. "filename=fw.hex,slot=0"
     * @param _keyNames positional argument names to assign to bare (non "key=value") values, in order
     */
    ISFwUpdaterCmd(const std::string& _step, const std::string& _cmd, const std::string& _args, std::deque<std::string> _keyNames = {}) : ISFwUpdaterCmd(_step, _cmd) {
        static std::map<std::string, std::vector<std::string>> defaultKeys = {
                {"target",     {"target","timeout", "interval", "on-timeout"}},
                {"waitfor",    {"timeout", "interval", "force", "on-timeout"}},
                {"upload",     {"filename", "slot", "force", "interval"}},
                {"reset",      {"type"}},
                {"policy",     {"policy", "target"}},
                {"depends-on", {"step"}},
        };

        auto tmpArgs = utils::split_string(_args, ",");
        for ( std::string& arg : tmpArgs ) {
            auto kvpair = utils::split_string(arg, "=");
            if (_keyNames.empty()) {
                if (kvpair.size() == 2) {
                    args[kvpair[0]] = kvpair[1];
                } else if (defaultKeys.find(_cmd) != defaultKeys.end()) {
                    auto key = defaultKeys[_cmd][args.size()];
                    args[key] = kvpair[0];
                } else
                    args[std::to_string(args.size())] = kvpair[0];
            } else {
                if (kvpair.size() == 1) {
                    auto kn = _keyNames[0];
                    _keyNames.pop_front();
                    args[kn] = kvpair[0];
                } else if (kvpair.size() == 2) {
                    args[kvpair[0]] = kvpair[1];
                }
            }
        }
    }

    /** @param other the command to compare against @return true if other has the same cmd name and step label as this command */
    bool operator==(const ISFwUpdaterCmd& other) const {
        return (cmd == other.cmd) && (step == other.step);
    }

    /** @param k the argument name @return the value of argument k, or "" if not present */
    inline std::string operator[](const std::string& k) {
        return args[k];
    }

    /** @param i the positional index of the argument to retrieve, in map iteration order @return the i-th argument's value, or "" if out of range */
    inline std::string operator[](int i) {
        for (auto& [k, v] : args) {
            if (i-- <= 0)
                return v;
        }
        return "";
    }

    /** @param k the argument name @return true if this command has an argument named k */
    inline bool hasArg(const std::string& k) {
        return (args.find(k) != args.end());
    }

    /** @param k the argument name @param def the value to return if k is not present @return the value of argument k, or def if not present */
    inline std::string getArg(const std::string& k, const std::string& def = "") {
        return (hasArg(k) ? args[k] : def);
    }
};

/**
 * Shared, thread-safe state for a firmware update session: overall updater state/status, the
 * current target/slot/progress, and the accumulated log of messages. Owned by the caller and
 * passed by reference to ISFirmwareUpdater; use lock()/getSnapshot() for thread-safe access.
 */
class ISFwUpdateState {
public:
    /** Overall state of an update session, aggregated across all queued commands. */
    enum updater_state_e : int8_t {
        UPDATER_CANCELED = -3,                              //!< no longer running, user cancelled, and not all steps were completed.
        UPDATER_DONE_WITH_ERRORS = -2,                      //!< no longer running, errors occurred during the update
        UPDATER_WAITING_TO_CANCEL = -1,                     //!< user requested a cancel, but operations are still pending
        UPDATER_IDLE = 0,                                   //!< the Updater is idle. Nothing started, nothing to do, etc.
        UPDATER_CMDS_QUEUED = 1,                            //!< commands are queued, but no commands are in process
        UDPATER_SUSPENDED = 2,                              //!< commands are queued, IN_PROCESS commands can continue to execute, but no QUEUED commands will be allowed to enter IN_PROCESS
        UPDATER_IN_PROGRESS = 3,                            //!< commands are queued, and one or more are actively being ran
        UPDATER_SUCCESSFUL = 4,                             //!< no more queued commands, and no errors reported
        SUCCESS_WITH_NOTIFICATIONS = 5,                     //!< no more queued commands, but there were notifications/messages reported (but not errors)
    };

    /** A single reported message (status/error/notification) associated with a command's execution. */
    struct message {
        std::string target;                                 //!< the target (if any) which was active, if any
        ISFwUpdaterCmd cmd;                                 //!< the command that generated this message
        eLogLevel severity;                                 //!< the severity level of the message (one of the IS_LOG_LEVEL_ constants)
        std::string msg;                                    //!< the fully-formatted message

        /**
         * @param _target the target which was active when this message was generated, if any
         * @param _cmd the command that generated this message
         * @param _severity the severity level of the message, one of the IS_LOG_LEVEL_ constants
         * @param _msg the fully-formatted message text
         */
        message(const std::string& _target, const ISFwUpdaterCmd& _cmd, eLogLevel _severity, const std::string& _msg) : target(_target), cmd(_cmd), severity(_severity), msg(_msg) { };
    };

    ISFwUpdateState() = default;

    /**
     * Copy constructor — copies all data fields but creates a fresh mutex (mutexes are non-copyable).
     * The source is NOT locked here; callers should use getSnapshot() for thread-safe copies.
     * @param other the instance to copy fields from
     */
    ISFwUpdateState(const ISFwUpdateState& other)
        : lastMessage(other.lastMessage), state(other.state), status(other.status),
          target(other.target), slot(other.slot), progress(other.progress),
          messages(other.messages), hasErrors(other.hasErrors), hasNotifications(other.hasNotifications) { }

    /** @param other the instance to copy fields from @return *this */
    ISFwUpdateState& operator=(const ISFwUpdateState& other) {
        if (this != &other) {
            lastMessage = other.lastMessage;
            state = other.state;
            status = other.status;
            target = other.target;
            slot = other.slot;
            progress = other.progress;
            messages = other.messages;
            hasErrors = other.hasErrors;
            hasNotifications = other.hasNotifications;
        }
        return *this;
    }

    /**
     * Acquire a lock on this state object. All reads and writes to this state should be done while holding this lock,
     * to prevent cross-thread data races (e.g., GUI thread reading while IOManager thread writes).
     * @return a lock owning this state object's mutex
     */
    std::unique_lock<std::recursive_mutex> lock() const { return std::unique_lock<std::recursive_mutex>(mtx); }

    /**
     * Returns a thread-safe snapshot (copy) of the current state. The caller can safely read from the copy
     * without holding a lock. Prefer this over direct field access from non-owner threads.
     * @return a copy of this state object, taken under lock
     */
    ISFwUpdateState getSnapshot() const {
        auto lk = lock();
        ISFwUpdateState snapshot(*this);
        return snapshot;
    }

    /** Clears messages/errors and resets target/status/slot/progress to their initial values. */
    void resetState() {
        auto lk = lock();
        lastMessage.clear();
        messages.clear();
        target = fwUpdate::TARGET_HOST;
        status = fwUpdate::NOT_STARTED;
        slot = 0;
        progress = 0.f;
        hasErrors = false;
        hasNotifications = false;
    }

    std::string                 lastMessage;                        //!< the current/last/most recent message which should be shown to the user
    updater_state_e             state = UPDATER_IDLE;               //!< the current/last state of the updater (overall, across all commands)
    fwUpdate::update_status_e   status = fwUpdate::NOT_STARTED;     //!< the current/last status of the updater (typically more for the current upload/command);
    fwUpdate::target_t          target = fwUpdate::TARGET_UNKNOWN;  //!< the current/last target device that is/was being updated
    uint16_t                    slot = 0;                           //!< the current/last target slot that is/was being uploaded to
    float                       progress = 0.f;                     //!< the current/last progress of the target upload
    std::vector<message>        messages;                           //!< the collection of all messages that have occurred during the update
    bool                        hasErrors = false;                  //!< an easy indicator to track errors while still in progress, generally true if msgs contains one more IS_LOG_LEVEL_ERROR messages
    bool                        hasNotifications = false;           //!< true if a non-error notification (e.g., "update skipped due to version") was recorded during the update

private:
    mutable std::recursive_mutex mtx;                               //!< protects all fields from concurrent read/write across threads
};



static ISFwUpdaterCmd nullCmd = ISFwUpdaterCmd();      //!< static "no active command" placeholder, pointed to by activeCmd when nothing is running
static ISFwUpdateState nullState = ISFwUpdateState();  //!< static placeholder update-state instance, unused by default-constructed updaters

/**
 * Manages a firmware update session for a single device: parses a manifest into a queue of
 * ISFwUpdaterCmd steps, applies update policy per target, and drives step() to advance the
 * queue -- delegating the actual chunked upload to the fwUpdate::FirmwareUpdateHost base and,
 * for USB-DFU or ISB-protocol targets, to an owned device-specific updater instance.
 */
class ISFirmwareUpdater : private fwUpdate::FirmwareUpdateHost {
public:

    port_handle_t port = nullptr;                           //!< a handle to the comm port which we use to talk to the device - if possible, we should be using the device->port
    device_handle_t device;                                 //!< a handle to the device which is being updated; maybe null in some cases
    const dev_info_t *devInfo = nullptr;                    //!< the root device info connected on this port
    dev_info_t *target_devInfo = nullptr;                   //!< the target's device info, if any

    /**
     * Constructor to initiate and manage updating a firmware image of a device connected on the specified port
     * @param port handle to the port (typically serial) to which the device is connected
     * @param devInfo the root device info connected on this port
     * @param state the shared state object this updater reports progress/status into
     */
    ISFirmwareUpdater(port_handle_t port, const dev_info_t *devInfo, ISFwUpdateState& state) : FirmwareUpdateHost(), port(port), devInfo(devInfo), updateState(state), activeCmd(&nullCmd) { }

    explicit ISFirmwareUpdater(device_handle_t device, ISFwUpdateState& state);

    /** @param cb callback invoked with formatted status/progress messages as the update proceeds */
    void setInfoProgressCb(fwUpdate::pfnStatusCb cb) { pfnStatus_cb = cb; }

    /** Releases the firmware package, stops watching for the device to return on a new port, and frees the device-specific updater. */
    ~ISFirmwareUpdater() override {
        cleanupFirmwarePackage();

        returnWatch.reset();

        if (deviceUpdater) {
            delete deviceUpdater;
            deviceUpdater = nullptr;
        }

        devInfo = nullptr;
    };

    /** Re-derives updateState's aggregate state/status/hasErrors/hasNotifications fields from the current command queue. */
    void refreshUpdateState();

    /** @param _target the fwUpdate target to direct subsequent commands/steps at */
    void setTarget(fwUpdate::target_t _target);

    /**
     * Parses a manifest-style command script into the queued command list, replacing any existing queue.
     * @param cmds the list of command strings to parse (e.g. "target=IMX5", "upload,filename=...")
     * @return true if all commands were parsed successfully, otherwise false
     */
    bool setCommands(std::vector<std::string> cmds);

    /**
     * Advances the update session by one step: runs the next queued command (or continues the
     * active one) and drives the underlying fwUpdate protocol. Call repeatedly (e.g. once per
     * main loop iteration) until hasPendingCommands() returns false.
     * @return true if some action was taken this step, otherwise false
     */
    bool step();

    /** @return true if any queued or in-process command remains, otherwise false */
    bool hasPendingCommands() { for (auto& c :commands) { if ((c.status == ISFwUpdaterCmd::CMD_QUEUED) || (c.status == ISFwUpdaterCmd::CMD_IN_PROCESS)) return true; } return false; }

    /** @return true if any command in the queue is in the CMD_ERROR state, otherwise false */
    bool hasErrors() { for (auto& c :commands) { if (c.status == ISFwUpdaterCmd::CMD_ERROR) return true; } return false; }

    /** @param level the minimum severity of messages this updater will report */
    void setLogLevel(eLogLevel level) { logLevel = level; }

    /** @return the minimum severity of messages this updater will report */
    eLogLevel getLogLevel() { return logLevel; }

    /** @return a copy of all messages recorded during this update session */
    std::vector<ISFwUpdateState::message> getMessages() { return updateState.messages; }

    /** @return a reference to the currently-executing command (or a static no-op command if none is active) */
    ISFwUpdaterCmd& getActiveCommand() { return *activeCmd; };

    /**
     * @param steps if non-null, receives the number of chunks/steps completed for the active upload
     * @param total if non-null, receives the total number of chunks/steps for the active upload
     * @return the completion percentage (0-100) of the active upload
     */
    float getProgress(int* steps = nullptr, int* total=nullptr) {
        if (steps) *steps = fwUpdate_getProgressNum();
        if (total) *total = fwUpdate_getProgressTotal();
        return fwUpdate_getProgressPercent();
    }

    /** @return the fwUpdate target currently being updated */
    fwUpdate::target_t getActiveTarget() { return fwUpdate_getSessionTarget(); }

    /** @return the human-readable name of the target currently being updated */
    const char* getActiveTargetName() { return fwUpdate_getSessionTargetName(); }

    /** @return the image slot currently being uploaded to (0 if not applicable) */
    int getActiveSlot() { return fwUpdate_getSessionImageSlot(); }

    /** @return the current/last update_status_e of the active upload session */
    fwUpdate::update_status_e getUploadStatus() { return fwUpdate_getSessionStatus(); }

    /** @return a human-readable name for getUploadStatus() */
    const char* getUploadStatusName() { return fwUpdate_getNiceStatusName(getUploadStatus()); }

    /** @param msg a received p_data_t message to be processed by the fwUpdate protocol handler @return true if the message was recognized and processed, otherwise false */
    bool processMessage(p_data_t* msg) { return fwUpdate_processMessage(msg->ptr, msg->hdr.size); }

    /** Clears the command queue, discarding any queued/in-process/completed commands. */
    void clearAllCommands() { commands.clear(); }

    /**
     * Summary info for a unique target device, aggregated across all manifest steps.
     */
    struct StepInfo {
        std::string targetName;                  //!< unique target device name (e.g., "IMX5")
        std::vector<std::string> stepLabels;     //!< all step labels that reference this target
        update_policy_e policy;                  //!< effective policy for the first step (shared across all)
    };

    /**
     * Returns a summary of unique firmware update targets from the queued commands.
     * Deduplicates by target name — each target appears once with all associated step labels.
     * Thread-safe: locks the internal mutex.
     * @return one StepInfo per unique target referenced by the queued commands
     */
    std::vector<StepInfo> getStepSummary() const;

    /**
     * Sets an explicit update policy for a specific step (by exact label name).
     * @param stepLabel the exact step label to set the policy for
     * @param policy the update policy to apply to this step
     */
    void setStepPolicy(const std::string& stepLabel, update_policy_e policy);

    /**
     * Stores a deferred pattern-based policy override. The pattern is matched (case-insensitive
     * substring) against step labels during manifest parsing, and against target names at step
     * transition time. First matching pattern wins.
     * @param pattern a case-insensitive substring to match against step labels/target names
     * @param policy the update policy to apply when pattern matches
     */
    void setPolicyPattern(const std::string& pattern, update_policy_e policy);

    /**
     * Sets the updater-wide default policy, used when no step-specific or pattern-matched policy applies.
     * @param policy the default update policy
     */
    void setDefaultPolicy(update_policy_e policy);

    /**
     * Resolves the effective update policy for a given step label, using the following priority:
     *   1. Exact stepPolicies entry
     *   2. defaultPolicy (if not DEFAULT)
     *   3. forceUpdate bool (legacy)
     *   4. IF_NEWER fallback
     * @param stepLabel the step label to resolve a policy for
     * @return the effective update_policy_e for stepLabel
     */
    update_policy_e getEffectivePolicy(const std::string& stepLabel) const;

    /**
     * Called when an error occurs while processing a command, to perform corrective actions (if possible).
     * Primarily, this checks if there is a failLabel defined and looks for the corresponding command label.
     * Otherwise it logs the message/errorcode, and clears the command stack.
     * @param cmd the command that was being processed when the error occurred
     * @param errCode a numerical error code
     * @param errMmsg a printf-style format string for a human-readable message corresponding to errCode
     * @param ... format arguments for errMmsg
     */
    void handleCommandError(ISFwUpdaterCmd& cmd, int errCode, const char *errMmsg, ...);

    /**
     * Signals the updater that it should complete any pending commands, and stop processing any further commands. Optionally (if immediately == true), it will
     * no wait for pending commands to complete; this should be avoided do to possibly leaving some devices in an non-bootable state.
     * @param immediately if true (default is false), will not wait for existing actions to complete
     * @return the final update state; this should be fwUpdate::ERR_INTERRUPTED, but maybe any valid state.
     */
    fwUpdate::update_status_e cancel(bool immediately = false);

    /** @return true if the active command/session is in a state where cancel() can be honored, otherwise false */
    bool isCancelable();

    /**
     * Signals to the updater that it should complete any pending command, and stop processing any further commands, until later resumed.
     * This is different from cancel() in that this does not invalidate/skip/cancel any pending/queued commands; it simply falls into
     * a state where any pending/queued commands are not allowed to start until the updateState exits to the UPDATER_SUSPENDED state,
     * at which point all remaining commands will proceed. Note that if the current/active command is IN_PROGRESS, it will be allowed
     * to finish. This does not prevent execution of the state machine or command executor, it only prevents queued commands from being
     * started.
     */
    void suspend() { updateState.state = ISFwUpdateState::UDPATER_SUSPENDED; }

    /**
     * @return true if the updater is in a suspended state. Note that commands IN_PROGRESS will continue to execute.
     */
    bool isSuspended() { return updateState.state == ISFwUpdateState::UDPATER_SUSPENDED; }

    /**
     * Instructs the updater to exit the SUSPENDED state, and resume processing queued commands.
     */
    void resume() { updateState.state = ISFwUpdateState::UPDATER_IN_PROGRESS; }

    /**
     * @return true if the updater has no pending/queued commands, and the updater has been previously started.
     *   This means that a call to fwUpdate_isDone() may return false, if the updater was never started.
     */
    bool fwUpdate_isDone();

    /**
     * this is called internally by processMessage() to do the things; it should also be called periodically to send status updated, etc.
     * This method is primarily used to drive the update process.
     * @param msg_type the type of message that was last processed, or MSG_UNKNOWN
     * @param processed true, if the message was already processed (in this case, you can do additional or optional processing in needed), or false if it was not.
     * @return true if some action was handled by the reception of this message, otherwise false.
     */
    bool fwUpdate_step(fwUpdate::msg_types_e msg_type = fwUpdate::MSG_UNKNOWN, bool processed = false) override;

#ifdef SDK_UNIT_TEST
    // White-box access for the host unit tests (tests/test_ISFirmwareUpdater_isDone.cpp), so
    // fwUpdate_isDone()'s formula can be exercised across its session_id/session_status state space
    // without a real port, device, or firmware image. Compiled only in the unit-test build
    // (SDK_UNIT_TEST); absent from the shipped SDK -- adds no member, so it does not affect the
    // class layout the prebuilt library was compiled against.
    friend class FwUpdateIsDoneTest;
    friend class FwUpdateExpectedVersionTest;
#endif

private:

    enum pkg_error_e {
        PKG_SUCCESS = 0,
        PKG_ERR_PACKAGE_FILE_ERROR = -1,                    //!< the package file couldn't be opened/accessed (invalid, or not found)
        PKG_ERR_INVALID_IMAGES = -2,                        //!< the manifest doesn't define any images, or the images are incorrectly formatted
        PKG_ERR_INVALID_STEPS = -3,                         //!< the manifest doesn't define any steps, or the steps are incorrectly formatted
        PKG_ERR_INVALID_TARGET = -4,                        //!< the active step target is invalid (yaml schema/syntax)
        PKG_ERR_UNSUPPORTED_TARGET = -5,                    //!< the step target specified is valid, but not supported
        PKG_ERR_NO_ACTIONS = -6,                            //!< the step doesn't describe any actions to perform
        PKG_ERR_IMAGE_INVALID_REFERENCE = -7,               //!< the step action 'image' references an image which doesn't exist in the manifest
        PKG_ERR_IMAGE_UNKNOWN_PATH = -8,                    //!< the referenced image doesn't include a filename
        PKG_ERR_IMAGE_FILE_NOT_FOUND = -9,                  //!< the file for the referenced image doesn't exist
        PKG_ERR_IMAGE_FILE_SIZE_MISMATCH = -10,             //!< the image file's actual size doesn't match the manifest's reported size
        PKG_ERR_IMAGE_FILE_MD5_MISMATCH = -11,              //!< the image file's actual md5sum doesn't match the manifest's reported md5sum
        PKG_ERR_NO_MANIFEST = -12,                          //!< the package does not contain a manifest, or the manifest was invalid.
    };

    mutable std::recursive_mutex mutex;                     //!< make things thread-safe??
    fwUpdate::pfnStatusCb pfnStatus_cb = nullptr;           //!< callback for status updates
    std::shared_ptr<void> returnWatch{};                    //!< keeps this updater's device registered with the shared watch for devices that reboot

    /** These are member variables that are indicate the state of this updater (not a specific upload, etc) **/

    ISFwUpdateState& updateState;                           //!< a reference to an ISFwUpdateState object which will hold the state of this updater
    std::vector<ISFwUpdaterCmd> commands;                   //!< the stack of commands to execute for this update
    std::string activeStep;                                 //!< the name of the currently executing step name, from the manifest when available
    std::string failLabel;                                  //!< a label to jump to, when an error occurs
    std::string pkgErrorStep;                               //!< step label active when a package/manifest parse error occurred (for diagnostics)
    std::string pkgErrorImage;                              //!< image key referenced when a package/manifest parse error occurred (for diagnostics)
    ISFwUpdaterCmd* activeCmd = &nullCmd;                   //!< a reference to the currently executing command.
    std::string statusMsg;                                  //!< a string the reflects the current state of the updater - this should be "Human Readable" (it generally gets reported directly to the user in the UI, etc).

    eLogLevel logLevel = IS_LOG_LEVEL_INFO;                 //!< default log level to show

    /** ---- Per-target update policy state ---- **/
    std::map<std::string, step_policy_t> stepPolicies;      //!< resolved per-step policies, keyed by exact step label
    std::vector<std::pair<std::string, update_policy_e>> policyPatterns; //!< deferred patterns to match against step labels / target names
    update_policy_e defaultPolicy = UPDATE_POLICY_DEFAULT;  //!< updater-wide default policy
    std::map<fwUpdate::target_t, bool> targetUploadPerformed; //!< tracks whether any upload actually occurred for each target

    /** The firmware version a target is expected to report once an image has been uploaded to it. */
    struct expected_version_t {
        dev_info_t info;  //!< the image's version
        uint16_t fields;  //!< the DV_BIT_ fields of info that were parsed from the image, and are compared
    };
    std::map<fwUpdate::target_t, expected_version_t> expectedVersions;  //!< versions each target must report after an upload, until it has been checked
    dev_info_t uploadImageInfo = {};                                    //!< the version of the image being uploaded
    uint16_t uploadImageFields = 0;                                     //!< the DV_BIT_ fields of uploadImageInfo parsed from the image, or 0 if it has no version

    /** =========================================================== **/
    /** the rest of these are generally command specific variables  **/

    // ----  These are for uploads (using fwUpdater)

    char* srcFileBytes = nullptr;                           //!< the pointer to the allocated raw bytes that are wrapped by srcFile - if not null, this should be freed when finished with the stream below is closed.
    std::istream *srcFile = nullptr;                        //!< the file that we are currently sending to a remote device, or nullptr if none
    uint32_t nextStartAttempt = 0;                          //!< the number of millis (uptime?) that we will next attempt to start an upgrade
    int8_t startAttempts = 0;                               //!< the number of attempts that have been made to request that an update be started

    int8_t maxAttempts = 5;                                 //!< the maximum number of attempts that will be made before we give up.
    uint16_t attemptInterval = 350;                         //!< the number of millis between attempts - default is to try every quarter-second, for 5 seconds

    bool hasResentChunk = false;                            //!< whether last_resent_chunk holds a real chunk id yet; without this, chunk id 0 (a valid id) would be indistinguishable from "no resend seen yet"
    uint16_t last_resent_chunk = 0;                         //!< the chunk id of the last/previous received req_resend  (are we getting multiple requests for the same chunk?)
    uint16_t resent_chunkid_count = 0;                      //!< the number of consecutive req_resend for the same chunk, reset if the current resend request is different than last_resent_chunk
    uint32_t resent_chunkid_time = 0;                       //!< time (ms uptime) of the first failed write for the given chunk id (also reset if the resend request's chunk is different)

    /**
     * Adaptive per-chunk pacing.
     *
     * Starts optimistic and lets the target set the pace, rather than using a fixed guess that is
     * either too slow for every device or too fast for the worst one.
     *
     * On REASON_TOO_FAST naming a real chunk the new pace is measured rather than guessed: the target
     * sustained paceWindowChunks over the window, so that ratio is the ms/chunk it can actually
     * absorb -- including whatever the holds cost, which is the overhead being eliminated. Pace just
     * above it (CHUNK_RAISE_PERCENT) and the target should not need to ask again. Any other resend
     * reason has no measurement behind it, so it falls back to raising the delay by half again; older
     * devices cannot say TOO_FAST at all, and a resend is then the only rate signal on offer.
     *
     * The CHUNK_ID_PAUSE form is exempt and leaves the pace untouched. A target that holds and later
     * names the chunk to resume from is running its own flow control, not asking for a different
     * steady-state rate, and some do so on a fixed period -- the CXD5610 holds at every 4086-byte
     * frame boundary, waiting on the receiver's acknowledgement. Measuring that would fold the wait
     * into the observed ms/chunk and then add it back on top as delay, so each hold would raise the
     * pace and the next hold would measure the raised pace: it ratchets to CHUNK_DELAY_MAX_MS and
     * never decays, because the holds arrive far more often than CHUNK_DECAY_CHUNKS.
     *
     * CHUNK_DECAY_CHUNKS sent without any resend takes CHUNK_DECAY_PERCENT back off, so a transient
     * penalty is repaid rather than taxing the rest of the transfer.
     *
     * Every adjustment moves by at least 1ms in the direction asked for. The useful range is
     * single-digit milliseconds with no sub-millisecond precision, so a percentage of it frequently
     * rounds to zero, and an adjustment that does not adjust is not an adjustment.
     *
     * The consequence, worth knowing before tuning this: below ~20ms the forced step makes the decay
     * coarser than CHUNK_DECAY_PERCENT asks for (1ms off 7ms is 14%, not 5%), so the pace does not
     * settle on one value -- it drifts down until the target objects, then derives its way back up.
     * That is a deliberate trade. The dips spend part of the transfer below the rate the target
     * sustains, which is faster than holding the safe value throughout; the cost is a resend request
     * every few hundred chunks. Removing the forced step instead makes the pace stick after one or
     * two adjustments, and runs about 13% slower.
     *
     * The delay resets to the base at the start of each upload, so one slow target cannot tax the
     * next -- a package that writes several devices would otherwise get progressively slower for
     * reasons unrelated to the device being written.
     *
     * Bounds matter in both directions. The ceiling exists because the backoff is otherwise
     * unbounded. The floor is the target's own starting delay (chunkDelayFloor), because decay is
     * there to undo a penalty, not to probe below the rate that start already asserts is safe -- a
     * target whose start was raised would otherwise be walked straight back down to the global base.
     *
     * A resume request (REASON_NONE) is not a complaint and does not raise the delay; neither does it
     * count toward the decay, since no chunk moved.
     */
    static const uint16_t CHUNK_DELAY_BASE_MS  = 5;          //!< default starting delay and decay floor; see startingChunkDelay()
    static const uint32_t CXD_FRAME_BYTES      = 4086;       //!< a Sony CXD5610 firmware frame; see startingChunkDelay()
    static const uint32_t CXD_FRAME_MS         = 50;         //!< and what one costs it: ~44ms on the 921600-baud update link, plus the acknowledgement
    /**
     * Ceiling for the backoff.
     *
     * Generous on purpose: this mechanism exists for the target that needs an unusual pace, and a
     * ceiling set near the common case silently becomes the pace. At 50 ms a 512-byte chunk over a
     * 115200 link -- which needs 44.4 ms -- reached the cap almost immediately and had nowhere left to
     * go, so a device still asking to slow down could not be accommodated.
     */
    static const uint16_t CHUNK_DELAY_MAX_MS   = 1000;
    static const uint16_t CHUNK_RAISE_PERCENT  = 10;         //!< margin above the measured rate, on REASON_TOO_FAST
    static const uint16_t CHUNK_DECAY_PERCENT  = 5;          //!< taken off the delay at each decay step
    static const uint16_t CHUNK_DECAY_CHUNKS   = 100;        //!< chunks sent without a resend before the delay decays

    /** Consecutive resends of one chunk that are tolerated before the upload is failed. */
    static const uint16_t MAX_SAME_CHUNK_RESENDS = 25;

    uint16_t chunkDelay = CHUNK_DELAY_BASE_MS;              //!< current per-chunk delay; see above
    uint16_t chunksSinceResend = 0;                         //!< progress toward the next decay step

    /**
     * The floor the decay may take chunkDelay down to, for the target currently being written.
     *
     * Per-target, and equal to that target's starting delay, because a target whose start was raised
     * had a reason: the decay would otherwise walk it straight back down to the global base over the
     * first few hundred clean chunks and undo the whole point of raising it. Decay exists to repay a
     * penalty a target earned, not to probe below the rate its start already asserts is right.
     */
    uint16_t chunkDelayFloor = CHUNK_DELAY_BASE_MS;

    /**
     * Measurement window for deriving a sustainable rate, spanning one REASON_TOO_FAST to the next.
     *
     * Anchored at the first chunk of each run, NOT at the request that closed the previous one --
     * a target may spend a long time unable to take data (a receiver entering safeboot, reading its
     * flash geometry) and counting that idle time as though chunks had been flowing through it would
     * derive a rate an order of magnitude too slow.
     */
    uint32_t paceWindowStartMs = 0;
    uint32_t paceWindowChunks = 0;
    /**
     * When the current hold began, or 0 if sending is not held.
     *
     * A target that paces itself with holds produces one per frame, and saying so each time buries
     * the progress stream in messages about a transfer that is working. They stay in the log. What
     * does belong in front of a user is a hold that has lasted long enough to be the reason progress
     * appears stopped, which is why this is a timestamp rather than a flag.
     */
    uint32_t holdStartedMs = 0;

    /** Multiple of the progress period a hold must exceed before it is reported as progress. */
    static const uint32_t HOLD_REPORT_PROGRESS_PERIODS = 2;

    uint32_t nextChunkSend = 0;                             //!< don't send the next chunk until this time has expired.
    uint32_t updateStartTime = 0;                           //!< the system time when the firmware was started (for performance reporting)

    std::deque<uint8_t> toHost;                             //!< a "data stream" that contains the raw-byte responses from the local FirmwareUpdateDevice (to the host)

    fwUpdate::update_status_e lastStatus = fwUpdate::NOT_STARTED;
    int slotNum = 0, chunkSize = FWUPDATE__MAX_CHUNK_SIZE, progressRate = 250;
    bool forceUpdate = false;

    uint32_t nextPortCheck = 0;                             //!< time when the next port-check should be made, if this device has no bound port.
    uint32_t pingInterval = 1000;                           //!< delay between attempts to communicate with a target device
    uint32_t pingNextRetry = 0;                             //!< time for next ping
    uint32_t pingTimeoutMs = 0;                             //!< time when the ping operation will timeout if no response before then
    uint32_t pingTimeoutExpires = 0;                        //!< time when the ping request will expire unless a response is received
    std::string timeoutLabel;                               //!< a label to jump to, when a "waitfor" times out (which is not always an error)
    uint32_t pauseUntil = 0;                                //!< delays next command execution until this time (but still allows the fwUpdate to step/receive responses).
    std::string filename;
    fwUpdate::target_t target = fwUpdate::TARGET_UNKNOWN;   //!< TODO: I believe this is the EXPECTED target ID (which is essentially the same as the session_target)

    mz_zip_archive *zip_archive = nullptr;                  //!< is NOT null IF we are updating from a firmware package (zip archive).
    fwUpdate::FirmwareUpdateDevice *deviceUpdater = nullptr;
    dev_info_t remoteDevInfo = {};
    fwUpdate::target_t remoteDevInfoTargetId = fwUpdate::TARGET_UNKNOWN;   //!< this is the target id of the responding device's version Info

    /** Resets the state of an update run, including the versions expected from targets, so the next package starts clean. */
    void initialize();

    /**
     * Credits chunks that went out without the target asking for a resend, decaying the pace if
     * enough have accumulated.
     * @param sent the number of chunks accepted by the wire since the last call
     */
    void creditChunkProgress(uint16_t sent) {
        // Anchor the measurement window at the first chunk of the run, so idle time before data
        // started flowing is not attributed to chunks that had not been sent yet.
        if (paceWindowChunks == 0)
            paceWindowStartMs = current_timeMs();
        paceWindowChunks += sent;

        if (chunkDelay <= chunkDelayFloor) {
            chunksSinceResend = 0;      // already at the floor; there is nothing to give back
            return;
        }
        chunksSinceResend += sent;
        while ((chunksSinceResend >= CHUNK_DECAY_CHUNKS) && (chunkDelay > chunkDelayFloor)) {
            chunksSinceResend -= CHUNK_DECAY_CHUNKS;
            uint16_t lowered = (uint16_t)(chunkDelay - (((uint32_t)chunkDelay * CHUNK_DECAY_PERCENT) / 100));
            if (lowered >= chunkDelay)                  // the percentage rounded away to nothing
                lowered = (uint16_t)(chunkDelay - 1);   // ... so move by the smallest step there is
            chunkDelay = (lowered > chunkDelayFloor) ? lowered : chunkDelayFloor;
        }
    }

    /**
     * The per-chunk delay an upload to this target starts from.
     *
     * The base is right for a target that stores a chunk as it arrives. A Sony CXD5610 does not: it
     * takes 4086-byte frames, cannot begin one until it has acknowledged the last, and acknowledges
     * only once a whole frame has reached it -- 44ms of wire time at the 921600-baud update rate.
     * Offering chunks faster than that buys nothing, because the receiver's own link is the limit,
     * and it costs a hold at every frame boundary. Starting just above the frame rate lets the
     * transfer run without ever stopping, which is worth more than the nominally faster pace.
     *
     * @param target the target being written
     * @param chunk_size the negotiated chunk size, which sets how many chunks share a frame's cost
     * @return the starting per-chunk delay in milliseconds
     */
    uint16_t startingChunkDelay(fwUpdate::target_t target, int chunk_size) {
        if (fwUpdate_getTargetType(target) != fwUpdate::TARGET_SONY_CXD5610)
            return CHUNK_DELAY_BASE_MS;

        // Spread one frame's cost over the chunks that carry it, rounding up. Expressed this way the
        // pace stays correct if the negotiated chunk size changes: fewer, larger chunks each have to
        // wait proportionally longer, because what the receiver needs is the frame's worth of time.
        const uint32_t ms = (((uint32_t)chunk_size * CXD_FRAME_MS) + CXD_FRAME_BYTES - 1) / CXD_FRAME_BYTES;
        if (ms < CHUNK_DELAY_BASE_MS) return CHUNK_DELAY_BASE_MS;
        if (ms > CHUNK_DELAY_MAX_MS)  return CHUNK_DELAY_MAX_MS;
        return (uint16_t)ms;
    }

    /**
     * Sets the pace from the rate the target just demonstrated it can absorb.
     * @param nowMs current clock, so the caller's single reading is used throughout
     */
    void derivePaceFromWindow(uint32_t nowMs) {
        if (paceWindowChunks > 0) {
            uint32_t observed = (nowMs - paceWindowStartMs) / paceWindowChunks;   // ms/chunk achieved
            uint32_t target = observed + ((observed * CHUNK_RAISE_PERCENT) / 100);
            if (target <= chunkDelay)               // no measurable change, or rounded away
                target = (uint32_t)chunkDelay + 1;  // ... but the target did ask us to slow down
            chunkDelay = (target < CHUNK_DELAY_MAX_MS) ? (uint16_t)target : CHUNK_DELAY_MAX_MS;
        } else if (chunkDelay < CHUNK_DELAY_MAX_MS) {
            chunkDelay++;                           // asked to slow down with no window to measure
        }
        paceWindowStartMs = nowMs;
        paceWindowChunks = 0;
        chunksSinceResend = 0;
    }

    ISFwUpdaterCmd& getNextQueuedCmd(ISFwUpdaterCmd* curCmd = nullptr);
    ISFwUpdaterCmd& jumpToStep(const std::string& stepLabel);
    ISFwUpdaterCmd& runCommand(ISFwUpdaterCmd& cmd);
    void cmd_ExtractPackage(ISFwUpdaterCmd cmd);
    void cmd_SetTarget(ISFwUpdaterCmd& cmd);
    void cmd_WaitFor(ISFwUpdaterCmd& cmd);
    void cmd_Delay(ISFwUpdaterCmd& cmd);
    void cmd_UploadImage(ISFwUpdaterCmd& cmd);
    void cmd_resetDevice(ISFwUpdaterCmd& cmd);
    void cmd_finish(ISFwUpdaterCmd& cmd);
    // int cmd_setMethod(cmd_state& cmd);
    // int cmd_Reset(cmd_state& cmd);


    fwUpdate::update_status_e initializeUpload(fwUpdate::target_t _target, const std::string &filename, int slot = 0, int flags = 0, bool forceUpdate = false, int chunkSize = FWUPDATE__MAX_CHUNK_SIZE, int progressRate = 200);

    /**
     * Initializes a DFU-based firmware update targeting the specified USB device.
     * This method instantiates an ISDFUFirmwareUpdater, which subsequent messages from this class are sent directly to the DFUFirmwareUpdater for processing.
     * This method is necessary to pass additional information into the DFUFirmwareUpdater instance necessary for the DFU session (such as the USB device id, etc)
     * which isn't otherwise supported over the standard wire protocol.
     * @param usbDevice a libusb_device identifier which the DFU device is connected (it should already be in DFU mode)
     * @param _target the fwUpdate target device (passed for device/firmware validation and protocol compatibility)
     * @param deviceId the device's unique id/serial number from the manufacturing/dev info used to ensure we are targeting a specific device - if 0, this is ignored
     * @param filename  the filename of the firmware image to upload.  This MUST be a .hex file
     * @param flags additional flags used to configure options for the firmware update process
     * @param progressRate the period (ms) in which progress updates are sent back to this class to report back to the UI, etc.
     * @return return true if the ISDFUFirmwareUpdater was instantiated and validations passed indicating that the device is ready to start receiving image data.
     */
    // fwUpdate::update_status_e initializeDFUUpdate(libusb_device *usbDevice, fwUpdate::target_t target, uint32_t deviceId, const std::string &filename, int flags = 0, int progressRate = 500);


    /**
     * @param offset the offset into the image file to pull data from
     * @param len the number of bytes to pull from the image file
     * @param buffer a provided buffer to store the data into.
     * @return the number of bytes actually written to buffer, or a negative value on error
     */
    int fwUpdate_getImageChunk(uint32_t offset, uint32_t len, void **buffer) override;

    /**
     * @param msg the received version-info response payload
     * @return true if the response was recognized and processed, otherwise false
     */
    bool fwUpdate_handleVersionResponse(const fwUpdate::payload_t &msg) override;

    bool fwUpdate_handleUpdateResponse(const fwUpdate::payload_t &msg) override;

    bool fwUpdate_handleResendChunk(const fwUpdate::payload_t &msg) override;

    bool fwUpdate_handleUpdateProgress(const fwUpdate::payload_t &msg) override;

    bool fwUpdate_handleDone(const fwUpdate::payload_t &msg) override;

    /**
     * Overridden implementation that is responsible for writing the fwUpdate packets to the wire/port.
     * @param target the target that this message is directed to - note that this information is already encoded in the buffer, and maybe different. This
     *               parameter is primarily for decision making in determining which port should be selected.  Ie, an implementation might keep track of
     *               which ports packets from specific targets were received on, and the direct data back to that specific port based on the target that
     *               is being replied to. Use of this parameter is at the implementers discretion.
     * @param buffer the encoded buffer to be send
     * @param buff_len the number of bytes in the encoded buffer to send
     * @return true on success, otherwise false
     */
    bool fwUpdate_writeToWire(fwUpdate::target_t target, uint8_t *buffer, int buff_len) override;

    /**
     * Firmware Package Support -- Firmware packages are zip files with a YAML-based manifest, which describes the devices, images, and related metadata necessary to update multiple devices
     * together.  This allows for a user to update a number of connected devices (IMX, GPX, and GNSS Receiver Firmware) using a single file, and without any coordination of which files are
     * necessary for which devices, etc.
     */
    pkg_error_e openFirmwarePackage(const std::string &pkg_file);

    /**
     * Parses a YAML tree containing the manifest of the firmware package
     * @param manifest YAML::Node of the manifests parsed YAML file/text
     * @param archive a pointer to the archive which contains this manifest (or null-ptr if parsed from a file).
     * @return PKG_SUCCESS on success, otherwise a PKG_ERR_* code describing the parse failure
     */
    pkg_error_e processPackageManifest(YAML::Node &manifest, mz_zip_archive *archive);

    /**
     * Opens and parses the manifest from a standalone (non-archived) manifest file.
     * @param manifest_file path to the manifest YAML file
     * @return PKG_SUCCESS on success, otherwise a PKG_ERR_* code describing the failure
     */
    pkg_error_e processPackageManifest(const std::string &manifest_file);

    /**
     * Performs any necessary cleanup of memory, file handles, or temporary files after all tasks associated with a firmware package have finished (or from an unrecoverable error).
     * @return PKG_SUCCESS on success, otherwise a PKG_ERR_* code describing the failure
     */
    pkg_error_e cleanupFirmwarePackage();

    void fwUpdate_handleLocalDevice();

};
#endif //SDK_ISFIRMWAREUPDATER_H
