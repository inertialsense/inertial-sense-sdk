/**
 * @file FirmwareUpdate.h
 * @brief On-wire DID_FIRMWARE_UPDATE packet protocol: message types, session/status codes, and
 *        the packed wire structs, plus the FirmwareUpdateBase/Device/Host class hierarchy that
 *        implements the chunked-transfer state machine described in the comment block below.
 *
 * @author Kyle Mallory on 7/26/23.
 * @copyright Copyright (c) 2023-2026 Inertial Sense, Inc. All rights reserved.
 */

#ifndef IS_FIRMWAREUPDATE_H
#define IS_FIRMWAREUPDATE_H

#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <string>
#include <deque>

#include "ISConstants.h"
#include "ISUtilities.h"
#include "core/msg_logger.h"

#ifdef __cplusplus
#include <string>
#include <any>

#include "util/md5.h"

extern "C" {
#endif

namespace fwUpdate {

    /** (DID_FIRMWARE_UPDATE) */

/*
 * The firmware_update DID type is an exchange of state and data that can be used to perform an update of a remote device's firmware
 *
 * Each packet defines a target.  Targets are hard-coded but follow a pattern, < 0xFF is Inertial-Sense, > 0xFF is 3rd-party.
 * High-nibble of LSB specifies the product, while the Low-nibble specifies a mask for which (1-4) devices to update.  Using a mask for the device allows
 * simultaneous updates of multiple, similar devices (ie, TARGET_SONY_CXD5610__1 | TARGET_SONY_CXD5610__2 can update both receivers from the same payload).
 *
 * It may become adventageous for a device to track the path (of ports) from which a request to update was received, thereby allowing for a more direct flow of
 * data between the target device and the host, without having to blindly forward data to all unknown ports.  This protocol is defined such that is should be
 * resilient to necessary changed to support this functionality, without adverse impacts on the performance or complexity of this subsystem.
 *
 * In addition to sending the actual firmware image over the wire, there are a few mechanisms to support efficient (and hopefully fast) updates to multiple devices
 * at the same time. However, care must be taken not to perform a reset of a device which is an intermediary relay (an upstream relay) to another device, since this
 * could impact communications to those downstream devices.  For example, don't reset the IMX if you're also in the process of updating the GPX and GNSS receivers.
 * The protocol is robust enough that it should be able to recover but it is strongly discouraged. Ideally, if updating multiple targets, wait until all targets have
 * finished, and received confirmation of the update being written, and then perform resets of all devices.
 *
 * The general flow of messages, when performing an update should look similar to the following (note that some devices may differ slightly):
 *
 *   Prior to the host PC sending the REQ_UPDATE message, it generates a random session-id, and specified the target slot for the GPX (1). It also populates the file
 *   size of the firmware image, specifies the session_chunk_size (the size of each transmitted chunk), and finally an MD5 hash for the entire transmitted firmware.
 *
 *   A REQ_UPDATE is sent from the host to a specific target device (ie, GPX on IG-2). Any device which receives the message is expected to forward the message to all
 *   connected ports on the device (ie, IMX receives on USB, and will resend on SER0, SER1, SER2, and on SPI (if configured)). It will NOT resend the same message BACK
 *   to the USB port.  In the IG-2, the GPX is connected on the SER0, so it will receive it on this port.  The GPX will accept both GPX and Sony GNSS messages. Since
 *   this message is for the GPX directly, it will be processed internally, and WILL NOT be forward onto any of its other ports (the GPX is the target).
 *
 *   On reception by the GPX, the GPX will respond with a RPL_UPDATE message, with the name session_id in the original message, the number of chunks that it will expect
 *   from the host (firmware size / session_chunk_size). If there are no issues with the request, the status will be set to GOOD_TO_GO.
 *
 *   Once the host receives the GOOD_TO_GO response, it will begin sending, without interruption, multiple UPDATE_CHUNK messages, in sequential, contiguous order, using
 *   the same target_device and session_id, and with incrementing chunk_id's for each message. It is assumed that as long as there is NO RESPONSE to an UPDATE_CHUNK
 *   message, that reception of that message was good, and the host will continue to send the next chunk until all chunks have been sent.
 *
 *   On the target device, when an UPDATE_CHUNK message is received, if the session id matches the session made in the original REQ_UPDATE, and the chunk_id matches the
 *   next EXPECTED chunk_id, then the chunk is written into NVME/Flash space, and an internal MD5 checksum is fed the data from the chunk. Note that the IS protocol has a
 *   higher-level mechanism to calculate/test a packet-level checksum to ensure data integrity of each message/packet.  If the session id is different, the device wil
 *   ignore the message entirely. Optionally, the device may respond with a REQ_RESEND_CHUNK to the host (it MUST make the request with the original, expected session id).
 *
 *   In the event that there is a failure to receive an UPDATE_CHUNK by the device, either due to a timeout or receiving a chunk out of sequence, the device should
 *   issue back to the host, a REQ_RESEND_CHUNK message, indicating the chunk id and the reason for the resend. Upon receiving a REQ_RESEND_CHUNK, a transmitting host will
 *   finish sending any chunk message in progress, and still stop sending any further chunks from the current sequence.  At this point, the host should resume sending a
 *   new continuous stream of UPDATE_CHUNK messages, starting with the requested id and continuing sequentially and contiguously from that id.
 *
 *   At ANY time during the update process, the device may send an UPDATE_PROGRESS message, which provides information about the status of the Update process. The message
 *   should include a chunk/total_chunk indicating, at the time the message was sent, the progress received, as well as a string message that can be displayed by the host
 *   PC to communicate status.
 *
 * From a functional standpoint, this module in comprised of 2 systems, an SDK interface, and a device interface. The SDK interface is used by the Host PC and associated
 * tool (EvalTool, cltool, etc) to initiate a request for and perform a firmware update. The device interface is instantiated on the device, and it called anytime a
 * DID_FIRMWARE_UPDATE message is received by the device, and is responsible for processing that message if it is the intended recipient, or to notify the calling interface
 * if it is not the intended target. NOTE: it is the role of the calling class to forward the incoming message to other ports, in the event that this device is not the
 * target. This is because the Device interface has no knowledge of the available ports on the specific device, as it is intended to be as device agnostic as possible.
 *
 * Note that this class/interface does not concern itself with device-specific functionality, such as managing the internal state of the device specific update mechanism,
 * nor does it deal with the actual mechanism for writing the firmware to flash.  This interface does offer a mechanism to ensure that the entirety of the firmware image
 * is transmitted correctly (hence MD5 checksum and a retry mechanism), but it does not attempt to validate the viability of the firmware image, or perform security checks
 * such as signing verification or decryption, etc. These are generally reserved for the specific device's implementation (typically OS specific) and its bootloader.
 *
 * HOW TO USE (Device):
 *   Instantiate a new FirmwareUpdateDevice() object, by passing the target ID for this device, and a pair of callback methods.  The first is the callback used to start
 *   the state machine to initiate the device for a firmware update.  The second callback is used when a valid CHUNK is received, which needs to be written to NVME/Flash.
 *
 */

    /**
     * Progress-report callback for a single upload/verify step.
     * @param obj implementation-specific context object identifying the caller
     * @param percent completion percentage (0-100) of the current step
     * @param stepName human-readable name of the current step
     * @param stepNo the index of the current step
     * @param totalSteps the total number of steps
     * @return IS_OP_OK to continue, or an error to abort
     */
    typedef is_operation_result (*pfnProgressCb)(const std::any& obj, float percent, const std::string& stepName, int stepNo, int totalSteps);

    /**
     * Status/log message callback.
     * @param obj implementation-specific context object identifying the caller
     * @param level the severity of the message (one of eLogLevel)
     * @param infoString a printf-style format string
     * @param ... format arguments for infoString
     */
    typedef void (*pfnStatusCb)(const std::any& obj, eLogLevel level, const char* infoString, ...);


#define FWUPDATE__MAX_CHUNK_SIZE   512                                  //!< maximum number of firmware-image bytes carried in a single UPDATE_CHUNK message.
//   The transport would allow 1024 -- this plus 92 bytes of overhead has to fit ISB_MAX_PKT_BODY_SIZE
//   (MAX_MSG_SIZE_ISB 2048, less packet overhead) -- and the negotiation degrades safely, since a
//   device built against a smaller value answers REQ_UPDATE with ERR_MAX_CHUNK_SIZE and the host
//   halves and retries. 512 is not a protocol limit but a measured one: at 1024 the resulting
//   1116-byte payloads are dropped often enough on the host-to-IMX-to-GPX path (8 lost chunks in
//   1920, against none at 512) that the backoff each loss triggers costs more than halving the
//   round trips saves. Measured on an IG2: 66s at 1024 against 52s at 512.
#define FWUPDATE__MAX_PAYLOAD_SIZE (FWUPDATE__MAX_CHUNK_SIZE + 92)       //!< maximum total payload_t size (chunk data plus header/message overhead)

    static constexpr uint32_t TARGET_TYPE_MASK = 0x0000FFF0;  //!< mask isolating a target_t's base product/type bits, stripping instance and protocol flags
    static constexpr uint32_t TARGET_DFU_FLAG  = 0x80000000;  //!< bit 31: target is addressed via the USB DFU bootloader protocol
    static constexpr uint32_t TARGET_ISB_FLAG  = 0x40000000;  //!< bit 30: target is addressed via the legacy ISB (Inertial Sense Bootloader) protocol
    static constexpr uint32_t TARGET_SMP_FLAG  = 0x20000000;  //!< bit 29: target is addressed via the SMP (Simple Management Protocol / MCUmgr) bootloader protocol

    /**
     * Identifies the device (and, for multi-instance targets, the specific instance/mask) a
     * fwUpdate message is directed to. Values < 0xFF are Inertial-Sense products; > 0xFF are
     * 3rd-party. The high nibble of the low byte selects the product; the low nibble is a mask
     * selecting which of up to 4 identical devices to address (e.g. TARGET_SONY_CXD5610__1 |
     * TARGET_SONY_CXD5610__2 updates both receivers with one payload). TARGET_DFU_FLAG/
     * TARGET_ISB_FLAG/TARGET_SMP_FLAG mark which bootloader protocol addresses that target.
     */
    enum target_t : uint32_t {
        TARGET_HOST = 0x00,                                    //!< the controlling host PC/application itself (not a remote device)

        TARGET_IMX5 = 0x10,                                     //!< IMX-5 IMU/INS module
        TARGET_DFU_IMX5 = (TARGET_DFU_FLAG | TARGET_IMX5),       //!< IMX-5, addressed via USB DFU
        TARGET_ISB_IMX5 = (TARGET_ISB_FLAG | TARGET_IMX5),       //!< IMX-5, addressed via ISB (the IMX-5 ONLY supports ISB mode, not ISv2)

        TARGET_GPX1 = 0x20,                                     //!< GPX-1 GNSS/positioning module
        TARGET_DFU_GPX1 = (TARGET_DFU_FLAG | TARGET_GPX1),       //!< GPX-1, addressed via USB DFU
        TARGET_SMP_GPX1 = (TARGET_SMP_FLAG | TARGET_GPX1),       //!< GPX-1, addressed via SMP

        TARGET_IMX6 = 0x30,                                     //!< IMX-6 IMU/INS module
        TARGET_DFU_IMX6 = (TARGET_DFU_FLAG | TARGET_IMX6),       //!< IMX-6, addressed via USB DFU
        TARGET_SMP_IMX6 = (TARGET_SMP_FLAG | TARGET_IMX6),       //!< IMX-6, addressed via SMP

        TARGET_UBLOX = 0x110,                 //!< u-blox GNSS receiver, model-agnostic (base target; use a masked variant to address a specific instance)
        TARGET_UBLOX__1 = 0x111,              //!< u-blox GNSS receiver, instance 1
        TARGET_UBLOX__2 = 0x112,              //!< u-blox GNSS receiver, instance 2
        TARGET_UBLOX__ALL = 0x11F,            //!< u-blox GNSS receiver, all instances (mask covering both)

        TARGET_SONY_CXD5610 = 0x120,          //!< Sony CXD5610 GNSS receiver (base target; use a masked variant to address a specific instance)
        TARGET_SONY_CXD5610__1 = 0x121,       //!< Sony CXD5610 GNSS receiver, instance 1
        TARGET_SONY_CXD5610__2 = 0x122,       //!< Sony CXD5610 GNSS receiver, instance 2
        TARGET_SONY_CXD5610__ALL = 0x12F,     //!< Sony CXD5610 GNSS receiver, all instances (mask covering both)

        TARGET_SEPTENTRIO = 0x130,            //!< Septentrio GNSS receiver

        TARGET_NOVATEL = 0x140,               //!< NovAtel OEM7/OEM8 GNSS receiver

        TARGET_MAXNUM,                        //!< sentinel; must be last among assigned target values
        TARGET_UNKNOWN = 0xFFFFFFFF,          //!< target has not been identified / is invalid
    };

    /** Identifies the kind of DID_FIRMWARE_UPDATE message a payload_t carries (see msg_header_t::msg_type). */
    enum msg_types_e : uint32_t {
        MSG_UNKNOWN = 0,            //!< an unknown or undefined message type.
        MSG_REQ_RESET = 1,          //!< a host is requesting that the device perform a reset.
        MSG_RESET_RESP = 2,         //!< response to the requesting host, that a reset was performed (but not guarantee that it was successful).
        MSG_REQ_UPDATE = 3,         //!< a host is requesting that the device enter update mode -- initiates the state-machine that readies the target to receive an update (see msg_data_t::req_update).
        MSG_UPDATE_RESP = 4,        //!< communicates back to the host that the device is ready to update (in bootloader mode, etc) (the state machine has finished setup and is ready for data).
        MSG_UPDATE_CHUNK = 5,       //!< this message contains data which is a portion of the new firmware.  The chnk_id, and num_chunks represent the location of the payload within the overall firmware image
        MSG_UPDATE_PROGRESS = 6,    //!< this is a message sent back to the host at regular intervals to communicate to the user the status of the update process.  This message can be sent at any time
        MSG_REQ_RESEND_CHUNK = 7,   //!< sent by the device back to the host to request that a chunk be resent (checksum/sequence error, etc); host MUST resend that chunk and all that follow, in order.
        MSG_UPDATE_DONE = 8,        //!< sent when the device has finished receiving chunks (success or failure, via an included status); invalidates the session_id -- a new session is required to retry.
        MSG_REQ_VERSION_INFO = 9,   //!< this message is sent by the host to request information about the current target's firmware
        MSG_VERSION_INFO_RESP = 10, //!< this message is the response from a device, which details the target devices hardware and firmware version and also firmware build info.
    };

    /**
     * Status/error code for a firmware update session, reported by both host and device sides
     * (see FirmwareUpdateHost::fwUpdate_getSessionStatus() / FirmwareUpdateDevice equivalent).
     * Values >= 0 are non-error session states progressing toward FINISHED; negative values are
     * errors, all of which return the session to NOT_STARTED after a short timeout.
     */
    enum update_status_e : int16_t {
        FINISHED = 5,               //!< indicates that all operations are completed and device reports success (generally ready for a reset)
        FINALIZING = 4,             //!< indicates that all chunks have been received, and checksum is valid, but still waiting on internal operations to complete
        IN_PROGRESS = 3,            //!< indicates that the update status has started, and at least 1 chunk has been sent, but more chunks are still expected
        READY = 2,                  //!< indicates that the update status has finished initializing and is waiting for the first chunk of firmware data
        INITIALIZING = 1,           //!< indicates that an update has been received, but the subsystem is waiting on completion of the bootloader or other back-end mechanism to initialize before data transfer can begin.
        NOT_STARTED = 0,            //!< indicates that the update process has not been initiated (it will fall back to this after an error, and a short timeout).
        ERR_INVALID_SESSION = -1,   //!< indicates that the requested session ID is invalid.
        ERR_INVALID_SLOT = -2,      //!< indicates that the request slot does not exist. Different targets have different number of slots which can be written to.
        ERR_NOT_ALLOWED = -3,       //!< indicates that writing to the requested slot is not allowed, usually due to security constrains such as a locked firmware, Read-Only FLASH, etc.
        ERR_NOT_ENOUGH_MEMORY = -4, //!< indicates that the requested firmware file size would exceed the available slot size.
        ERR_OLDER_FIRMWARE = -5,    //!< indicates that the new firmware is an older (or earlier) version, and performing this would result in a downgrade.
        ERR_MAX_CHUNK_SIZE = -6,    //!< indicates that the maximum chunk size requested in the original upload request is too large.  The host is expected to begin a new session with a smaller chunk size.
        ERR_TIMEOUT = -7,           //!< indicates that the update process timed-out waiting for data (either a request, response, or chunk data that never arrived)
        ERR_CHECKSUM_MISMATCH = -8, //!< indicates that the final checksum didn't match the checksum specified at the start of the process
        ERR_COMMS = -9,             //!< indicates that an error in the underlying comms system
        ERR_NOT_SUPPORTED = -10,    //!< indicates that the target device doesn't support this protocol
        ERR_FLASH_WRITE_FAILURE = -11,  //!< indicates that writing of the chunk to flash/nvme storage failed (this can be retried)
        ERR_FLASH_OPEN_FAILURE = -12,   //!< indicates that an attempt to "open" a particular flash location failed for unknown reasons.
        ERR_FLASH_INVALID = -13,    //!< indicates that the image, after writing to flash failed to validate.
        ERR_UPDATER_CLOSED = -14,   //!< indicates that the updater was closed/torn down while a session was active
        ERR_INVALID_IMAGE = -15,    //!< indicates that the specified image file is invalid; this can also be reported directly by the host if the image file is not found.
        ERR_INVALID_CHUNK = -16,    //!< indicates a repeated failure to deliver the correct chunk id or size
        ERR_INVALID_TARGET = -17,   //!< indicates that the target is invalid - this could mean that the target 'index' doesn't exist, or that the target + target_flags are unsupported, etc.
        ERR_INTERRUPTED = -18,      //!< indicates that the process was artificially interrupted (by the user, etc), and not from an internal error condition
        ERR_UNKNOWN = -19,          //!< indicates an unknown error, this should *always* be the last (lower) value
        // TODO: IF YOU ADD NEW ERROR MESSAGES, don't forget to update fwUpdate::status_names, and fwUpdate_getStatusName()
    };

    /** Why the device is requesting a chunk be resent (see msg_data_t::req_resend). Informational only -- the resend behavior is the same regardless of reason. */
    enum resend_reason_e : int16_t {
        REASON_NONE = 0,            //!< no reason given / not applicable
        REASON_INVALID_SEQID = 1,   //!< the last received chunk was out of order, so we're requesting the correct chunk id.
        REASON_WRITE_ERROR = 2,     //!< there was an error writing the data to FLASH (perhaps it took too long?)
        REASON_INVALID_SIZE = 3,    //!< unless the chunk id is the last chunk, the size of the chunk should always be the negotiated session_chunk_size;
        REASON_TOO_FAST = 4,        //!< the device cannot take data this fast; the host should pace itself. See CHUNK_ID_PAUSE.
    };

    /**
     * Chunk id meaning "stop sending until told otherwise", valid only with REASON_TOO_FAST.
     *
     * Flow control. A device that buffers chunks can fill up while it works through what it has, and
     * the only answer available to it otherwise is to refuse each arriving chunk -- which the host
     * resends immediately, so a device that is merely busy gets hammered instead of given room. With
     * this the device can ask for a pause and lift it when it is ready: a REQ_RESEND_CHUNK carrying
     * REASON_TOO_FAST and this chunk id suspends sending indefinitely, and any later
     * REQ_RESEND_CHUNK with a real chunk id resumes from there.
     *
     * REASON_TOO_FAST with a real chunk id is the milder form: send that chunk next, but wait a moment
     * first.
     */
    static const uint16_t CHUNK_ID_PAUSE = 0xFFFF;

    /** How long a host waits after a REASON_TOO_FAST naming a real chunk, before sending it. */
    static const uint32_t FLOW_CONTROL_DELAY_MS = 20;

    /** Bitmask flags controlling how a device reset is performed (see msg_data_t::req_reset, fwUpdate_requestReset()/fwUpdate_performReset()). */
    enum reset_flags_e : uint16_t {
        RESET_SOFT = 0,             //!< typically, a software reset (start the program over, but don't remove power or clear RAM)
        RESET_HARD = 1,             //!< bit 0: a hard reset, in which the device is power-cycled; this may not always be possible since generally software on a device can't remove its own power
        RESET_INTO_BOOTLOADER = 2,  //!< bit 1: indicates that the device should reset into the bootloader (this may not always be possible)
        RESET_CONFIG = 4,           //!< bit 2: indicates that the device should clear its configuration before performing the reset (Ie, factory restart?)
        RESET_UPSTREAM = 8,         //!< bit 3: indicates that this device should reset all of its upstream devices, in addition to itself
        RESET_INTO_APPLICATION = 16,//!< bit 4: leave any loader/bootloader the device is sitting in and run its application (the counterpart of RESET_INTO_BOOTLOADER)
    };

    /** Bit positions within image_flagsMask_e / msg_data_t::req_update.image_flags. */
    enum image_flagsPos_e : uint8_t {
        IMG_FLAG_POS__imageNotEncrypted = 0,  //!< bit 0: position of bit that informs firmware that sony image is not encrypted
        IMG_FLAG_POS__useAlternateMD5 = 7,     //!< bit 7: position of bit that informs firmware to use the alternate (obsolete) MD5 algorithm
    };

    /** Bitmask values for msg_data_t::req_update.image_flags, built from image_flagsPos_e bit positions. */
    enum image_flagsMask_e : uint8_t {
        IMG_FLAG_imageNotEncrypted = 0x01 << IMG_FLAG_POS__imageNotEncrypted,  //!< bit 0 set: informs firmware that sony image is not encrypted
        IMG_FLAG_useAlternateMD5 = 1 << IMG_FLAG_POS__useAlternateMD5          //!< bit 7 set: informs firmware to use the alternate (obsolete) MD5 algo
    };

    PUSH_PACK_1

    /** Per-message-type payload data for a DID_FIRMWARE_UPDATE packet; msg_header_t::msg_type selects the active member. */
    typedef union {
        struct {                     //!< requests that the target device perform a reset (see msg_types_e::MSG_REQ_RESET)
            uint16_t reset_flags;    //!< a reset_flags_e bitmask controlling how the reset is performed
        } req_reset;                 //!< payload for MSG_REQ_RESET

        struct {                    //!< a response to a reset request (usually this isn't sent, but sometimes, like asking a GNSS receiver to reset, it could send back a reply, since that doesn't originate on the GNSS receiver).
            target_t target;        //!< responding target
            uint16_t status;        //!< response status (0 == success)
        } rpl_reset;                 //!< payload for MSG_RESET_RESP

        struct {
        } req_version;              //!< requests the version info for the target device

        struct {
            uint16_t session_id;    //!< random 16-bit identifier used to validate the data stream. This should be regenerated for each REQUEST_UPDATE
            uint8_t image_slot;     //!< a device-specific "slot" which is used to target specific files/regions of FLASH to update, ie, the Sony GNSS receiver has 4 different firmware files, each needs to be applied in turn. If the 8th (MSB) bit is raised, this is treated as a "FORCE"
            uint8_t image_flags;    //!< flags for update (see image_flagsMask_e)
            uint32_t file_size;     //!< the total size of the entire firmware file
            uint16_t chunk_size;    //!< the maximum size of each chunk
            uint16_t progress_rate; //!< the rate (millis) at which the device should publish progress reports back to the host.
            md5hash_t md5_hash;     //!< the md5 hash for the original firmware file.  If the delivered MD5 hash doesn't match this, after receiving the final chunk, the firmware file will be discarded.
        } req_update;                //!< payload for MSG_REQ_UPDATE

        struct {
            uint16_t session_id;    //!< random 16-bit identifier used to validate/associate the data stream.
            uint16_t totl_chunks;   //!< the total number of chunks that are necessary to transmit the entire firmware file
            update_status_e status; //!< a status code (OK, ERROR, etc). Any error reported invalidates the session_id, and a new request with a new session_id must be made
        } update_resp;               //!< payload for MSG_UPDATE_RESP

        struct {
            uint16_t session_id;    //!< random 16-bit identifier used to validate/associate the data stream.
            uint16_t chunk_id;      //!< the chunk number identifying this portion of the firmware
            uint16_t data_len;      //!< the number of bytes of accompanying data
            uint8_t data;           //!< the first byte of data (cast to a uint8_t * to access the rest...)
        } chunk;                     //!< payload for MSG_UPDATE_CHUNK

        struct {
            uint16_t session_id;    //!< random 16-bit identifier used to validate/associate the data stream.
            uint16_t chunk_id;      //!< the chunk number identifying this portion of the firmware which should be resent
            resend_reason_e reason; //!< an indicator of why this chunk was requested. This is optional, but is useful for debugging purposes. Regardless of the reason, the requested chunk, and all subsequent chunks must be resent.
        } req_resend;                //!< payload for MSG_REQ_RESEND_CHUNK

        struct {
            uint16_t session_id;    //!< random 16-bit identifier used to validate/associate the data stream.
            update_status_e status; //!< the current status of the session, from the device standpoint (only devices send the progress message)
            uint16_t num_chunks;    //!< the number of chunks which have so far been received by the device, in sequential, contiguous order.  Ie, this is only the number of received VALID and processed chunks.
            uint16_t totl_chunks;   //!< the total number of chunks which the device is expecting from the host
            uint8_t msg_level;      //!< a numerical indication of the criticality of this message, 0 being the highest. Best practive is to associate syslog type levels here (CRITICAL, ERROR, WARN, INFO, DEBUG, etc).
            uint8_t msg_len;        //!< the length of the following string (in bytes)
            uint8_t message;        //!< an arbitrary human-readable string, that is intended to be consumed by the user to give status about the update process
        } progress;                  //!< payload for MSG_UPDATE_PROGRESS

        struct {
            uint16_t session_id;    //!< random 16-bit identifier used to validate/associate the data stream.
            update_status_e status; //!< a status code (OK, ERROR, etc). Any error reported invalidates the session_id, and a new request with a new session_id must be made
        } resp_done;                 //!< payload for MSG_UPDATE_DONE

        struct {
            target_t resTarget;     //!< the target identifier of the responding device (for which this data represents)
            uint32_t serialNumber;  //!< the serial number of the host, or controlling device (return the IMX SN if querying the IMX's Accelerometer, for example)
            uint8_t hdwRunState;    //!< the devices run-state; Application, Bootloader, etc
            uint8_t hardwareType;   //!< hardware identifier
            uint8_t hardwareVer[3]; //!< Hardware version
            uint8_t hardwareVariant;//!< Hardware variant
            uint8_t firmwareVer[4]; //!< Firmware (software) version

            uint8_t buildHash[4];   //!< Git hash
            uint32_t buildNumber;   //!< Build number

            uint8_t buildType;      //!< Build type (0=production, 'c'=release candidate, 'b'=beta, 'a'=alpha, 'd'=developer, '^'=dirty)
            uint8_t buildYear;      //!< Build date year - 2000
            uint8_t buildMonth;     //!< Build date month
            uint8_t buildDay;       //!< Build date day

            uint8_t buildHour;      //!< Build time hour
            uint8_t buildMinute;    //!< Build time minute
            uint8_t buildSecond;    //!< Build time second
            uint8_t buildMillis;    //!< Build time millisecond

            uint8_t buildFlags;     //!< Build flags (preserves debug/dirty and related build-state flags)
        } version_resp;              //!< payload for MSG_VERSION_INFO_RESP

    } msg_data_t;

    /** Fixed-size header prefixing every DID_FIRMWARE_UPDATE payload_t. */
    typedef struct {
        target_t target_device;     //!< the target type and instance which this message is intended for
        msg_types_e msg_type;       //!< msg_type enum used to indicate how to parse the subsequent data in this message
    } msg_header_t;

    /** A complete DID_FIRMWARE_UPDATE message: header plus the msg_type-selected payload data. */
    typedef struct {
        msg_header_t hdr;           //!< identifies the target and message type
        msg_data_t data;            //!< the actual message data
    } payload_t;

    POP_PACK

//    typedef int (*start_update_fn)(uint16_t); // a call-back function that is used to notify the application that an update has been requested.
//    typedef int (*write_chunk_fn)(uint16_t, uint16_t len, uint8_t* data); // a call-back function that is used to perform the writing of a chunk of data to NVME/Flash.
//    typedef int (*finish_update_fn)(); // a call-back function that is used to notify the application that the update is finished writing.
//    typedef int (*reset_mcu_fn)();  // a call-back function that is used to notify the application to perform a reset of the target device.

    /**
     * FirmwareUpdateBase provides base abstract-class functionality for all FirmwareUpdate functionality, such as parsing of packets, MD5 checksum
     * calculations, etc.
     */
    class FirmwareUpdateBase {
    public:

        static const size_t MaxChunkSize = FWUPDATE__MAX_CHUNK_SIZE;      //!< maximum number of firmware-image bytes carried in a single UPDATE_CHUNK message
        static const size_t MaxPayloadSize = FWUPDATE__MAX_PAYLOAD_SIZE;  //!< maximum total payload_t size (chunk data plus header/message overhead)

        /**
         * Packs a byte buffer that can be sent out onto the wire, using data from a passed payload_t.
         * Note that this results in at least one copy, and possibly multiple assignments. Where possible, you
         * should opt to cast the payload directly into a uint8_t pointer and use directly. This is not always
         * possible (particularly with strings/chunk data).
         * @param buffer the destination buffer to pack into
         * @param max_len the size of buffer, in bytes
         * @param payload the message to pack
         * @param aux_data auxiliary data (e.g. chunk bytes) to append after the fixed payload, or nullptr if none
         * @return the number of bytes written to buffer, or a negative value on error (e.g. buffer too small)
         */
        static int fwUpdate_packPayload(uint8_t* buffer, int max_len, const payload_t& payload, const void *aux_data= nullptr);

        /**
         * Unpacks a DID payload byte buffer (from the comms system) into a firmware_update payload_t struct
         * Note that this results in at least one copy, and possibly multiple assignments. Where possible, you
         * should opt to cast the pointer into a payload_t, and use directly, but that isn't always possible.
         * @param buffer a pointer to the start of the byte buffer containing the raw data
         * @param buf_len the number of bytes the unpack from the byte buffer
         * @param payload the payload_t struct that the data will be unpacked into.
         * @param aux_data if non-null, receives any auxiliary data (e.g. chunk bytes) following the fixed payload
         * @param max_aux the size of aux_data, in bytes
         * @return the number of bytes consumed from buffer on success, or a negative value on error
         */
        static int fwUpdate_unpackPayload(const uint8_t* buffer, int buf_len, payload_t& payload, void *aux_data= nullptr, uint16_t max_aux= 0);

        /**
         * maps a DID payload byte buffer (from the comms system) into a fwUpdate::payload_t struct, and extracts aux_data if any.
         * @param buffer a pointer to the raw byte buffer
         * @param payload a double-pointer which on return will point to the start of the buffer (this is a simple cast)
         * @param aux_data a double-pointer which on return will point to any auxilary data in the payload, or nullptr if there is none
         * @return returns the total number of bytes in the packet, including aux data if any
         */
        static int fwUpdate_mapBufferToPayload(const uint8_t *buffer, payload_t** payload, void** aux_data);

        /**
         * Returns the string representation of the passed status
         * @param status the status to look up
         * @return a constant char * to a string representing the specified status
         */
        static const char *fwUpdate_getStatusName(update_status_e status);

        /**
         * Returns a human-friendly string describing the update status, used for UIs
         * @param status the status to look up
         * @return a constant char * to a string representing the specified status
         */
        static const char *fwUpdate_getNiceStatusName(update_status_e status);

        /**
         * Returns the string representation of the passed target
         * @param target the target to look up
         * @return a constant char * to a string representing the specified target
         */
        static const char *fwUpdate_getTargetName(target_t target);

        /**
         * Returns the "Type" portion of the specified target_t, stripping out target flags, and index identifiers.
         * ie, passing TARGET_DFU_IMX5 would return TARGET_IMX5; passing TARGET_SONY_CXD5610__ALL returns TARGET_SONY_CXD5610.
         * @param target the original target type
         * @return the base target type
         */
        target_t fwUpdate_getTargetType(target_t target) { return (target_t)((uint32_t)target & TARGET_TYPE_MASK); };

        /**
         * This method is primarily used to perform routine maintenance, like checking if the init process is complete, or to give out status update, etc.
         * Called with each messages that is received/processed.  Can optionally be called manually, typically at a regular interval. If you don't call
         * fwUpdate_step() things should still generally work, but state advancement may stall if there is no received message (for example, after all
         * messages have been sent by the remote).
         * @param msg_type the last received msg_type that was received.  If you are calling this method manually (from a timer, etc) pass in MSG_UNKNOWN.
         * @param processed indicates whether the received message was successfully processed after being received (this is usually the return value from
         *  fwUpdate_handleXXXX() functions).
         * @return false _suggests_ that the step couldn't complete in some way or another, perhaps because there was no processed messages, or that the
         *  is in an invalid state, etc.  Otherwise, return true. This result is primarily informational, and should not effect any downstream functionality
         *  or prevent (or indicate) a failure of the firmware update engine.
         */
        virtual bool fwUpdate_step(msg_types_e msg_type = MSG_UNKNOWN, bool processed = false) = 0;

    protected:
        uint8_t build_buffer[FWUPDATE__MAX_PAYLOAD_SIZE];       //!< workspace for packing/unpacking payload messages
        uint32_t last_message = 0;                              //!< the time (millis) since we last received a payload targeted for us.
        uint32_t timeout_duration = 20000;                      //!< the number of millis without any messages, by which we determine a timeout has occurred.  TODO: Should we prod the device (with a required response) at regular multiples of this to effect a keep-alive?
        uint32_t resend_count = 0;                              //!< the number of times a request was sent/received to resend a chunk. This provides an error rate mechanism; Ideal is < 1% of total packets.
        bool pause_requested = false;                           //!< device side: the next auto-retry should ask the host to pause (see fwUpdate_requestChunkPause())
        bool slowdown_requested = false;                        //!< device side: the next auto-retry should ask the host to send more slowly (see fwUpdate_requestSlowdown())

        /**
         * Device side: the host has been asked to hold and has not been resumed yet.
         *
         * A hold does not take effect instantly -- whatever the host had already put on the wire
         * still arrives, ahead of the chunk this device is waiting for. Those are not a fault and
         * must not be answered with REASON_INVALID_SEQID: a host that adapts its pace treats any
         * non-NONE resend as a rate complaint and slows down for a sequence error that never
         * happened. The resume names the chunk to continue from, so they can simply be dropped.
         */
        bool chunks_held = false;

        /**
         * The chunk id of the most recent resend/resume request, and how many out-of-sequence chunks
         * have been dropped since it was sent. CHUNK_ID_PAUSE means no request is outstanding; the
         * pause form is never recorded here, because it names no chunk.
         *
         * Stragglers keep arriving for a round trip after a resume, so clearing chunks_held is not
         * on its own enough to stop them being reported as sequence errors. A request for the wanted
         * chunk is already on the wire, and sending it again changes nothing -- except to the host,
         * to which each one reads as a fresh fault.
         *
         * The count bounds that silence. If the wanted chunk is itself lost, the request has to be
         * repeated or the transfer stalls with neither side speaking: the host would keep sending
         * chunks that keep being dropped, refreshing the very timeout that would otherwise recover.
         * The bound is well above any plausible in-flight window, so it only comes into play when a
         * request genuinely needs repeating.
         */
        static const uint8_t MAX_DROPPED_STRAGGLERS = 16;
        uint16_t resend_pending_id = CHUNK_ID_PAUSE;
        uint8_t resend_stragglers = 0;

        target_t session_target = TARGET_HOST;                  //!< the target device this session is communicating with
        update_status_e session_status = NOT_STARTED;           //!< last known state of this session
        uint16_t session_id = 0;                                //!< the current session id - all received messages with a session_id must match this value.  O == no session set (invalid)
        uint16_t session_chunk_size = 0;                        //!< the negotiated maximum size for each chunk.
        uint16_t session_total_chunks = 0;                      //!< the total number of chunks for the given image size
        uint32_t session_image_size = 0;                        //!< the total size of the image to be sent
        uint16_t session_progress_rate = 250;                   //!< the number of milliseconds between progress updates
        uint8_t session_image_slot = 0;                         //!< the "slot" to which this image will be written in the flash
        uint8_t session_image_flags = 0;                        //!< additional flags to be communicated to the device for special processing
        md5hash_t session_md5 = { };                            //!< the md5 of the firmware image
        md5Context_t md5Context = { };                          //!< context used internally for building MD5 hashes

        FirmwareUpdateBase();
        virtual ~FirmwareUpdateBase() = default;

        /**
         * packages and sends the specified payload, including any auxillary data.
         * Note that the payload must already specify the amount of aux data the be included.
         * @param payload the message to send
         * @param aux_data the auxillary data to include, or nullptr if none.
         * @return true if the specified payload was successfully sent, otherwise false
         */
        bool fwUpdate_sendPayload(fwUpdate::payload_t& payload, void *aux_data= nullptr);

        /**
         * Virtual function that must be implemented in the concrete implementations, responsible for writing buffer out to the wire (serial, or otherwise).
         * @param target a reference to the target for which this data is intended
         * @param buffer the data to send
         * @param buff_len the number of bytes in buffer
         * @return true if the buffer was sent to the target device, otherwise false
         */
        virtual bool fwUpdate_writeToWire(target_t target, uint8_t* buffer, int buff_len) = 0;

        /**
         * Sets the duration (in milliseconds) which will trigger a Timeout status if a session has been started, but no further communications has been received for this target (host or device).
         * @param timeout the new timeout duration, in milliseconds
         */
        void fwUpdate_setTimeoutDuration(uint32_t timeout) { timeout_duration = timeout; }

        /**
         * Returns the elapsed time since the last message was received by this target, meant for this target.  Use this value > timeoutDuration to detect a timeout condition.
         * @return the elapsed time, in milliseconds, since the last message was received
         */
        uint32_t fwUpdate_getLastMessageAge() { return current_timeMs() - last_message; }

        /**
         * Forces a reset of the last message time; this is useful when first starting a new session.
         */
        void fwUpdate_resetTimeout() { last_message = current_timeMs(); }

        /**
         * Formats a payload_t as a human-readable string, for logging/diagnostics.
         * @param payload the message to format
         * @return a newly-allocated string describing payload; caller takes ownership
         */
        static char* fwUpdate_payloadToString(const payload_t* payload);

    private:
        /**
         * returns the total size of the passed payload msg, including any variable length data included in the message.
         * @param payload the message to measure
         * @param include_aux if true, include any auxiliary (e.g. chunk) data following the fixed payload
         * @return the number of bytes that this entire message contains, including headers, etc.
         */
        static size_t fwUpdate_getPayloadSize(const payload_t* payload, bool include_aux= false);
    };

    /**
     * FirmwareUpdateDevice is a base abstract-class implementation of a device/target specific implementation, and provides the majority of common
     * functionality used by the API.
     *
     * Implementing classes should extend FirmwareUpdateDevice into a device-specific class, such as FirmwareUpdateGPX, which provides target-specific
     * mechanisms for persisting data, reading/writing to/from comm ports/interfaces, etc.
     */
    class FirmwareUpdateDevice : public FirmwareUpdateBase {
    public:
        /**
         * Creates a FirmwareUpdateDevice instance
         * @param target_id informs this instance which messages it should respond to.
         */
        explicit FirmwareUpdateDevice(target_t target_id);
        ~FirmwareUpdateDevice() override = default;

        /**
         * Called by the communications system anytime a DID_FIRMWARE_UPDATE is received.
         * @param msg_payload the contents of the DID_FIRMWARE_UPDATE payload
         * @return true if this message was consumed by this interface, or false if the message was not intended for us, and should be passed along to other ports/interfaces.
         *
         * Note: Internally, this method calls fwUpdate_step(), so even if you don't call fwUpdate_step(), but it can still operate with just inbound messages, but interval updates/etc won't run.
         */
        bool fwUpdate_processMessage(const payload_t& msg_payload);

        /**
         * Unpacks buffer into a payload_t and processes it; see fwUpdate_processMessage(const payload_t&).
         * @param buffer the raw received message buffer
         * @param buf_len the number of bytes in buffer
         * @return true if this message was consumed by this interface, or false if the message was not intended for us, and should be passed along to other ports/interfaces.
         */
        bool fwUpdate_processMessage(const uint8_t* buffer, int buf_len);

        /**
         * @return the target type for this instance.
         */
        target_t fwUpdate_getCurrentTarget() { return session_target; }

        /** @return the current/last update_status_e of this device's session */
        update_status_e fwUpdate_getSessionStatus() { return session_status; }

        /** @return the current session id, or 0 if no session has been started */
        uint16_t fwUpdate_getSessionID() { return session_id; }

        /** @return the fraction of chunks (0.0-1.0) that had to be resent, as an error-rate indicator */
        float fwUpdate_getResendRate() { return ((float)resend_count / (float)last_chunk_id); }

        /** @return the chunk id of the most recently received chunk, or -1 if none has been received yet */
        uint16_t fwUpdate_getLastChunkID() { return last_chunk_id; }

        /** @return the negotiated chunk size for this session */
        uint16_t fwUpdate_getChunkSize() { return session_chunk_size; }

        /** @return the total number of chunks negotiated for this session, determined by the image size */
        uint16_t fwUpdate_getTotalChunks() { return session_total_chunks; }

        /** @return the size (bytes) of the firmware image for this session */
        uint16_t fwUpdate_getImageSize() { return session_image_size; }

        /** @return the image slot this session is writing to */
        uint16_t fwUpdate_getImageSlot() { return session_image_slot; }



        //===========  Functions which MUST be implemented ===========//

        /**
         * Writes the requested data (usually a packed payload_t) out to the specified device.
         * Note that the implementation between a target and an actual interface is device-specific. In most cases,
         * for a Device-implementation, this will typically specify TARGET_HOST, which will direct back to the
         * controlling host.
         * @param target the target this message is directed to
         * @param buffer the encoded buffer to send
         * @param buff_len the number of bytes in the encoded buffer to send
         * @return true if the data was successfully sent to the underlying communication system, otherwise false
         */
        virtual bool fwUpdate_writeToWire(target_t target, uint8_t* buffer, int buff_len) override = 0;

        /**
         * Performs a system reset of various severity per reset_flags, (ie, RESET_SOFT by informing the OS/MCU to restart the system,
         * vs RESET_HARD, usually by pulling interfacing pins into the MCU either HIGH or LOW to force a reset state on the hardware).
         * Note that some systems may not always be able to respond with a success before the system is reset.
         * If a system is NOT able to perform a reset (ie UNSUPPORTED, etc), this MUST return false.
         * @param target_id the device to reset
         * @param reset_flags the severity/style of reset to perform (e.g. RESET_SOFT, RESET_HARD)
         * @return true if successful, otherwise false
         */
        virtual bool fwUpdate_performReset(target_t target_id, reset_flags_e reset_flags) = 0;

        /**
         * Internally called by fwUpdate_processMessage() when a REQ_VERSION_INFO message is received, to request version info for the target device.
         * This is to be implemented by the concrete class.  If the target/requested device can not provide version info, this should return false.
         * If this call returns false, the API will respond with a MSG_VERSION_INFO_RESP, with the message filled with 0xFF, indicating not-supported.
         * NOTE that this call is passed a reference to a const dev_info_t; the base-class provides the instance which is referenced. As the implementer
         * of this class, it is your responsibility to fill it with the appropriate data.
         * @param target_id the device whose version info is being requested
         * @param dev_info reference to a dev_info_t struct to fill with the version information to be returned back to the querying host
         * @return true if the message was received and parsed without error, false otherwise.
         */
        virtual bool fwUpdate_queryVersionInfo(target_t target_id, dev_info_t& dev_info) = 0;

        /**
         * Initializes the system to begin receiving firmware image chunks for the target device, image slot and image size.
         * @param msg the message which contains the request data, such as slot, file size, chunk size, md5 checksum, etc.
         * @return an update_status_e indicating the continued state of the update process, or an error. For fwUpdate_startUpdate
         * this should return "GOOD_TO_GO" on success.
         */
        virtual update_status_e fwUpdate_startUpdate(const payload_t& msg) = 0;

        /**
         * Writes data (of len bytes) as a chunk of a larger firmware image to the target and device-specific image slot, and with the specified offset
         * @param target_id the target id
         * @param slot_id the image slot, if applicable (otherwise 0).
         * @param offset the offset into the slot to write this chunk
         * @param len the number of bytes in this chunk
         * @param data the chunk data
         * @return an update_status_e indicating the continued state of the update process, or an error. For fwUpdate_writeImageChunk
         * this should return "WAITING_FOR_DATA" if more chunks are expected, or an error.
         */
        virtual update_status_e fwUpdate_writeImageChunk(target_t target_id, int slot_id, int offset, int len, uint8_t *data) = 0;

        /**
         * Validates and finishes writing of the firmware image; that all image bytes have been received, the md5 sum passed, and the device can complete the requested upgrade, and perform any device-specific finalization.
         * @param target_id the target_id
         * @param slot_id the image slot, if applicable (otherwise 0)
         * @param flags additional flags controlling finalization behavior
         * @return FINISHED if the update is complete, which is reported to the host at once; an error, which is also reported at once;
         * FINALIZING if the target is still completing the update, or IN_PROGRESS if it has not yet accepted all of the data. For
         * FINALIZING and IN_PROGRESS nothing is reported here, and the implementation reports FINALIZING, or its verdict, when it knows.
         */
        virtual update_status_e fwUpdate_finishUpdate(target_t target_id, int slot_id, int flags) = 0;


    protected:
        /**
         * This is an internal method used to send an update message to the host system regarding the status of the update process.
         * This message only includes the number of chunks sent, and the total expected (sufficient for a percentage).
         * @return true if the message was sent, false if there was an error
         */
        virtual bool fwUpdate_sendProgress();

        /**
         * This is an internal method used to send an update message to the host system regarding the status of the update process
         * @param level the criticality/severity of this message (0 = Critical, 1 = Error, 2 = Warning, 3 = Info, 4 = Debug, etc)
         * @param message the actual message to be sent to the host
         * @return true if the message was sent, false if there was an error
         */
        virtual bool fwUpdate_sendProgress(int level, const std::string message);

        /**
         * This is an internal method used to send an update message to the host system regarding the status of the update process
         * This variation allows for printf-based string formatting
         * @param level the criticality/severity of this message (0 = Critical, 1 = Error, 2 = Warning, 3 = Info, 4 = Debug, etc)
         * @param message a printf-style format string
         * @param ... format arguments for message
         * @return true if the message was sent, false if there was an error
         */
        virtual bool fwUpdate_sendProgressFormatted(int level, const char *message, ...);

        /**
         * @return true if we have an active session and are updating.
         */
        bool fwUpdate_isUpdating();

        /**
         * @brief Notifies the host that the firmware update is complete for any reason, including an error.
         * This call does not generate a response or acknowledgement from the host.
         *
         * @param reason the specific reason the update was finished.
         * @param clear_session if true, causes the current session to be invalidated
         * @param reset_device if true, will call fwUpdate_performReset() after sending the message.
         * @return true if successfully sent, otherwise false.
         */
        bool fwUpdate_sendDone(update_status_e reason, bool clear_session, bool reset_device);

        /**
         * Internal method use to reinitialize the update engine.  This should clear the the current session_id, existing image data, running md5 sums, etc.
         * After calling this function, the subsystem must receive a REQ_UPDATE message to start to new session, etc.
         * This probably should be called after an update is finished, but is probably safest to call as the first step in a REQ_UPDATE.
         * @return true if the system was able to properly initialize, false if there was an error of something (you have a REAL problem in this case).
         */
        bool fwUpdate_resetEngine();

        /**
         * Internally called by fwUpdate_processMessage() when a REQ_UPDATE message is received.
         * @param payload the DID message
         * @return true if the message was received and parsed without error, false otherwise.
         *
         * NOTE, this function should call out and send an error status in the event of a failure.
         */
        bool fwUpdate_handleInitialize(const payload_t& payload);

        /**
         * Internally called by fwUpdate_processMessage() when a UPDATE_CHUNK message is received.
         * @param payload the DID payload
         * @return true if the chunk was received and processed without error, false otherwise.
         */
        bool fwUpdate_handleChunk(const payload_t& payload);

        /**
         * Internally called by fwUpdate_processMessage() when a REQ_RESET message is received, to reset the target MCU.
         * @param payload the DID message
         * @return true if the message was received and parsed without error, false otherwise.
         */
        bool fwUpdate_handleReset(const payload_t& payload);

        /**
         * Internally called by fwUpdate_processMessage() when a REQ_VERSION_INFO message is received, to request version info for the target device.
         * @param payload the DID message
         * @return true if the message was received and parsed without error, false otherwise.
         */
        bool fwUpdate_handleVersionInfo(const payload_t& payload);

        /**
         * Sends a REQ_RESEND_CHUNK message in response to receiving an invalid CHUNK message. This will ALWAYS send with the current session_id, and the last received chunk_id + 1;
         * @param reason for the resend
         * @return return true is a retry was sent, or false if a retry was not sent.  NOTE this is not an error, as a valid message will not send a retry.
         */
        bool fwUpdate_sendRetry(resend_reason_e reason);

        /**
         * Sends a REQ_RESEND_CHUNK naming a specific chunk, rather than the next expected one.
         *
         * The host honours whatever chunk id it is given, resending from there -- so this is also how a
         * device asks to go BACKWARDS, to a chunk it has already consumed but needs again.
         * @param chunk_id the chunk to resume from, or CHUNK_ID_PAUSE with REASON_TOO_FAST to suspend
         * @param reason why
         * @return true if the request was sent
         */
        bool fwUpdate_sendRetryFrom(uint16_t chunk_id, resend_reason_e reason);

        /**
         * Asks the host to stop sending chunks until fwUpdate_resumeChunks() lifts it.
         *
         * Call this from fwUpdate_writeImageChunk() when there is no room, and still return a
         * retryable status: the status is what stops the host advancing its chunk counter and hashing
         * bytes the device never stored, and this is what stops it retrying in a tight loop meanwhile.
         */
        void fwUpdate_requestChunkPause() { pause_requested = true; }

        /**
         * Asks the host to keep sending, but more slowly, and to work out how much more slowly itself.
         *
         * Call this from fwUpdate_writeImageChunk() instead of fwUpdate_requestChunkPause() when the
         * limit is a RATE rather than an event -- a fixed buffer draining at a fixed speed, as opposed
         * to a frame the device has to acknowledge before it can take the next. The host measures the
         * rate it actually achieved and paces every subsequent chunk to it, so one request buys a
         * sustained rate and the device is not consulted again per chunk. A pause, by contrast, costs a
         * device-to-host message every cycle and leaves the host's pace untouched.
         *
         * Which to use is a property of the device, not a preference: measuring an event-driven wait
         * would fold the acknowledgement into ms/chunk and ratchet the delay to its ceiling, while
         * pausing on a rate limit re-pays the round trip forever. A device with a knowable rate wants
         * this one.
         *
         * Still return a retryable status, for the same reason fwUpdate_requestChunkPause() does: the
         * status is what stops the host advancing its chunk counter and hashing bytes that were never
         * stored.
         */
        void fwUpdate_requestSlowdown() { slowdown_requested = true; }

        /**
         * Lifts a pause, resuming from @a chunk_id.
         * @param chunk_id the next chunk wanted; normally last_chunk_id + 1
         * @return true if the request was sent
         */
        bool fwUpdate_resumeChunks(uint16_t chunk_id) { return fwUpdate_sendRetryFrom(chunk_id, REASON_NONE); }

        /**
         * Validates that the provided session Id has not be used in the last 10 updates
         * @param sessionId the session Id to validate
         * @returns true if valid otherwise false.
         */
        bool fwUpdate_validateSessionId(uint16_t sessionId);

        static constexpr uint8_t MAX_SESSION_HISTORY = 10;   //!< the maximum number of session Ids to retain for historical purposes.
        uint16_t sessionHistory[MAX_SESSION_HISTORY] = {0};  //!< a history of the previously observed session ids.
        uint32_t progress_interval = 500;                    //!< the interval (ms) between progress updates; default sends at 2Hz.
        uint32_t nextProgressReport = 0;                     //!< the next system time (ms) at which a progress update should be sent
        int32_t last_chunk_id = -1;                          //!< the last received chunk id from a CHUNK message. -1 = no chunk yet received; the next received chunk must be 0.
    };

    /**
     * FirmwareUpdateHost is the SDK-side (controlling host PC) implementation of the
     * fwUpdate protocol: requests updates, sends image chunks, and processes responses/progress
     * from a remote target device.
     */
    class FirmwareUpdateHost : public FirmwareUpdateBase {
    public:
        /**
         * Creates a FirmwareUpdateSDK instance
         */
        FirmwareUpdateHost();
        virtual ~FirmwareUpdateHost() {};

        /**
         * Call this any time a DID_FIRMWARE_UPDATE is received by the comms system, to parse and process the message.
         * @param msg_payload the contents of the DID_FIRMWARE_UPDATE payload
         * @return true if this message was consumed by this interface, or false if the message was not intended for us, and should be passed along to other ports/interfaces.
         */
        bool fwUpdate_processMessage(const payload_t& msg_payload);

        /**
         * Unpacks buffer into a payload_t and processes it; see fwUpdate_processMessage(const payload_t&).
         * @param buffer the raw received message buffer
         * @param buf_len the number of bytes in buffer
         * @return true if this message was consumed by this interface, or false if the message was not intended for us, and should be passed along to other ports/interfaces.
         */
        bool fwUpdate_processMessage(const uint8_t* buffer, int buf_len);

        /**
         * Called by the host application to initiate a request by the SDK to update a target device.
         * @param target_id the target device to update
         * @param image_slot the "slot" on the target device which this image should be written to (device specific, if supported, otherwise 0)
         * @param image_flags an image_flagsMask_e bitmask of additional flags to communicate to the device
         * @param chunk_size the size of each chunk used to transmit the image (smaller sizes take longer, larger sizes consume more memory and risk buffer overflows)
         * @param image_size the total number of bytes of the firmware image
         * @param image_md5 the md5 checksum of the firmware image
         * @param progress_rate the rate (in millis) which the device should send out progress updates
         * @return true if the request was successfully sent, otherwise false
         */
        bool fwUpdate_requestUpdate(target_t target_id, int image_slot, int image_flags, uint16_t chunk_size, uint32_t image_size, md5hash_t image_md5, int32_t progress_rate = 500);

        /**
         * Called by the host application to resend a previous "fwUpdate_requestUpdate" with a full parameter set.
         * @param new_session if true, reinitializes the session id to a new random value and retains all other arguments (default = false).
         * @return true if the request was successfully sent, otherwise false
         */
        bool fwUpdate_requestUpdate(bool new_session = false);

        /**
         * Requests that the remote device perform a reset. Note that this request does not need a session, or any other pre-negotiated state.
         * @param target the target device to reset
         * @param reset_flags a reset_flags_e bitmask controlling how the reset is performed
         * @return true if the request was successfully sent
         */
        bool fwUpdate_requestReset(target_t target, uint16_t reset_flags);

        /**
         * Requests that the remote device respond with the devices current firmware and hardware version information.
         * @param target the target device to query
         * @return true if the request was successfully sent
         */
        bool fwUpdate_requestVersionInfo(target_t target);

        /**
         * Sends the next chunk of the firmware image to the remote side.  Internally, this call handles fetching the requested
         * data from the image file, through an implemented fwUpdate_getImageChunk(), which actually handles the fileIO, etc.
         * @return the number of remaining chunks that still need sending (returning 0 = all chunks sent).
         */
        int fwUpdate_sendNextChunk(void);

        /**
         * @return true if we have an active session and are updating.
         */
        bool fwUpdate_isUpdating();

        /**
         * @return a human-readable status name for the current session status
         */
        const char *fwUpdate_getSessionStatusName();

        /**
         * @return a human-readable name for the current session target device
         */
        const char *fwUpdate_getSessionTargetName();

        /**
         * @return the current session target device
         */
        target_t fwUpdate_getSessionTarget() { return session_target; }

        /**
         * @return the current session status
         */
        update_status_e fwUpdate_getSessionStatus() { return session_status; }

        /**
         * @return the current session id, or 0 if no session has been started
         */
        uint16_t fwUpdate_getSessionID() { return session_id; }

        /**
         * @return the currently target slot number for this session, or -1 if no session has been started
         */
        uint16_t fwUpdate_getSessionImageSlot() { return session_id != 0 ? session_image_slot : -1; }

        /**
         * @return the ID of the next chunk to be sent
         */
        uint16_t fwUpdate_getNextChunkID() { return next_chunk_id; }

        /**
         * @returns total number of complete chunks
        */
        uint16_t fwUpdate_getChunksSent() { return chunks_sent; }

        /**
         * @return the negotiated chunk size for this session
         */
        uint16_t fwUpdate_getChunkSize() { return session_chunk_size; }

        /**
         * @return the total number of chunks negotiated for this session, determined by the image size
         */
        uint16_t fwUpdate_getTotalChunks() { return session_total_chunks; }

        /**
         * @return the size of the firmware image for this session
         */
        uint32_t fwUpdate_getImageSize() { return session_image_size; }

        /**
         * @return the number of chunks that the remote device has specifically requested be resent
         */
        uint16_t fwUpdate_getResendCount() { return resend_count; }

        /**
         * @return a percentage of the number of resent chunks vs total chunks sent (indicates an error rate)
         */
        float fwUpdate_getResendRate() { return (chunks_sent > 0) ? ((float)resend_count / (float)chunks_sent) : 0.f; }

        /**
         * @return the total number of "steps" used to calculate the progress completion - this is generally
         * synonymous with getTotalChunks() but can be overridden by the device's Progress Status message.
         * Internally, if progress_total == 0, will return session_total_chunks instead.  Note that
         * progress_total is only sent by the remote device in its progress message.
         */
        uint16_t fwUpdate_getProgressTotal() { return progress_total ? progress_total : session_total_chunks; }

        /**
         * @return the current number of "steps" used to calculate the progress completion - this is generally
         * synonymous with getNextChunkID() but can be overridden by the device's Progress Status message.
         * Internally, if progress_total == 0, will return next_chunk_id instead.  Note that progress_total
         * is only sent by the remote device in its progress message.
         */
        uint16_t fwUpdate_getProgressNum() { return progress_total ? progress_num : next_chunk_id; }

        /**
         * @return the calculated progress as a percentage (0-1.0) from progressNum() / progressTotal()
         */
        float fwUpdate_getProgressPercent() {
            // return (session_status < fwUpdate::READY) ? 0.f : (session_status >=  fwUpdate::FINALIZING) ? 100.f : percentComplete;
            // return msg.data.progress.num_chunks/(float)(msg.data.progress.totl_chunks)*100.f
            return (session_status < fwUpdate::READY) ? 0.f : (session_status >=  fwUpdate::FINALIZING) ? 1.f : (float)fwUpdate_getProgressNum() / (float)fwUpdate_getProgressTotal();
        }


    protected:
        //===========  Functions which MUST be implemented ===========//

        /**
         * To be implemented by the concrete class, this function is called by the underlying API into the concrete implementation,
         * to transmit data onto "the wire".
         * @param target the device which this data is targeting; useful if the implementation has specific ports for specific targets
         * @param buffer the data to be send
         * @param buff_len the length of the data to be sent
         * @return returns true if the data was successfully sent, otherwise false
         */
        virtual bool fwUpdate_writeToWire(target_t target, uint8_t* buffer, int buff_len) = 0;

        /**
         * To be implemented by the concrete class, this method loads the next image chunk from disk (or whereever) and
         * places it into a buffer, so the API can package it into a payload, and send it over the wire.
         * This method is not concerned with anything than "get bytes n-n+x, and load them into *buffer".
         * @param offset the offset in the file from which next chunk of bytes should begin (use this to fseek, etc)
         * @param len the number of bytes that should be loaded (this should be session_chunk_size, unless its the final chunk)
         * @param buffer a pointer to a block of memory that is allocated by the caller, to which the data should be placed.
         *   - Do not retain this pointer, as it is not guaranteed to be in scope after this function returns.
         * @return the actual number of bytes loaded into the buffer. Any other value other than the requested len, will likely
         * result in an error.  If an error is encountered reading the data, you should return a negative value here.
         */
        virtual int fwUpdate_getImageChunk(uint32_t offset, uint32_t len, void **buffer) = 0;

        /**
         * To be implemented by the concrete class, this method provides the response to a VERSION_INFO requests for a target
         * device. Note that this is not session dependent, and can be received at any time (though usually before an UPDATE_REQ
         * is made).
         * @param msg the version-info response payload
         * @return true if this message was properly handled (regardless of error, etc), otherwise false
         */
        virtual bool fwUpdate_handleVersionResponse(const payload_t& msg) = 0;

        /**
         * To be implemented by the concrete class, this method is called when the API receives a response to an update request.
         * This message primarily contains error information, or session details if the request is valid.
         * @param msg the payload message for the update response
         * @return true if this message was properly handled (regardless of error, etc), otherwise false
         */
        virtual bool fwUpdate_handleUpdateResponse(const payload_t& msg) = 0;

        /**
         * To be implemented by the concrete class, this method is called when the API receives a request from the remote
         * to resend a specific chunk. Normally, this message is handled internally, but can be used to report errors on
         * the remote side, which could drive specific behaviors (such as a flash write error, vs a dropped chunk on the wire)
         * @param msg the payload message for the resend request
         * @return true if this message was properly handled (regardless of error, etc), otherwise false
         */
        virtual bool fwUpdate_handleResendChunk(const payload_t& msg) = 0;

        /**
         * To be implemented by the concrete class, this method is called when the API receives a progress message from
         * the remote device. These messages are informational only, and can generally be ignored, but maybe useful for
         * communicating status messages and progress back to the user.
         * @param msg the progress payload message
         * @return true if this message was properly handled (regardless of error, etc), otherwise false
         */
        virtual bool fwUpdate_handleUpdateProgress(const payload_t& msg) = 0;

        /**
         * To be implemented by the concrete class, this method is called when the API receives DONE message from the
         * remote device indicating the completion (success or error) of the Update process. This effectively denotes
         * that the session is closed, and a new session will have to be initiated. This message is informational only,
         * and can generally be ignored, but maybe useful for communicating status messages and progress back to the user.
         * @param msg the progress payload message
         * @return true if this message was properly handled (regardless of error, etc), otherwise false
         */
        virtual bool fwUpdate_handleDone(const payload_t& msg) = 0;

        /**
         * Internal method use to reinitialize the update engine.  This should clear the the current session_id, existing image data, running md5 sums, etc.
         * After calling this function, the subsystem must receive a REQ_UPDATE message to start to new session, etc.
         * This probably should be called after an update is finished, but is probably safest to call as the first step in a REQ_UPDATE.
         * @return true if the system was able to properly initialize, false if there was an error of something (you have a REAL problem in this case).
         */
        bool fwUpdate_resetEngine();

        /**
         * Simple convenience function to generate a session id - this should attempt to be unique. The target device will
         * perform additional validation and may reject s session id for unknown reasons, so this may get called multiple
         * times before a session is successfully initiated. Not that this does not assign the generated ID to the session,
         * it merely generates a potential ID suitable for the session ID.
         * @return a new session id
         */
        uint16_t fwUpdate_generateNewSessionID();

        uint16_t next_chunk_id = 0;                     //!< the next chuck id to send, at the next send.
        uint16_t chunks_sent = 0;                       //!< the total number of chunks that have been sent, including resends

        /**
         * Flow control, as asked for by the device (REASON_TOO_FAST; see CHUNK_ID_PAUSE).
         *
         * chunks_paused holds sending indefinitely and is lifted only by a REQ_RESEND_CHUNK naming a
         * real chunk. chunks_hold_until is the milder form: a short wait before the next send. Neither
         * ends the session or counts as an error -- a device asking for room is not a device failing.
         */
        bool     chunks_paused = false;
        uint32_t chunks_hold_until = 0;

        uint16_t progress_total = 0;                    //!< the total number of steps used to report completion progress
        uint16_t progress_num = 0;                      //!< the current step (between 0 an progress_total) to indicate the current completion progress
    };

} // fwUpdate

#ifdef __cplusplus
}
#endif

#endif //IS_FIRMWAREUPDATE_H
