/**
 * @file test_isdevice_calibration_upload.cpp
 * @brief ISDevice's asynchronous calibration upload (UploadImxCalibrationAsync() driven by step()).
 *
 * An upload is sent in steps spaced ISDeviceCal::CAL_UPLOAD_SLEEP_MS apart, so the device can write each step to flash
 * before the next arrives. A host steps many devices in turn on one thread, so step() keeps that spacing by skipping a
 * device whose next step is not yet due instead of waiting for it; waiting would hold up every other device the thread
 * steps, and N concurrent uploads would take N times as long as one.
 *
 * Uses the SDK bridge test-port pair (test_serial_utils.h): ISDevice writes to TEST4, and the bytes land in TEST5.
 *
 * @author Walt Johnson on 2026-12-07
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>

#include "ISDevice.h"
#include "ISDeviceCal.h"
#include "test_serial_utils.h"

namespace {

/** Time allowed for a whole upload (seven steps spaced CAL_UPLOAD_SLEEP_MS apart) to finish. */
constexpr unsigned int UPLOAD_DEADLINE_MS = 5000;

/** Interval between step() calls while the upload runs. */
constexpr int STEP_INTERVAL_MS = 5;

/** Bytes read from the far end of the bridge per portRead(). */
constexpr int READ_CHUNK_SIZE = 512;

/** Size of the far end's packet parser buffer; larger than the largest calibration upload step. */
constexpr int PARSE_BUFFER_SIZE = 8192;

/**
 * Counts the calibration upload steps (DID_CAL_* writes) that reached the far end of the bridge since the last call.
 *
 * Every byte waiting at the far end is read and parsed, so the bridge's buffer never fills while an upload runs.
 *
 * @param peer the far end of the bridge the device writes to
 * @param comm the parser for the far end's byte stream, kept across calls so that a packet split between reads is counted
 * @return the number of calibration upload steps received
 */
int drainCalWrites(port_handle_t peer, is_comm_instance_t& comm) {
    int count = 0;
    uint8_t buf[READ_CHUNK_SIZE];
    int n;
    while ((n = portRead(peer, buf, sizeof(buf))) > 0) {
        for (int i = 0; i < n; i++) {
            const protocol_type_t ptype = is_comm_parse_byte_timeout(&comm, buf[i], current_timeMs());
            if (ptype != _PTYPE_INERTIAL_SENSE_DATA && ptype != _PTYPE_INERTIAL_SENSE_CMD) continue;
            if ((comm.rxPkt.hdr.flags & PKT_TYPE_MASK) != PKT_TYPE_SET_DATA) continue;
            switch (comm.rxPkt.id) {
                case DID_CAL_SC:
                case DID_CAL_TEMP_COMP_GYR:
                case DID_CAL_TEMP_COMP_ACC:
                case DID_CAL_TEMP_COMP_MAG:
                case DID_CAL_MOTION_GYR:
                case DID_CAL_MOTION_ACC:
                case DID_CAL_MOTION_MAG:
                    count++;
                    break;
                default:
                    break;
            }
        }
    }
    return count;
}

/**
 * Makes an IMX-5 in APP, identified as if it had answered, so that step() goes straight to the upload.
 * @param port the port the device writes to
 * @return the device
 */
std::shared_ptr<ISDevice> makeImx5(port_handle_t port) {
    dev_info_t info = {};
    info.hardwareType = IS_HARDWARE_TYPE_IMX;
    info.hardwareVer[0] = 5;
    info.serialNumber = 62797;
    info.hdwRunState = HDW_STATE_APP;
    info.protocolVer[0] = PROTOCOL_VERSION_CHAR0;
    info.protocolVer[1] = PROTOCOL_VERSION_CHAR1;
    info.protocolVer[2] = PROTOCOL_VERSION_CHAR2;
    info.protocolVer[3] = PROTOCOL_VERSION_CHAR3;
    auto device = std::make_shared<ISDevice>(info, port);
    device->devInfo = info;
    device->hdwId = ENCODE_DEV_INFO_TO_HDW_ID(info);
    device->markDevInfoConfirmed();
    return device;
}

}  // namespace

// A step that is not yet due is skipped, not waited for: two step() calls in a row send one upload step, and the upload still
// completes with all seven. If step() waited out the spacing instead, the second call would send the second step, and a thread
// stepping many devices would be held up by every upload in flight.
TEST(isdevice_calibration_upload, aStepThatIsNotDueIsSkippedRatherThanWaitedFor) {
    initTestPorts();
    const port_handle_t port = (port_handle_t)TEST4_PORT;
    const port_handle_t peer = (port_handle_t)TEST5_PORT;
    ASSERT_TRUE(portIsOpened(port)) << "bridge TEST4 should be VALID|OPENED after initTestPorts()";

    static uint8_t commBuf[PARSE_BUFFER_SIZE];
    is_comm_instance_t comm;
    is_comm_init(&comm, commBuf, sizeof(commBuf), nullptr);
    drainCalWrites(peer, comm);

    auto device = makeImx5(port);
    ASSERT_EQ(device->UploadImxCalibrationAsync(std::make_unique<ISDeviceCal>()), IS_OP_OK);

    device->step();
    device->step();  // at once: the second upload step is not due for CAL_UPLOAD_SLEEP_MS
    int sent = drainCalWrites(peer, comm);
    EXPECT_EQ(sent, 1) << "only the first upload step may be sent";

    const unsigned int deadline = current_timeMs() + UPLOAD_DEADLINE_MS;
    while (device->getCalibrationUploadResult() == IS_OP_IN_PROGRESS && (int)(current_timeMs() - deadline) < 0) {
        device->step();
        sent += drainCalWrites(peer, comm);
        std::this_thread::sleep_for(std::chrono::milliseconds(STEP_INTERVAL_MS));
    }
    sent += drainCalWrites(peer, comm);

    EXPECT_EQ(device->getCalibrationUploadResult(), IS_OP_OK);
    EXPECT_EQ(sent, 7) << "every upload step is sent once";
}
