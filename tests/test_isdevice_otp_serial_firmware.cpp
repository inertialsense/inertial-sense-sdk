/**
 * @file test_isdevice_otp_serial_firmware.cpp
 * @brief ISDevice refuses an OTP platform-type write to firmware older than 3.2.
 *
 * Firmware 3.0.0 through 3.1.x replaces the serial number in OTP with one computed from the processor UID whenever it writes
 * an OTP record, so a platform-type write changes the serial of a device provisioned with another serial and separates it
 * from its calibration. ISDevice::firmwareKeepsOtpSerial() identifies firmware that keeps the OTP serial, and
 * ISDevice::setManufacturingPlatformType() sends nothing to a device that fails it.
 *
 * Uses the SDK bridge test-port pair (test_serial_utils.h): ISDevice writes to TEST2, and the bytes land in TEST3.
 *
 * @author Walt Johnson on 2026-12-23
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */
#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "ISDevice.h"
#include "test_serial_utils.h"

namespace {

/**
 * Reads everything written to the bridge's far end since the last call.
 *
 * @param peer the far end of the bridge port pair
 * @return the bytes read, as a string
 */
std::string drain(port_handle_t peer) {
    std::string out;
    uint8_t buf[256];
    int n;
    while ((n = portRead(peer, buf, sizeof(buf))) > 0) out.append((const char*)buf, n);
    return out;
}

/**
 * Builds a device info with the given firmware version.
 *
 * @param major firmware major version
 * @param minor firmware minor version
 * @param patch firmware patch version
 * @return the device info, otherwise zero
 */
dev_info_t devInfoWithFirmware(uint8_t major, uint8_t minor, uint8_t patch) {
    dev_info_t info = {};
    info.firmwareVer[0] = major;
    info.firmwareVer[1] = minor;
    info.firmwareVer[2] = patch;
    return info;
}

class ISDeviceOtpSerialFirmware : public ::testing::Test {
   protected:
    /** Opens the bridge port pair and empties its far end. */
    void SetUp() override {
        initTestPorts();
        port = (port_handle_t)TEST2_PORT;
        peer = (port_handle_t)TEST3_PORT;
        ASSERT_TRUE(portIsOpened(port)) << "bridge TEST2 should be VALID|OPENED after initTestPorts()";
        drain(peer);
    }

    port_handle_t port = nullptr;
    port_handle_t peer = nullptr;
};

}  // namespace

// The boundary is 3.2: every 3.2 build (release, rc or snapshot) keeps the serial, and every earlier one, including the 3.1 patch
// releases, does not. An unreceived DID_DEV_INFO reads as 0.0 and must be treated as unsafe.
TEST(ISDeviceFirmwareKeepsOtpSerial, OnlyFirmware32AndLaterKeepsTheOtpSerial) {
    struct sCase {
        uint8_t major, minor, patch;
        bool keeps;
    };
    const sCase cases[] = {
        {0, 0, 0, false}, {2, 6, 0, false}, {3, 0, 0, false}, {3, 1, 1, false}, {3, 1, 9, false}, {3, 2, 0, true}, {3, 3, 0, true}, {4, 0, 0, true},
    };
    for (const sCase& c : cases) {
        ISDevice device(devInfoWithFirmware(c.major, c.minor, c.patch), nullptr);
        EXPECT_EQ(device.firmwareKeepsOtpSerial(), c.keeps) << (int)c.major << "." << (int)c.minor << "." << (int)c.patch;
    }
}

// A refused write must send nothing, not even the manufacturing-info request, so no OTP slot can be consumed.
TEST_F(ISDeviceOtpSerialFirmware, PlatformWriteToFirmware31IsRefusedAndSendsNothing) {
    auto device = std::make_shared<ISDevice>(devInfoWithFirmware(3, 1, 1), port);
    ASSERT_TRUE(device->isConnected());

    EXPECT_EQ(device->setManufacturingPlatformType(1, 72720), ISDevice::MANF_PLATFORM__FIRMWARE_TOO_OLD);
    EXPECT_EQ(device->setManufacturingPlatformType(1, 72720, true), ISDevice::MANF_PLATFORM__FIRMWARE_TOO_OLD) << "preflight must report it too";
    EXPECT_EQ(drain(peer), "");
}

// On 3.2 the gate passes and the write proceeds to read the OTP record; with no device answering it stops there.
TEST_F(ISDeviceOtpSerialFirmware, PlatformWriteToFirmware32PassesTheGate) {
    auto device = std::make_shared<ISDevice>(devInfoWithFirmware(3, 2, 0), port);
    ASSERT_TRUE(device->isConnected());

    EXPECT_EQ(device->setManufacturingPlatformType(1, 72720, true), ISDevice::MANF_PLATFORM__NO_MANF_INFO);
    EXPECT_NE(drain(peer), "") << "the manufacturing-info request was never sent";
}
