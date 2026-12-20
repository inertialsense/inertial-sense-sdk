/**
 * @file test_ISDFUFirmwareUpdater.cpp
 * @brief Unit tests for the DFU updater's read-protection (RDP) decision logic, error-name lookup, USB reset spacing and handling of libusb failures.
 *
 * The USB DFU transfer itself requires hardware and is covered by a hardware-in-the-loop test. These tests exercise the
 * pure, hardware-independent decision logic that gates the pre-flight RDP check and the post-write verification error
 * reporting, and the DfuUsbResetGate that spaces out USB resets across threads.
 *
 * @author Hephaestus on 2026-06-09
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <gtest/gtest.h>
#include "ISDFUFirmwareUpdater.h"
#include "libusb_failure_injection.h"
#include "DfuResetThrottle.h"

#include <algorithm>
#include <chrono>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

// --- rdpVerdict(): raw FLASH_OPTR RDP byte -> dfu_error verdict ---

TEST(ISDFUFirmwareUpdater_RDP, Level0_Unprotected_Proceeds) {
    // RDP == 0xAA is the only value that permits flash programming.
    EXPECT_EQ(DFU_ERROR_NONE, DFUDevice::rdpVerdict(0xAA));
}

TEST(ISDFUFirmwareUpdater_RDP, Level2_Permanent_Locked) {
    EXPECT_EQ(DFU_ERROR_RDP_PERMANENT_LOCKED, DFUDevice::rdpVerdict(0xCC));
}

TEST(ISDFUFirmwareUpdater_RDP, Level1_Locked) {
    // 0xBB is the production state called out in the bug report; any non-0xAA/0xCC value is Level 1.
    EXPECT_EQ(DFU_ERROR_RDP_LOCKED, DFUDevice::rdpVerdict(0xBB));
    EXPECT_EQ(DFU_ERROR_RDP_LOCKED, DFUDevice::rdpVerdict(0x00));
    EXPECT_EQ(DFU_ERROR_RDP_LOCKED, DFUDevice::rdpVerdict(0xFF));
    EXPECT_EQ(DFU_ERROR_RDP_LOCKED, DFUDevice::rdpVerdict(0x55));
    EXPECT_EQ(DFU_ERROR_RDP_LOCKED, DFUDevice::rdpVerdict(0xAB)); // one off from unprotected
}

// --- getErrorName(): index convention is -dfu_error; must be bounds-safe ---

TEST(ISDFUFirmwareUpdater_RDP, ErrorNames_KnownCodes) {
    EXPECT_STREQ("SUCCESS",              DFUDevice::getErrorName(-DFU_ERROR_NONE));
    EXPECT_STREQ("INVALID_IMAGE",        DFUDevice::getErrorName(-DFU_ERROR_FILE_INVALID));
    EXPECT_STREQ("RDP_LOCKED",           DFUDevice::getErrorName(-DFU_ERROR_RDP_LOCKED));
    EXPECT_STREQ("RDP_PERMANENT_LOCKED", DFUDevice::getErrorName(-DFU_ERROR_RDP_PERMANENT_LOCKED));
    EXPECT_STREQ("WRITE_VERIFY_FAILED",  DFUDevice::getErrorName(-DFU_ERROR_WRITE_VERIFY_FAILED));
}

TEST(ISDFUFirmwareUpdater_RDP, ErrorNames_OutOfRangeIsSafe) {
    // Negative indices (e.g. from the legacy "-(err & 0xF)" caller convention on packed libusb
    // errors) and overly-large indices must not read out of bounds.
    EXPECT_STREQ("UNKNOWN", DFUDevice::getErrorName(-1));
    EXPECT_STREQ("UNKNOWN", DFUDevice::getErrorName(9999));
    EXPECT_STREQ("UNKNOWN", DFUDevice::getErrorName(-100));
}

// --- isExpectedOptionByteResetError(): disconnect-class libusb error after the Option-Bytes
//     write is the expected, successful end of finalize; everything else is a real failure (SN-8193) ---

TEST(ISDFUFirmwareUpdater_Finalize, ExpectedResetDisconnects_AreSuccess) {
    // Writing the Option Bytes triggers a mandatory immediate reset; the device drops off the bus
    // mid-transfer. These are the disconnect-class codes libusb reports for that, and they must NOT
    // be treated as finalize failures (the false "Complete (finalize warning: LIBUSB_ERROR)" bug).
    EXPECT_TRUE(DFUDevice::isExpectedOptionByteResetError(LIBUSB_ERROR_NO_DEVICE));
    EXPECT_TRUE(DFUDevice::isExpectedOptionByteResetError(LIBUSB_ERROR_IO));
    EXPECT_TRUE(DFUDevice::isExpectedOptionByteResetError(LIBUSB_ERROR_PIPE));
}

TEST(ISDFUFirmwareUpdater_Finalize, SuccessAndGenuineErrors_AreNotResetDisconnects) {
    // A successful transfer (>= 0) is not an error at all, and genuine fault codes must still fail
    // finalize rather than being silently swallowed as an "expected reset".
    EXPECT_FALSE(DFUDevice::isExpectedOptionByteResetError(LIBUSB_SUCCESS));
    EXPECT_FALSE(DFUDevice::isExpectedOptionByteResetError(40)); // positive = bytes transferred
    EXPECT_FALSE(DFUDevice::isExpectedOptionByteResetError(LIBUSB_ERROR_TIMEOUT));
    EXPECT_FALSE(DFUDevice::isExpectedOptionByteResetError(LIBUSB_ERROR_ACCESS));
    EXPECT_FALSE(DFUDevice::isExpectedOptionByteResetError(LIBUSB_ERROR_INVALID_PARAM));
    EXPECT_FALSE(DFUDevice::isExpectedOptionByteResetError(LIBUSB_ERROR_BUSY));
    EXPECT_FALSE(DFUDevice::isExpectedOptionByteResetError(LIBUSB_ERROR_NO_MEM));
    EXPECT_FALSE(DFUDevice::isExpectedOptionByteResetError(LIBUSB_ERROR_NOT_SUPPORTED));
}

// --- libusbErrorName(): the specific libusb sub-code is now preserved and nameable for
//     diagnostics. Previously `DFU_ERROR_LIBUSB | (code << 16)` discarded it (the -4 tag is
//     sign-extended to all-ones, so OR-ing the shifted code was a no-op and the result was
//     always -4, regardless of the underlying libusb error). SN-8193. ---

TEST(ISDFUFirmwareUpdater_Finalize, LibusbErrorName_NamesDistinctCodes) {
    // The distinct disconnect-class codes that the old packing collapsed into an indistinguishable
    // "-4" must now map to distinct, recognizable names.
    EXPECT_STREQ("LIBUSB_ERROR_NO_DEVICE", DFUDevice::libusbErrorName(LIBUSB_ERROR_NO_DEVICE));
    EXPECT_STREQ("LIBUSB_ERROR_IO",        DFUDevice::libusbErrorName(LIBUSB_ERROR_IO));
    EXPECT_STREQ("LIBUSB_ERROR_PIPE",      DFUDevice::libusbErrorName(LIBUSB_ERROR_PIPE));
    EXPECT_STREQ("LIBUSB_ERROR_TIMEOUT",   DFUDevice::libusbErrorName(LIBUSB_ERROR_TIMEOUT));

    // They are genuinely distinct (regression guard against any future collapse to one code).
    EXPECT_STRNE(DFUDevice::libusbErrorName(LIBUSB_ERROR_NO_DEVICE),
                 DFUDevice::libusbErrorName(LIBUSB_ERROR_IO));
}

// --- getNumDevices() before initLibUSB(): SN-8492 regression -----------------------------------
//
// getNumDevices() previously called libusb_get_device_list(NULL, ...) unconditionally, and
// initLibUSB() discarded libusb_init()'s return value -- so on any environment where libusb_init()
// fails (no USB subsystem, restricted permissions, sandboxing), the default context stayed
// uninitialized and getNumDevices() segfaulted inside pthread_mutex_lock on first call. This test
// exercises the exact failure precondition directly: getNumDevices() called before initLibUSB()
// has EVER succeeded in this process, relying on ISDFUFirmwareUpdater::libUsbAvailable's true
// default-initialized value (false). MUST run before any test/call in this binary invokes
// initLibUSB() successfully, since that flag is process-wide, static, and has no reset hook.

TEST(ISDFUFirmwareUpdater_LibUsbInit, GetNumDevices_BeforeInit_ReturnsZeroInsteadOfCrashing) {
    EXPECT_EQ(0, ISDFUFirmwareUpdater::getNumDevices());
    EXPECT_EQ(0, ISDFUFirmwareUpdater::getNumDevices(0x1234, 0x5678));
}

// --- libusb failures injected through libusbApi() ---------------------------------------------------
//
// libusb_init() failing leaves no default context, and libusb_get_device_list() failing returns a negative error code that, stored in a
// size_t, is a loop bound of about 2^64. These tests inject both. Each ends by failing initLibUSB(), which puts libUsbAvailable back to
// its default of false whatever the test did to it.

TEST(ISDFUFirmwareUpdater, GetAvailableDevices_LibusbInitFails_ReturnsEmpty) {
    ScopedLibusbFailure failure(LIBUSB_ERROR_OTHER, 0);
    ISDFUFirmwareUpdater::initLibUSB();

    std::vector<DFUDevice*> devices;
    EXPECT_EQ(0u, ISDFUFirmwareUpdater::getAvailableDevices(devices));
    EXPECT_TRUE(devices.empty());
    EXPECT_EQ(0, failure.listCalls()) << "devices were enumerated through a libusb context that failed to initialise";
}

TEST(ISDFUFirmwareUpdater, GetAvailableDevices_LibusbGetDeviceListError_ReturnsEmpty) {
    ScopedLibusbFailure failure(LIBUSB_SUCCESS, LIBUSB_ERROR_NO_MEM);
    ISDFUFirmwareUpdater::initLibUSB();

    std::vector<DFUDevice*> devices;
    EXPECT_EQ(0u, ISDFUFirmwareUpdater::getAvailableDevices(devices));
    EXPECT_TRUE(devices.empty());
    EXPECT_EQ(1, failure.listCalls());

    failure.setInitResult(LIBUSB_ERROR_OTHER);
    ISDFUFirmwareUpdater::initLibUSB();
}

TEST(ISDFUFirmwareUpdater, GetNumDevices_LibusbGetDeviceListError_ReturnsZero) {
    ScopedLibusbFailure failure(LIBUSB_SUCCESS, LIBUSB_ERROR_NO_MEM);
    ISDFUFirmwareUpdater::initLibUSB();

    EXPECT_EQ(0, ISDFUFirmwareUpdater::getNumDevices());
    EXPECT_EQ(1, failure.listCalls());

    failure.setInitResult(LIBUSB_ERROR_OTHER);
    ISDFUFirmwareUpdater::initLibUSB();
}

// --- DfuUsbResetGate: resets across threads stay spaced, even when one runs long ---

namespace {
using ThrottleClock = std::chrono::steady_clock;
const auto RESET_SPACING = std::chrono::milliseconds(DFU_USB_RESET_SPACING_MS);
}

// A reset slower than the spacing is what pre-reserved slots got wrong: the next caller's slot came due while
// the prior reset was still in progress, so the two ran together. The spacing must run from actual completion.
TEST(DfuUsbResetGate, SlowResets_NeverOverlapAndKeepSpacing) {
    const auto resetDuration = RESET_SPACING + std::chrono::milliseconds(50);
    std::mutex spansMutex;
    std::vector<std::pair<ThrottleClock::time_point, ThrottleClock::time_point>> spans;

    std::vector<std::thread> workers;
    for (int i = 0; i < 3; i++) {
        workers.emplace_back([&] {
            DfuUsbResetGate gate;
            auto start = ThrottleClock::now();
            std::this_thread::sleep_for(resetDuration);
            std::lock_guard<std::mutex> lock(spansMutex);
            spans.emplace_back(start, ThrottleClock::now());
        });
    }
    for (auto& worker : workers)
        worker.join();

    ASSERT_EQ(3u, spans.size());
    std::sort(spans.begin(), spans.end());
    for (size_t i = 1; i < spans.size(); i++)
        EXPECT_GE(spans[i].first - spans[i - 1].second, RESET_SPACING) << "resets " << i - 1 << " and " << i << " were too close";
}

TEST(DfuUsbResetGate, ExpiredDeadline_RequestsNoWait) {
    // A lone caller arriving after the spacing interval has elapsed must not wait. The wait is checked as computed rather
    // than timed, so the test does not depend on how quickly the host schedules it.
    const auto now = ThrottleClock::now();
    EXPECT_EQ(ThrottleClock::duration::zero(), DfuUsbResetGate::waitTime(now - RESET_SPACING, now));
    EXPECT_EQ(ThrottleClock::duration::zero(), DfuUsbResetGate::waitTime(now, now));
}

TEST(DfuUsbResetGate, PendingDeadline_RequestsTheRemainingTime) {
    const auto now = ThrottleClock::now();
    EXPECT_EQ(ThrottleClock::duration(RESET_SPACING), DfuUsbResetGate::waitTime(now + RESET_SPACING, now));
}
