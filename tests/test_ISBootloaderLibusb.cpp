/**
 * @file test_ISBootloaderLibusb.cpp
 * @brief Pins how the DFU bootloader code behaves when libusb is unusable: libusb_init() failing (a host with no USB bus) and
 *        libusb_get_device_list() returning an error code. Neither may crash, enumerate through a dead context, or loop on an error code.
 *
 * With libusb_init() failed, libusb's default context does not exist and libusb_get_device_list(NULL, ...) dereferences a null context,
 * which is how cltool and EvalTool died during any serial firmware update on such a host. libusb_get_device_list() also returns a
 * negative error code, which stored in a size_t becomes a loop bound of about 2^64. These tests inject both failures through libusbApi().
 *
 * @author Hephaestus on 2026-12-17
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

#include "ISBootloaderDFU.h"
#include "ISBootloaderThread.h"
#include "libusb_failure_injection.h"

using namespace ISBootloader;

// libusb_get_device_list() can fail with an error code instead of a count, and list_devices() must report that as an empty list. Read as a
// size_t the code is a count of about 2^64, so the old loop indexed an unwritten device list.
TEST(ISBootloaderDFU, ListDevices_LibusbGetDeviceListError_ReturnsEmpty) {
    ScopedLibusbFailure failure(LIBUSB_SUCCESS, LIBUSB_ERROR_NO_MEM);
    is_dfu_list list;
    list.present = 7;  // stale count from an earlier pass, which must not survive

    EXPECT_EQ(IS_OP_ERROR, cISBootloaderDFU::list_devices(&list));
    EXPECT_EQ(0u, list.present);
    EXPECT_EQ(1, failure.listCalls());
}

// The same error code seen by the device counter must read as no devices, not as a huge count.
TEST(ISBootloaderDFU, GetNumDevices_LibusbGetDeviceListError_ReturnsZero) {
    ScopedLibusbFailure failure(LIBUSB_SUCCESS, LIBUSB_ERROR_NO_MEM);

    EXPECT_EQ(0, cISBootloaderDFU::get_num_devices());
}

// With libusb_init() failed there is no context to enumerate, so the device counter must not call libusb_get_device_list() at all.
TEST(ISBootloaderDFU, GetNumDevices_LibusbInitFails_ReturnsZeroWithoutEnumerating) {
    ScopedLibusbFailure failure(LIBUSB_ERROR_OTHER, 0);

    EXPECT_EQ(0, cISBootloaderDFU::get_num_devices());
    EXPECT_EQ(0, failure.listCalls());
}

/** White-box access to the management thread of cISBootloaderThread (a friend of that class in the unit-test build). */
class ISBootloaderThreadLibusbFixture : public ::testing::Test {
   protected:
    /**
     * Reads the management thread's verdict on libusb.
     *
     * @return whether the management thread decided libusb is usable (cISBootloaderThread::m_use_dfu)
     */
    static bool dfuInUse() { return cISBootloaderThread::m_use_dfu; }

    /**
     * Runs the DFU management thread as update() does, with the update flag set, until it either finishes or has enumerated once.
     *
     * Before the fix the thread loops for as long as the update flag stays set, so the flag is cleared as soon as an enumeration is seen,
     * which ends the loop; with the fix the thread has nothing to do and returns by itself.
     *
     * @param failure the injected libusb calls whose enumeration count is watched
     */
    void runManagementThread(const ScopedLibusbFailure& failure) {
        std::atomic<bool> finished{false};
        cISBootloaderThread::m_continue_update = true;
        std::thread worker([&finished] {
            cISBootloaderThread::mgmt_thread_libusb(nullptr);
            finished = true;
        });

        const auto giveUp = std::chrono::steady_clock::now() + std::chrono::seconds(10);  // a backstop, never reached in a passing run
        while (!finished && failure.listCalls() == 0 && std::chrono::steady_clock::now() < giveUp) std::this_thread::yield();

        cISBootloaderThread::m_continue_update = false;
        worker.join();
    }
};

/** Suite name for the management-thread tests. */
class ISBootloaderThread : public ISBootloaderThreadLibusbFixture {};

// The management thread must not enumerate USB devices once libusb_init() has failed, and it must leave the update flag's loop on its own.
TEST_F(ISBootloaderThread, MgmtThread_LibusbInitFails_DoesNotEnumerateDevices) {
    ScopedLibusbFailure failure(LIBUSB_ERROR_OTHER, 0);

    runManagementThread(failure);

    EXPECT_EQ(1, failure.initCalls());
    EXPECT_EQ(0, failure.listCalls()) << "the management thread enumerated devices through a libusb context that failed to initialise";
    EXPECT_FALSE(dfuInUse());
}
