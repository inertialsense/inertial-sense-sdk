/**
 * @file test_isb_erase_ack.cpp
 * @brief ISBFirmwareUpdater's erase sequence must pair each acknowledgement with the command it answers.
 *
 * The ISB bootloader acknowledges every command with the same ".\r\n", and a command that is re-sent because its reply
 * was late produces one reply per send. A surplus reply that is still unread when the erase sequence starts is
 * indistinguishable by content from the acknowledgement of the next command, so the host must discard it first.
 * Otherwise the erase is reported complete while the bootloader is still erasing, and the commands that follow are
 * sent to a bootloader that is not listening.
 *
 * Uses the SDK bridge test-port pair (test_serial_utils.h): the updater reads and writes TEST2, and the test plays the
 * bootloader on TEST3.
 *
 * @author Kyle Mallory on 2026-12-13
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */
#include <gtest/gtest.h>
#include <deque>
#include <memory>
#include <string>
#include <thread>
#include <chrono>
#include "ISBFirmwareUpdater.h"
#include "ISDevice.h"
#include "test_serial_utils.h"

/** Grants the tests access to the updater's private erase step. */
class IsbEraseAckTest : public ::testing::Test
{
protected:
    /**
     * Creates the updater on one end of the bridge, with the other end left for the test to play the bootloader.
     */
    void SetUp() override
    {
        initTestPorts();
        port_ = (port_handle_t)TEST2_PORT;
        peer_ = (port_handle_t)TEST3_PORT;
        ASSERT_TRUE(portIsOpened(port_));
        dev_info_t seed = {};
        device_ = std::make_shared<ISDevice>(seed, port_);
        updater_ = std::make_unique<ISBFirmwareUpdater>(fwUpdate::TARGET_ISB_IMX5, device_, toHost_);
        readPeer();
    }

    /**
     * Reads everything the updater has sent since the last call.
     * @return the bytes written by the updater to its port
     */
    std::string readPeer()
    {
        std::string out;
        uint8_t buf[256];
        int n;
        while ((n = portRead(peer_, buf, sizeof(buf))) > 0)
            out.append((const char*)buf, n);
        return out;
    }

    /**
     * Sends bytes to the updater as the bootloader would.
     * @param bytes the bytes to deliver to the updater's port
     */
    void bootloaderSends(const std::string& bytes)
    {
        portWrite(peer_, (const uint8_t*)bytes.data(), bytes.size());
    }

    /**
     * Runs erase steps until the updater has sent a command, or the step budget is spent.
     * @param sent receives the bytes the updater sent
     * @return true if the updater sent something
     */
    bool stepUntilSent(std::string& sent)
    {
        for (int i = 0; i < 400; i++) {
            updater_->eraseFlash_step();
            sent = readPeer();
            if (!sent.empty())
                return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return false;
    }

    /**
     * Runs erase steps a fixed number of times, discarding anything sent.
     * @param count the number of steps to run
     */
    void stepFor(int count)
    {
        for (int i = 0; i < count; i++) {
            updater_->eraseFlash_step();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }

    /**
     * Reports how far the updater's erase sequence has progressed.
     * @return the erase state, as 0 (location), 1 (erase), 2 (finalize), 3 (done); negative on error
     */
    int state() const { return (int)updater_->eraseState; }

    static constexpr int LOCATION = ISBFirmwareUpdater::ERASE_INITIALIZE;   //!< the location command is outstanding
    static constexpr int ERASING = ISBFirmwareUpdater::ERASE;               //!< the erase command is outstanding
    static constexpr int FINALIZE = ISBFirmwareUpdater::ERASE_FINALIZE;     //!< the erase has been acknowledged

    port_handle_t port_ = nullptr;
    port_handle_t peer_ = nullptr;
    std::shared_ptr<ISDevice> device_;
    std::deque<uint8_t> toHost_;
    std::unique_ptr<ISBFirmwareUpdater> updater_;
};

/**
 * A reply to an earlier, re-sent command (a status packet ending in ".\r\n") left in the receive stream must not be
 * taken as the acknowledgement of the location command. Each real acknowledgement then advances one step.
 */
TEST_F(IsbEraseAckTest, SurplusReplyBeforeEraseIsNotTakenAsAnAcknowledgement)
{
    bootloaderSends(std::string("\xAA" "U\x06g\x01\x01\x00\xF8\xF8\x00\x00.\r\n", 14));

    std::string sent;
    ASSERT_TRUE(stepUntilSent(sent));
    EXPECT_EQ(sent.substr(0, 11), ":0300000603") << "the location command is sent first";
    EXPECT_EQ(state(), LOCATION);

    stepFor(20);
    EXPECT_EQ(state(), LOCATION) << "nothing has acknowledged the location command";

    bootloaderSends(".\r\n");
    ASSERT_TRUE(stepUntilSent(sent));
    EXPECT_EQ(sent.substr(0, 11), ":0200000400") << "the erase command follows the location acknowledgement";
    EXPECT_EQ(state(), ERASING);

    stepFor(20);
    EXPECT_EQ(state(), ERASING) << "the erase is not complete until the bootloader says so";

    bootloaderSends(".\r\n");
    stepFor(20);
    EXPECT_GE(state(), FINALIZE);
}

/**
 * An acknowledgement that arrives in pieces completes the exchange once, when the last piece arrives.
 */
TEST_F(IsbEraseAckTest, FragmentedAcknowledgementIsAcceptedOnceComplete)
{
    std::string sent;
    ASSERT_TRUE(stepUntilSent(sent));
    ASSERT_EQ(state(), LOCATION);

    bootloaderSends(".");
    stepFor(10);
    EXPECT_EQ(state(), LOCATION) << "'.' alone is not an acknowledgement";

    bootloaderSends("\r\n");
    ASSERT_TRUE(stepUntilSent(sent));
    EXPECT_EQ(state(), ERASING);
}
