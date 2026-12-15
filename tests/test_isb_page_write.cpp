/**
 * @file test_isb_page_write.cpp
 * @brief ISBFirmwareUpdater must present each page-write record to the transport as one contiguous burst.
 *
 * A page write is an ASCII Intel-HEX data record: a 9-character header, up to 510 hex characters of data and a
 * 2-character checksum. Sending the three parts as separate writes lets a stream transport with Nagle's algorithm
 * hold the small parts until the peer acknowledges the previous one, which costs a round trip each over a
 * high-latency link. The record is therefore assembled first and written once; these tests pin the exact bytes of the
 * assembled record, including its checksum, for the pipelined and the blocking path.
 *
 * Acknowledgements are identical ".\r\n" strings, so a window of several unacknowledged writes is only correct if each
 * write keeps its own offset and verify checksum and is committed in order; the window tests pin that bookkeeping.
 *
 * Uses the SDK bridge test-port pair (test_serial_utils.h): the updater reads and writes TEST2, and the test plays the
 * bootloader on TEST3.
 *
 * @author Kyle Mallory on 2026-12-13
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */
#include <gtest/gtest.h>
#include <chrono>
#include <cstdio>
#include <deque>
#include <memory>
#include <string>
#include <thread>
#include "ISBFirmwareUpdater.h"
#include "ISDevice.h"
#include "test_serial_utils.h"

/** Grants the tests access to the updater's private page-write routine. */
class IsbPageWriteTest : public ::testing::Test
{
protected:
    /** Creates the updater on one end of the bridge, with the other end left for the test to play the bootloader. */
    void SetUp() override
    {
        initTestPorts();
        port_ = (port_handle_t)TEST2_PORT;
        peer_ = (port_handle_t)TEST3_PORT;
        ASSERT_TRUE(portIsOpened(port_));
        dev_info_t seed = {};
        device_ = std::make_shared<ISDevice>(seed, port_);
        updater_ = std::make_unique<ISBFirmwareUpdater>(fwUpdate::TARGET_ISB_IMX5, device_, toHost_);
        readPeer(0);
    }

    /**
     * Reads from the updater's port until the given number of bytes arrive or a timeout expires.
     * @param expected the number of bytes to wait for; 0 reads only what is already available
     * @return the bytes written by the updater
     */
    std::string readPeer(size_t expected)
    {
        std::string out;
        uint8_t buf[1024];
        auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
        do {
            int n;
            while ((n = portRead(peer_, buf, sizeof(buf))) > 0)
                out.append((const char*)buf, n);
            if (out.size() >= expected)
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        } while (std::chrono::steady_clock::now() < end);
        return out;
    }

    /**
     * Builds the record the bootloader expects: header, data, and the Intel-HEX checksum (two's complement of the sum
     * of the record's bytes).
     * @param offset the record's load offset
     * @param data the binary payload
     * @return the ASCII record
     */
    static std::string expectedRecord(unsigned offset, const std::string& data)
    {
        char tmp[16];
        snprintf(tmp, sizeof(tmp), ":%02X%04X00", (unsigned)data.size(), offset);
        std::string rec = tmp;
        unsigned sum = (unsigned)data.size() + (offset >> 8) + (offset & 0xFF);
        for (unsigned char c : data) {
            snprintf(tmp, sizeof(tmp), "%02X", c);
            rec += tmp;
            sum += c;
        }
        snprintf(tmp, sizeof(tmp), "%02X", (unsigned)((0x100 - (sum & 0xFF)) & 0xFF));
        return rec + tmp;
    }

    /**
     * Builds a binary payload and its hex-character form.
     * @param byteCount the payload length
     * @param hex receives the hex characters
     * @return the binary payload
     */
    static std::string makePayload(size_t byteCount, std::string& hex)
    {
        std::string bin;
        char tmp[4];
        hex.clear();
        for (size_t i = 0; i < byteCount; i++) {
            unsigned char c = (unsigned char)(i * 7 + 3);
            bin.push_back((char)c);
            snprintf(tmp, sizeof(tmp), "%02X", c);
            hex += tmp;
        }
        return bin;
    }

    /**
     * Sets the offset the next record's header is built from.
     * @param offset the load offset
     */
    void setOffset(int offset) { updater_->currentOffset = offset; }

    /**
     * Reports the offset that has been committed by acknowledged writes.
     * @return the committed load offset
     */
    int offset() const { return updater_->currentOffset; }

    /**
     * Issues one page-write record through the updater.
     * @param hex the hex characters of the payload
     * @param byteCount the number of binary bytes the payload represents
     * @param pipelined true to return without waiting for the acknowledgement
     * @return the updater's result
     */
    is_operation_result writePage(std::string& hex, uint8_t byteCount, bool pipelined)
    {
        return updater_->upload_hex_page((unsigned char*)&hex[0], byteCount, pipelined);
    }

    /**
     * Selects how many page writes may be unacknowledged at once.
     * @param depth the window depth, 1 to ISB_WRITE_WINDOW_MAX
     */
    void setWindow(int depth) { updater_->writeWindow = depth; }

    /**
     * Reports the number of page writes the updater allows in flight.
     * @return the window depth chosen for this link
     */
    int window() const { return updater_->writeWindow; }

    /**
     * Reports the page writes that are awaiting an acknowledgement.
     * @return the number of writes issued and not yet acknowledged
     */
    int pending() const { return updater_->pendingCount; }

    /**
     * Reports the verify checksum accumulated over acknowledged writes.
     * @return the running verify checksum committed so far
     */
    int committedVerify() const { return updater_->verifyCheckSum; }

    /** Selects the window depth the updater would choose for its link. */
    void resetPending() { updater_->resetPendingPageWrites(); }

    /** Marks the oldest unacknowledged write as past its deadline. */
    void expireOldest() { updater_->pendingWrites[updater_->pendingHead].deadline = 0; }

    /**
     * Collects acknowledgements for the oldest outstanding write.
     * @return the updater's result
     */
    is_operation_result reap() { return updater_->reapPendingPageWrite(); }

    /**
     * Delivers acknowledgements to the updater as the bootloader would.
     * @param count the number of ".\r\n" acknowledgements to send
     */
    void ack(int count)
    {
        for (int i = 0; i < count; i++)
            portWrite(peer_, (const uint8_t*)".\r\n", 3);
    }

    port_handle_t port_ = nullptr;
    port_handle_t peer_ = nullptr;
    std::shared_ptr<ISDevice> device_;
    std::deque<uint8_t> toHost_;
    std::unique_ptr<ISBFirmwareUpdater> updater_;
};

/** A full 255-byte record issued on the pipelined path arrives as exactly header, data and checksum. */
TEST_F(IsbPageWriteTest, PipelinedFullRecordIsHeaderDataChecksum)
{
    std::string hex;
    std::string bin = makePayload(255, hex);
    setOffset(0x0100);

    ASSERT_EQ(writePage(hex, 255, true), IS_OP_OK);

    std::string expected = expectedRecord(0x0100, bin);
    ASSERT_EQ(expected.size(), 521u);
    EXPECT_EQ(readPeer(expected.size()), expected);
}

/** A short record carries only its own data characters, and the checksum follows them directly. */
TEST_F(IsbPageWriteTest, PipelinedShortRecordHasNoPadding)
{
    std::string hex;
    std::string bin = makePayload(5, hex);
    setOffset(0xBA45);

    ASSERT_EQ(writePage(hex, 5, true), IS_OP_OK);

    std::string expected = expectedRecord(0xBA45, bin);
    EXPECT_EQ(readPeer(expected.size()), expected);
    EXPECT_EQ(readPeer(0).size(), 0u) << "nothing beyond the record is sent";
}

/** The blocking path sends the same record and commits the offset once the bootloader acknowledges it. */
TEST_F(IsbPageWriteTest, BlockingRecordIsAcknowledgedAndCommitted)
{
    std::string hex;
    std::string bin = makePayload(255, hex);
    setOffset(0x0000);
    std::string seen;

    std::thread bootloader([&]() {
        seen = readPeer(521);
        portWrite(peer_, (const uint8_t*)".\r\n", 3);
    });
    is_operation_result r = writePage(hex, 255, false);
    bootloader.join();

    EXPECT_EQ(r, IS_OP_OK);
    EXPECT_EQ(seen, expectedRecord(0x0000, bin));
    EXPECT_EQ(offset(), 255);
}

/** A link that is not TCP keeps one write in flight, because the bootloader's UART buffer cannot hold two records. */
TEST_F(IsbPageWriteTest, NonTcpLinkUsesAWindowOfOne)
{
    resetPending();
    EXPECT_EQ(window(), 1);
}

/**
 * With a window of three, three writes are on the wire before any acknowledgement. Each is built at the offset that
 * follows the previous write, not at the committed offset, and the verify checksum accumulates across them; the
 * committed state advances only as acknowledgements arrive, oldest first.
 */
TEST_F(IsbPageWriteTest, WindowIssuesSeveralWritesBeforeAnyAcknowledgement)
{
    setWindow(3);
    setOffset(0x0000);
    std::string hex;
    std::string bin = makePayload(255, hex);
    int expectedVerify = committedVerify();
    for (char ch : hex)
        expectedVerify = ((expectedVerify << 5) + expectedVerify) + (unsigned char)ch;
    for (int i = 0; i < 3; i++)
        ASSERT_EQ(writePage(hex, 255, true), IS_OP_OK);

    std::string expected;
    for (int i = 0; i < 3; i++)
        expected += expectedRecord(i * 255, bin);
    EXPECT_EQ(readPeer(expected.size()), expected);
    EXPECT_EQ(pending(), 3);
    EXPECT_EQ(offset(), 0) << "nothing is committed before it is acknowledged";

    ack(1);
    int r;
    for (int i = 0; i < 200 && (r = reap()) == IS_OP_RETRY; i++)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    EXPECT_EQ(pending(), 2);
    EXPECT_EQ(offset(), 255);
    EXPECT_EQ(committedVerify(), expectedVerify) << "the first write's checksum is committed with it";

    ack(2);
    for (int i = 0; i < 400 && pending() > 0; i++) {
        reap();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    EXPECT_EQ(pending(), 0);
    EXPECT_EQ(offset(), 765);
}

/** A write that would exceed the window waits for an acknowledgement before it is sent. */
TEST_F(IsbPageWriteTest, FullWindowHoldsTheNextWriteUntilAnAcknowledgement)
{
    setWindow(2);
    setOffset(0x0000);
    std::string hex;
    makePayload(255, hex);
    ASSERT_EQ(writePage(hex, 255, true), IS_OP_OK);
    ASSERT_EQ(writePage(hex, 255, true), IS_OP_OK);
    EXPECT_EQ(readPeer(1042).size(), 1042u);

    is_operation_result third = IS_OP_ERROR;
    std::thread writer([&]() { third = writePage(hex, 255, true); });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    EXPECT_EQ(readPeer(0).size(), 0u) << "the third record is not sent while the window is full";

    ack(1);
    writer.join();
    EXPECT_EQ(third, IS_OP_OK);
    EXPECT_EQ(readPeer(521).size(), 521u);
    EXPECT_EQ(pending(), 2);
}

/** A missing acknowledgement fails the update at the oldest write, and no later write is left half-tracked. */
TEST_F(IsbPageWriteTest, MissingAcknowledgementFailsAndClearsTheWindow)
{
    setWindow(3);
    setOffset(0x0000);
    std::string hex;
    makePayload(255, hex);
    ASSERT_EQ(writePage(hex, 255, true), IS_OP_OK);
    ASSERT_EQ(writePage(hex, 255, true), IS_OP_OK);

    expireOldest();
    EXPECT_EQ(reap(), IS_OP_ERROR);
    EXPECT_EQ(pending(), 0);
    EXPECT_EQ(offset(), 0);
}

/**
 * Acknowledgements that arrive split across reads must each be counted once. A read can return the tail of one
 * acknowledgement together with the head of the next, and the head must survive the match of the first.
 */
TEST_F(IsbPageWriteTest, AcknowledgementsSplitAcrossReadsAreEachCounted)
{
    setWindow(3);
    setOffset(0x0000);
    std::string hex;
    makePayload(255, hex);
    for (int i = 0; i < 3; i++)
        ASSERT_EQ(writePage(hex, 255, true), IS_OP_OK);

    const char* pieces[] = {".\r", "\n.\r", "\n.", "\r\n"};
    for (const char* piece : pieces) {
        portWrite(peer_, (const uint8_t*)piece, strlen(piece));
        for (int i = 0; i < 10; i++) {
            reap();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    for (int i = 0; i < 100 && pending() > 0; i++) {
        reap();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    EXPECT_EQ(pending(), 0);
    EXPECT_EQ(offset(), 765);
}
