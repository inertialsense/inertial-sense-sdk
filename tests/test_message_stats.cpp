/**
 * @file test_message_stats.cpp
 * @brief SN-8308: unit tests for MessageStats, the per-protocol message counting shared by EvalTool and cltool.
 *
 * Covers the counting and dt bookkeeping behind EvalTool's Log Summary and cltool's stream stats display. The tests call
 * MessageStats::append() directly with non-ISB protocol types, so they do not depend on cISDataMappings being
 * initialized; only the ISB path (DID lookups) needs that, and it is not what is under test here.
 *
 * @author Hephaestus Claudius-Maximus on 2026-07-20
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <gtest/gtest.h>

#include "message_stats.h"
#include "ISComm.h"

TEST(MessageStats, InitialStateIsEmpty) {
    MessageStats::mul_stats_t stats;
    EXPECT_TRUE(stats.isb.empty());
    EXPECT_TRUE(stats.nmea.empty());
    EXPECT_TRUE(stats.ublox.empty());
    EXPECT_TRUE(stats.rtcm3.empty());
    EXPECT_EQ(stats.ack.count, 0);
    EXPECT_EQ(stats.parseError.count, 0);
}

TEST(MessageStats, FirstAppendCreatesEntryWithCountOne) {
    MessageStats::mul_stats_t stats;
    MessageStats::append("", stats, _PTYPE_NMEA, /*id=*/1234, /*bytes=*/50, /*timeMs=*/1000);

    ASSERT_EQ(stats.nmea.count(1234), 1u);
    const MessageStats::stats_t &s = stats.nmea.at(1234);
    EXPECT_EQ(s.count, 1);
    EXPECT_EQ(s.timeMs, 1000u);
    EXPECT_EQ(s.prevTimeMs, 1000u);   // first sample: prev == current, so dt reads as 0
    EXPECT_EQ(s.bytes, 50u);
}

TEST(MessageStats, RepeatedAppendsIncrementCountAndTrackDt) {
    MessageStats::mul_stats_t stats;
    MessageStats::append("", stats, _PTYPE_NMEA, 1234, 50, 1000);
    MessageStats::append("", stats, _PTYPE_NMEA, 1234, 50, 1500);
    MessageStats::append("", stats, _PTYPE_NMEA, 1234, 50, 2100);

    const MessageStats::stats_t &s = stats.nmea.at(1234);
    EXPECT_EQ(s.count, 3);
    // dt is derived by callers (e.g. MessageStats::summary()) as timeMs - prevTimeMs.
    EXPECT_EQ(s.timeMs, 2100u);
    EXPECT_EQ(s.prevTimeMs, 1500u);
    EXPECT_EQ(s.timeMs - s.prevTimeMs, 600u);
}

TEST(MessageStats, BytesPerSecondResetsOnceWindowElapses) {
    MessageStats::mul_stats_t stats;
    MessageStats::append("", stats, _PTYPE_NMEA, 1234, 50, 1000);   // startTimeMs := 1000
    MessageStats::append("", stats, _PTYPE_NMEA, 1234, 50, 1500);   // dtMs=500 <1000s window: no rate update yet

    {
        const MessageStats::stats_t &s = stats.nmea.at(1234);
        EXPECT_EQ(s.bytesPerSec, 0);
        EXPECT_EQ(s.bytes, 100u);   // accumulating, not yet flushed
    }

    MessageStats::append("", stats, _PTYPE_NMEA, 1234, 50, 2100);   // dtMs=1100 >=1000: flush window

    const MessageStats::stats_t &s = stats.nmea.at(1234);
    EXPECT_EQ(s.bytesPerSec, (1000 * 150) / 1100);
    EXPECT_EQ(s.bytes, 0u);   // reset after computing the rate
}

TEST(MessageStats, DifferentIdsGetIndependentEntries) {
    MessageStats::mul_stats_t stats;
    MessageStats::append("", stats, _PTYPE_NMEA, 1111, 10, 1000);
    MessageStats::append("", stats, _PTYPE_NMEA, 2222, 20, 1000);

    ASSERT_EQ(stats.nmea.size(), 2u);
    EXPECT_EQ(stats.nmea.at(1111).count, 1);
    EXPECT_EQ(stats.nmea.at(2222).count, 1);
    EXPECT_EQ(stats.nmea.at(1111).bytes, 10u);
    EXPECT_EQ(stats.nmea.at(2222).bytes, 20u);
}

TEST(MessageStats, ProtocolTypesAreTrackedInSeparateBuckets) {
    MessageStats::mul_stats_t stats;
    MessageStats::append("", stats, _PTYPE_NMEA, 1, 10, 1000);
    MessageStats::append("", stats, _PTYPE_RTCM3, 1005, 20, 1000);
    MessageStats::append("", stats, _PTYPE_INERTIAL_SENSE_ACK, 0, 5, 1000);
    MessageStats::append("", stats, _PTYPE_PARSE_ERROR, 0, 1, 1000);

    EXPECT_EQ(stats.nmea.size(), 1u);
    EXPECT_EQ(stats.rtcm3.size(), 1u);
    EXPECT_EQ(stats.ack.count, 1);
    EXPECT_EQ(stats.parseError.count, 1);

    // Buckets are independent: touching one doesn't perturb the others.
    EXPECT_TRUE(stats.ublox.empty());
}

TEST(MessageStats, ClearResetsAllBucketsAndHistory) {
    MessageStats ms;
    ms.history.push_back("some event");
    MessageStats::append("", ms.stats, _PTYPE_NMEA, 1, 10, 1000);
    MessageStats::append("", ms.stats, _PTYPE_RTCM3, 1005, 20, 1000);
    ms.update = true;

    ms.clear();

    EXPECT_TRUE(ms.stats.isb.empty());
    EXPECT_TRUE(ms.stats.nmea.empty());
    EXPECT_TRUE(ms.stats.rtcm3.empty());
    EXPECT_TRUE(ms.history.empty());
    EXPECT_FALSE(ms.update);
    EXPECT_FALSE(ms.historyPaused);
}

TEST(MessageStats, ClearResetsEveryProtocolBucket) {
    // clear() previously reset only the ISB, NMEA, u-blox and RTCM3 maps, so Septentrio, NovAtel, ACK and parse-error
    // counts carried over into the next capture.
    MessageStats ms;
    MessageStats::append("", ms.stats, _PTYPE_SEPTENTRIO_SBF, 4007, 30, 1000);
    MessageStats::append("", ms.stats, _PTYPE_SEPTENTRIO_REPLY, 1, 30, 1000);
    MessageStats::append("", ms.stats, _PTYPE_NOVATEL, 42, 30, 1000);
    MessageStats::append("", ms.stats, _PTYPE_INERTIAL_SENSE_ACK, 0, 10, 1000);
    MessageStats::append("", ms.stats, _PTYPE_PARSE_ERROR, 0, 10, 1000);
    ASSERT_FALSE(ms.stats.novatel.empty());

    ms.clear();

    EXPECT_TRUE(ms.stats.sept_sbf.empty());
    EXPECT_TRUE(ms.stats.sept_reply.empty());
    EXPECT_TRUE(ms.stats.novatel.empty());
    EXPECT_EQ(ms.stats.ack.count, 0);
    EXPECT_EQ(ms.stats.parseError.count, 0);
}
