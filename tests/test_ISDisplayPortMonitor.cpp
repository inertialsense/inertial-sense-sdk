/**
 * @file test_ISDisplayPortMonitor.cpp
 * @brief Tests for the cltool port monitor display (DID_PORT_MONITOR, DID_GPX_PORT_MONITOR) KiB and KiB/s formatting.
 *
 * Covers the 4-significant-digit rule with at most 3 decimals, trailing-zero trimming, the guarantee that any nonzero
 * count is visible, buffer safety, and the formatted port monitor view. The display labels 1024-byte units KiB and KiB/s.
 *
 * @author Tyler Sheffield on 2026-12-17
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */
#include <gtest/gtest.h>

#include <cstring>
#include <string>

#include "ISDisplay.h"
#include "data_sets.h"

namespace {

/**
 * Formats a byte count with cInertialSenseDisplay::FormatKibiBytes().
 *
 * @param bytes the byte count (or bytes per second) to format
 * @return the formatted KiB text, without a unit label
 */
std::string kib(uint32_t bytes) {
    char buf[16];
    cInertialSenseDisplay::FormatKibiBytes(bytes, buf, sizeof(buf));
    return buf;
}

TEST(ISDisplayPortMonitor, ZeroShowsZero) { EXPECT_EQ(kib(0), "0"); }

TEST(ISDisplayPortMonitor, SubKbValuesKeepPrecision) {
    EXPECT_EQ(kib(900), "0.879");  // 900 bytes/s, not "0 KB/s"
    EXPECT_EQ(kib(300), "0.293");  // 300 byte total, not "0 Kbytes" as before
}

TEST(ISDisplayPortMonitor, DecimalsCappedAtThree) {  // x.yyy: 4 significant digits would need 4 decimals below 1 KiB, but the display shows at most 3
    EXPECT_EQ(kib(331), "0.323");                    // 0.3232
    EXPECT_EQ(kib(17), "0.017");                     // 0.0166
    EXPECT_EQ(kib(2503), "2.444");
}

TEST(ISDisplayPortMonitor, RoundsToNearest) {  // Rounds to the nearest displayed digit, not truncating
    EXPECT_EQ(kib(2400), "2.344");             // 2.34375 -> down
    EXPECT_EQ(kib(2401), "2.345");             // 2.34473 -> up
    EXPECT_EQ(kib(2402), "2.346");             // 2.34570 -> up
    EXPECT_EQ(kib(12641), "12.34");            // 12.3447 -> down
    EXPECT_EQ(kib(12647), "12.35");            // 12.3506 -> up
    EXPECT_EQ(kib(124500), "121.6");           // 121.582 -> up
}

TEST(ISDisplayPortMonitor, RoundingCarriesIntoTheNextDigit) {  // Rounding up can carry into a new integer digit; the result is still correct and has no stray decimals
    EXPECT_EQ(kib(1023), "0.999");                             // 0.99902
    EXPECT_EQ(kib(10239), "9.999");                            // 9.99902
    EXPECT_EQ(kib(102399), "100");                             // 99.99902 -> "100.00" -> "100"
    EXPECT_EQ(kib(1023999), "1000");                           // 999.99902 -> "1000.0" -> "1000"
}

TEST(ISDisplayPortMonitor, NonzeroNeverShowsZero) {
    // The smallest nonzero count (1 byte) already rounds to 0.001, so these cases do not reach the 0.001 floor in FormatKibiBytes(); that floor is a safety net for fractional counters.
    EXPECT_EQ(kib(1), "0.001");
    EXPECT_EQ(kib(2), "0.002");
}

TEST(ISDisplayPortMonitor, TrailingZerosTrimmed) {
    EXPECT_EQ(kib(1024), "1");
    EXPECT_EQ(kib(1536), "1.5");
    EXPECT_EQ(kib(10240), "10");
}

TEST(ISDisplayPortMonitor, FourSignificantDigits) {
    EXPECT_EQ(kib(12641), "12.34");   // 12.3447
    EXPECT_EQ(kib(124500), "121.6");  // 121.582
    EXPECT_EQ(kib(1024 * 9999), "9999");
}

TEST(ISDisplayPortMonitor, LargeValuesKeepAllIntegerDigits) {
    EXPECT_EQ(kib(1024 * 12345), "12345");
    EXPECT_EQ(kib(0xFFFFFFFF), "4194304");
}

TEST(ISDisplayPortMonitor, SmallBufferIsSafe) {
    char buf[4];
    EXPECT_EQ(cInertialSenseDisplay::FormatKibiBytes(124500, buf, sizeof(buf)), 0);
    EXPECT_STREQ(buf, "");
    EXPECT_EQ(cInertialSenseDisplay::FormatKibiBytes(1, nullptr, 0), 0);
}

TEST(ISDisplayPortMonitor, ViewShowsSubKbRates) {
    port_monitor_t mon;
    memset(&mon, 0, sizeof(mon));
    mon.activePorts = 1;
    mon.port[0].portInfo = PORT_MON_PORT_TYPE_USB | 3;
    mon.port[0].rxBytes = 300;
    mon.port[0].rxBytesPerSec = 900;
    p_data_hdr_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.id = DID_GPX_PORT_MONITOR;

    cInertialSenseDisplay display;
    const std::string str = display.DataToStringPortMonitor(mon, hdr);
    EXPECT_NE(str.find("rx:  0.293 KiB,  0.879 KiB/s"), std::string::npos) << str;
    EXPECT_EQ(str.find("KB"), std::string::npos) << str;  // 1024-byte units are labeled KiB, never KB
}

}  // namespace
