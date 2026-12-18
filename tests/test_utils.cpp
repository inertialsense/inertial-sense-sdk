/**
 * @file test_utils.cpp
 * @brief a collection of functions and classes that might be useful when writing/running unit tests
 *
 * Also includes a few unit tests for testing utils::*
 *
 * The tests for compareFirmwareVersions() cover each version field at its boundary values, the precedence of a higher field
 * over every lower one, and versions parsed from strings as the firmware updater does.
 *
 * @author Kyle Mallory on 1/18/24.
 * @copyright Copyright (c) 2025-2026 Inertial Sense, Inc. All rights reserved.
 */

#include <string>
#include <vector>
#include <regex>

#include <gtest/gtest.h>

#include "test_utils.h"
#include "util.h"

TEST(test_utils, Format_devInfo) {
    dev_info_t devInfo = { };

    std::string origStr = "SN102934: IMX-5.0 fw2.1.7-devel.128 E753C.83 deadbeaf 2024-09-18 15:35:43 (p12 cmp)";      // with a comma after the hardware info
    uint16_t dvBits = utils::devInfoFromString(origStr, devInfo);

    // Test the output of various alternative formatting
    std::string devInfoStr = utils::devInfoToString(devInfo, utils::DV_BIT_SERIALNO);
    EXPECT_EQ(devInfoStr, "SN102934:");

    devInfoStr = utils::devInfoToString(devInfo, utils::DV_BIT_HARDWARE_INFO);
    EXPECT_EQ(devInfoStr, "IMX-5.0");

    devInfoStr = utils::devInfoToString(devInfo, utils::DV_BIT_FIRMWARE_VER);
    EXPECT_EQ(devInfoStr, "fw2.1.7-devel.128");

    devInfoStr = utils::devInfoToString(devInfo, utils::DV_BIT_BUILD_KEY);
    EXPECT_EQ(devInfoStr, "e753c.83");

    devInfoStr = utils::devInfoToString(devInfo, utils::DV_BIT_BUILD_COMMIT);
    EXPECT_EQ(devInfoStr, "deadbeaf");

    devInfoStr = utils::devInfoToString(devInfo, utils::DV_BIT_BUILD_DATE);
    EXPECT_EQ(devInfoStr, "2024-09-18");

    devInfoStr = utils::devInfoToString(devInfo, utils::DV_BIT_BUILD_TIME);
    EXPECT_EQ(devInfoStr, "15:35:43");

    devInfoStr = utils::devInfoToString(devInfo, utils::DV_BIT_ADDITIONAL_INFO);
    EXPECT_EQ(devInfoStr, "(p12 cmp)");


    devInfoStr = utils::devInfoToString(devInfo, utils::DV_BIT_SERIALNO | utils::DV_BIT_HARDWARE_INFO | utils::DV_BIT_FIRMWARE_VER);
    EXPECT_EQ(devInfoStr, "SN102934: IMX-5.0 fw2.1.7-devel.128");

    devInfoStr = utils::devInfoToString(devInfo, utils::DV_BIT_BUILD_DATE | utils::DV_BIT_BUILD_TIME);
    EXPECT_EQ(devInfoStr, "2024-09-18 15:35:43");

    devInfoStr = utils::devInfoToString(devInfo);
    EXPECT_EQ(devInfoStr, "SN102934: IMX-5.0 fw2.1.7-devel.128 deadbeaf e753c.83 20240918 153543 (p12 cmp)");
}


TEST(test_utils, FormatAndParse_devInfo) {
    dev_info_t devInfo = { };

    std::string origStr;
    uint16_t dvBits = 0;

    // test legacy formats
    origStr = "SN102934: IMX-5.0, fw2.1.7 b83c 2024-09-18 15:35:43 (p12 cmp)";      // with a comma after the hardware info
    EXPECT_EQ(dvBits = utils::devInfoFromString(origStr, devInfo), 319) << "Unable to parse '" << origStr << "'" << std::endl;
    std::string devInfoStr = utils::devInfoToString(devInfo, dvBits);
    EXPECT_EQ(devInfoStr, "SN102934: IMX-5.0 fw2.1.7-rc b83 2024-09-18 15:35:43 (p12 cmp)");

    origStr = "SN032014: uINS-3.2 fw1.0.9 b12 2022-11-03 00:31:18 (p0)";      // with-out the comma after the hardware info
    EXPECT_EQ(dvBits = utils::devInfoFromString(origStr, devInfo), 319) << "Unable to parse '" << origStr << "'" << std::endl;
    devInfoStr = utils::devInfoToString(devInfo, dvBits);
    EXPECT_EQ(devInfoStr, "SN032014: uINS-3.2 fw1.0.9 b12 2022-11-03 00:31:18 (p0)");

    origStr = "SN23914: GPX-1.0 fw0.1.12 b0 2023-11-03 9:09:13 ()";
    EXPECT_EQ(dvBits = utils::devInfoFromString(origStr, devInfo), 319) << "Unable to parse '" << origStr << "'" << std::endl;
    devInfoStr = utils::devInfoToString(devInfo, dvBits);
    EXPECT_EQ(devInfoStr, "SN023914: GPX-1.0 fw0.1.12 2023-11-03 09:09:13");

    origStr = "SN505192: IMX-5.1.0 fw0.1.12.8 b123 2025-07-31 13:38:22";
    EXPECT_EQ(dvBits = utils::devInfoFromString(origStr, devInfo), 63) << "Unable to parse '" << origStr << "'" << std::endl;
    devInfoStr = utils::devInfoToString(devInfo, dvBits);
    EXPECT_EQ(devInfoStr, "SN505192: IMX-5.1 fw0.1.12.8 b123 2025-07-31 13:38:22");

    origStr = "SN98712178: GPX-1.0.4 fw2.18.5.3 b123c 2025-08-22 18:56:03";
    EXPECT_EQ(dvBits = utils::devInfoFromString(origStr, devInfo), 1087) << "Unable to parse '" << origStr << "'" << std::endl;
    devInfoStr = utils::devInfoToString(devInfo, dvBits);
    EXPECT_EQ(devInfoStr, "SN98712178: GPX-1.0.4 fw2.18.5-rc.3 b123 2025-08-22 18:56:03");


    // newer 2.1.0 format
    origStr = "SN102934: IMX-5.0 fw2.1.7-rc.83 9d849cba 1739C.5 2024-09-18 15:35:43 (p12 cmp)";
    EXPECT_EQ(dvBits = utils::devInfoFromString(origStr, devInfo), 383) << "Unable to parse '" << origStr << "'" << std::endl;
    devInfoStr = utils::devInfoToString(devInfo, dvBits);
    EXPECT_EQ(devInfoStr, "SN102934: IMX-5.0 fw2.1.7-rc.83 9d849cba 1739c.5 2024-09-18 15:35:43 (p12 cmp)");

    origStr = "SN102934: IMX-5.0 fw2.1.7 b83 2024-09-18 15:35:43 (p12 cmp)";
    EXPECT_EQ(dvBits = utils::devInfoFromString(origStr, devInfo), 319) << "Unable to parse '" << origStr << "'" << std::endl;
    devInfoStr = utils::devInfoToString(devInfo, dvBits);
    EXPECT_EQ(devInfoStr, "SN102934: IMX-5.0 fw2.1.7 b83 2024-09-18 15:35:43 (p12 cmp)");
}

TEST(test_utils, parse_devInfo_from_filename) {
    dev_info_t devInfo = { };

    std::string origStr;
    uint16_t dvBits = 0;

    // test legacy formats
    origStr = "IS_IMX-5_v2.0.6_b80_2024-05-30_145347.hex";
    EXPECT_EQ(dvBits = utils::devInfoFromString(origStr, devInfo), 62) << "Unable to parse '" << origStr << "'" << std::endl;
    std::string devInfoStr = utils::devInfoToString(devInfo, dvBits);
    EXPECT_EQ(devInfoStr, "IMX-5.0 fw2.0.6 b80 2024-05-30 14:53:47");


    origStr = "IS_GPX-1_v2.3.0-snap.153+2024-12-17_002837.encrypted.bin";
    EXPECT_EQ(dvBits = utils::devInfoFromString(origStr, devInfo), 54) << "Unable to parse '" << origStr << "'" << std::endl;
    devInfoStr = utils::devInfoToString(devInfo, dvBits);
    EXPECT_EQ(devInfoStr, "GPX-1.0 fw2.3.0-snap.153 2024-12-17 00:28:37");

    // origStr = "cxd5610_v0.134_lib.efpk"  // this is be ignored
    // EXPECT_EQ(dvBits = utils::devInfoFromString(origStr, devInfo), 54) << "Unable to parse '" << origStr << "'" << std::endl;
    // devInfoStr = utils::devInfoToString(devInfo, dvBits);
    // EXPECT_EQ(devInfoStr, "GPX-1.0 fw2.3.0-snap.153 2024-12-17 00:28:37");

}

// ============================================================
// hdwIdToString — packed-id renderer for the SeriesId/device-label path.
// ============================================================

TEST(test_utils, hdwIdToString_renders_imx_5_0) {
    EXPECT_EQ(utils::hdwIdToString(IS_HARDWARE_IMX_5_0), "IMX-5.0");
}

TEST(test_utils, hdwIdToString_renders_imx_6_0) {
    EXPECT_EQ(utils::hdwIdToString(IS_HARDWARE_IMX_6_0), "IMX-6.0");
}

TEST(test_utils, hdwIdToString_renders_gpx_1_0) {
    EXPECT_EQ(utils::hdwIdToString(IS_HARDWARE_GPX_1_0), "GPX-1.0");
}

TEST(test_utils, hdwIdToString_renders_uins_3_2) {
    EXPECT_EQ(utils::hdwIdToString(IS_HARDWARE_UINS_3_2), "uINS-3.2");
}

TEST(test_utils, hdwIdToString_renders_peripherals) {
    EXPECT_EQ(utils::hdwIdToString(IS_HDW_SONY_CXD5610),  "CXD-5.6");
    EXPECT_EQ(utils::hdwIdToString(IS_HDW_TESSIO_6),      "STM-6.0");
    EXPECT_EQ(utils::hdwIdToString(ENCODE_HDW_ID(IS_HDW_GNSS_NOVATEL, 7, 0)), "NOV-7.0");
}

TEST(test_utils, hdwIdToString_unknown_type_renders_question_marks) {
    // type=63 isn't in eIsHardwareType, so the type-name table falls
    // through to the placeholder. Major/minor still render.
    const uint16_t hdwId = ENCODE_HDW_ID(63, 9, 17);
    EXPECT_EQ(utils::hdwIdToString(hdwId), "\?\?\?-9.17");
}

TEST(test_utils, hdwIdToString_zero_renders_unknown_zero) {
    // IS_HARDWARE_NONE — type=UNKNOWN renders as "???"
    EXPECT_EQ(utils::hdwIdToString(IS_HARDWARE_NONE), "\?\?\?-0.0");
}

TEST(test_utils, hdwIdToString_matches_getHardwareAsString_when_no_subrev) {
    // The packed-id form drops sub-rev bytes 2/3; getHardwareAsString
    // with showRev=true must agree when those bytes are zero. This is
    // the contract that lets the refactor inline hdwIdToString.
    dev_info_t info{};
    info.hardwareType   = IS_HARDWARE_TYPE_IMX;
    info.hardwareVer[0] = 5;
    info.hardwareVer[1] = 0;
    info.hardwareVer[2] = 0;
    info.hardwareVariant = 0;
    EXPECT_EQ(utils::getHardwareAsString(info, utils::DV_BIT_HARDWARE_REV),
              utils::hdwIdToString(ENCODE_DEV_INFO_TO_HDW_ID(info)));
}

TEST(test_utils, getHardwareAsString_still_renders_subrev_when_present) {
    // The refactor must not regress sub-rev rendering.
    dev_info_t info{};
    info.hardwareType   = IS_HARDWARE_TYPE_IMX;
    info.hardwareVer[0] = 5;
    info.hardwareVer[1] = 0;
    info.hardwareVer[2] = 1;
    info.hardwareVariant = 0;
    EXPECT_EQ(utils::getHardwareAsString(info, utils::DV_BIT_HARDWARE_REV), "IMX-5.0.1");

    info.hardwareVariant = 7;
    EXPECT_EQ(utils::getHardwareAsString(info, utils::DV_BIT_HARDWARE_REV|utils::DV_BIT_HARDWARE_VARIANT), "IMX-5.0.1 (v7)");

    EXPECT_EQ(utils::getHardwareAsString(info), "IMX-5.0");
}

// ============================================================
// DEV_INFO_MATCHES_HDW_ID — wildcard-aware hardware-ID matching.
//
// SN-8386 regression: the previous implementation was a flat bitwise-subset
// check ((full & hdwId) == full) across the whole packed ID, which is NOT
// equivalent to a per-field wildcard match. IS_HARDWARE_TYPE_UINS (1) and
// IS_HARDWARE_TYPE_EVB (2) are both bit-subsets of IS_HARDWARE_TYPE_IMX (3),
// so uINS/EVB devices wrongly matched IS_HARDWARE_IMX (major/minor wildcard).
// ============================================================

static dev_info_t makeDevInfo(int hdwType, int major, int minor) {
    dev_info_t info{};
    info.hardwareType = (uint16_t)hdwType;
    info.hardwareVer[0] = (uint8_t)major;
    info.hardwareVer[1] = (uint8_t)minor;
    return info;
}

TEST(test_utils, devInfoMatchesHdwId_wildcardMatchesAnyVersionOfItsOwnType) {
    EXPECT_TRUE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_IMX, 5, 0), IS_HARDWARE_IMX));
    EXPECT_TRUE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_IMX, 6, 0), IS_HARDWARE_IMX));
    EXPECT_TRUE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_IMX, 7, 3), IS_HARDWARE_IMX)); // hypothetical future IMX
    EXPECT_TRUE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_GPX, 1, 0), IS_HARDWARE_GPX));
}

TEST(test_utils, devInfoMatchesHdwId_wildcardRejectsOtherTypes) {
    // The SN-8386 regression: these must NOT match IS_HARDWARE_IMX.
    EXPECT_FALSE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_UINS, 3, 2), IS_HARDWARE_IMX));
    EXPECT_FALSE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_EVB, 2, 0), IS_HARDWARE_IMX));
    EXPECT_FALSE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_GPX, 1, 0), IS_HARDWARE_IMX));
    EXPECT_FALSE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_IMX, 6, 0), IS_HARDWARE_GPX));
}

TEST(test_utils, devInfoMatchesHdwId_exactMatchStillRequiresAllFields) {
    EXPECT_TRUE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_IMX, 5, 0), IS_HARDWARE_IMX_5_0));
    EXPECT_FALSE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_IMX, 6, 0), IS_HARDWARE_IMX_5_0));
    EXPECT_FALSE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_IMX, 5, 1), IS_HARDWARE_IMX_5_0));
    EXPECT_TRUE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_UINS, 3, 2), IS_HARDWARE_UINS_3_2));
    EXPECT_FALSE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_EVB, 2, 0), IS_HARDWARE_UINS_3_2));
}

TEST(test_utils, devInfoMatchesHdwId_anyWildcardMatchesEveryType) {
    EXPECT_TRUE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_IMX, 5, 0), IS_HARDWARE_ANY));
    EXPECT_TRUE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_UINS, 3, 2), IS_HARDWARE_ANY));
    EXPECT_TRUE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_EVB, 2, 0), IS_HARDWARE_ANY));
    EXPECT_TRUE(DEV_INFO_MATCHES_HDW_ID(makeDevInfo(IS_HARDWARE_TYPE_GPX, 1, 0), IS_HARDWARE_ANY));
}

// ============================================================
// deviceIdString — the canonical "<hdw>::SN<n>" composer.
// ============================================================

TEST(test_utils, deviceIdString_canonical_format) {
    EXPECT_EQ(utils::deviceIdString(IS_HARDWARE_IMX_5_0, 519465u),
              "IMX-5.0::SN519465");
}

TEST(test_utils, deviceIdString_zero_serial_renders_zero) {
    EXPECT_EQ(utils::deviceIdString(IS_HARDWARE_GPX_1_0, 0u),
              "GPX-1.0::SN0");
}

TEST(test_utils, deviceIdString_unknown_hdw_with_serial) {
    // Filename-fallback path: serial known, hdwId unknown (zero).
    EXPECT_EQ(utils::deviceIdString(0u, 12345u), "\?\?\?-0.0::SN12345");
}

TEST(test_utils, deviceIdString_max_uint64_serial) {
    // Sanity: large serials don't overflow the std::to_string path.
    const uint64_t big = static_cast<uint64_t>(1) << 40;
    EXPECT_EQ(utils::deviceIdString(IS_HARDWARE_IMX_5_0, big),
              "IMX-5.0::SN1099511627776");
}

// ============================================================
// parseHardwareFromString / parseFirmwareFromString — round-trip
// (added on develop in SN-7891 firmware-update durability work).
// ============================================================

TEST(test_utils, parseHardwareFromString_roundtrip) {
    dev_info_t devInfo = {};

    ASSERT_TRUE(utils::parseHardwareFromString("IMX-5.0", devInfo));
    EXPECT_EQ(devInfo.hardwareType, IS_HARDWARE_TYPE_IMX);
    EXPECT_EQ(devInfo.hardwareVer[0], 5);
    EXPECT_EQ(devInfo.hardwareVer[1], 0);
    EXPECT_EQ(devInfo.hardwareVer[2], 0);
    EXPECT_EQ(devInfo.hardwareVariant, 0);

    ASSERT_TRUE(utils::parseHardwareFromString("GPX-1.0.2", devInfo));
    EXPECT_EQ(devInfo.hardwareType, IS_HARDWARE_TYPE_GPX);
    EXPECT_EQ(devInfo.hardwareVer[0], 1);
    EXPECT_EQ(devInfo.hardwareVer[1], 0);
    EXPECT_EQ(devInfo.hardwareVer[2], 2);

    ASSERT_TRUE(utils::parseHardwareFromString("uINS-3.2.1.4", devInfo));
    EXPECT_EQ(devInfo.hardwareType, IS_HARDWARE_TYPE_UINS);
    EXPECT_EQ(devInfo.hardwareVer[0], 3);
    EXPECT_EQ(devInfo.hardwareVer[1], 2);
    EXPECT_EQ(devInfo.hardwareVer[2], 1);
    EXPECT_EQ(devInfo.hardwareVariant, 4);

    // Round-trip: emit then parse.
    devInfo = {};
    devInfo.hardwareType = IS_HARDWARE_TYPE_IMX;
    devInfo.hardwareVer[0] = 5; devInfo.hardwareVer[1] = 1;
    std::string s = utils::getHardwareAsString(devInfo);
    dev_info_t parsed = {};
    ASSERT_TRUE(utils::parseHardwareFromString(s, parsed));
    EXPECT_EQ(parsed.hardwareType, devInfo.hardwareType);
    EXPECT_EQ(parsed.hardwareVer[0], devInfo.hardwareVer[0]);
    EXPECT_EQ(parsed.hardwareVer[1], devInfo.hardwareVer[1]);

    // Malformed input is rejected without mutating devInfo.
    dev_info_t before = parsed;
    EXPECT_FALSE(utils::parseHardwareFromString("", parsed));
    EXPECT_FALSE(utils::parseHardwareFromString("IMX", parsed));
    EXPECT_FALSE(utils::parseHardwareFromString("BOGUS-1.0", parsed));
    EXPECT_EQ(parsed.hardwareType, before.hardwareType);
    EXPECT_EQ(parsed.hardwareVer[0], before.hardwareVer[0]);
}

TEST(test_utils, parseFirmwareFromString_roundtrip) {
    dev_info_t devInfo = {};

    ASSERT_TRUE(utils::parseFirmwareFromString("fw3.0.0", devInfo));
    EXPECT_EQ(devInfo.firmwareVer[0], 3);
    EXPECT_EQ(devInfo.firmwareVer[1], 0);
    EXPECT_EQ(devInfo.firmwareVer[2], 0);
    EXPECT_EQ(devInfo.firmwareVer[3], 0);
    EXPECT_EQ(devInfo.buildType, 0);

    ASSERT_TRUE(utils::parseFirmwareFromString("fw3.0.0-devel.175", devInfo));
    EXPECT_EQ(devInfo.firmwareVer[0], 3);
    EXPECT_EQ(devInfo.firmwareVer[3], 175);
    EXPECT_EQ(devInfo.buildType, 'd');

    ASSERT_TRUE(utils::parseFirmwareFromString("2.1.7-rc.83", devInfo)); // no 'fw' prefix
    EXPECT_EQ(devInfo.firmwareVer[0], 2);
    EXPECT_EQ(devInfo.firmwareVer[1], 1);
    EXPECT_EQ(devInfo.firmwareVer[2], 7);
    EXPECT_EQ(devInfo.firmwareVer[3], 83);
    EXPECT_EQ(devInfo.buildType, 'c');

    // Round-trip: emit then parse.
    dev_info_t src = {};
    src.firmwareVer[0] = 2; src.firmwareVer[1] = 4; src.firmwareVer[2] = 0; src.firmwareVer[3] = 12;
    src.buildType = 's';
    std::string s = utils::getFirmwareAsString(src);
    dev_info_t parsed = {};
    ASSERT_TRUE(utils::parseFirmwareFromString(s, parsed));
    EXPECT_EQ(parsed.firmwareVer[0], src.firmwareVer[0]);
    EXPECT_EQ(parsed.firmwareVer[1], src.firmwareVer[1]);
    EXPECT_EQ(parsed.firmwareVer[2], src.firmwareVer[2]);
    EXPECT_EQ(parsed.firmwareVer[3], src.firmwareVer[3]);
    EXPECT_EQ(parsed.buildType, src.buildType);

    // Legacy '-r' production suffix: must normalise to buildType == 0 (same as no suffix).
    ASSERT_TRUE(utils::parseFirmwareFromString("fw3.0.0-r", devInfo));
    EXPECT_EQ(devInfo.firmwareVer[0], 3);
    EXPECT_EQ(devInfo.firmwareVer[1], 0);
    EXPECT_EQ(devInfo.firmwareVer[2], 0);
    EXPECT_EQ(devInfo.firmwareVer[3], 0);
    EXPECT_EQ(devInfo.buildType, 0);

    // ISBL "firmware_ver" like "ISbl.v6j **BOOTLOADER**" is not parseable — helper returns false,
    // caller leaves fields at whatever they were.
    EXPECT_FALSE(utils::parseFirmwareFromString("ISbl.v6j **BOOTLOADER**", parsed));
}

/*
 * utils::globToRegex()
 *
 * Regression origin: cltool passed its -c port specifier straight into
 * PortManager::discoverPorts(), which consumes a REGEX. The default specifier is the all-ports token
 * "*" -- a valid glob and an invalid regex ('*' with nothing to repeat) -- so std::regex's constructor
 * threw std::regex_error out of a port scan, aborting a 15-device firmware update AFTER every device had
 * been reset into its bootloader, while cltool reported success. The single most important property below
 * is therefore simply that the output always compiles.
 */

/** Every output must be a compilable regex -- this is the invariant whose violation caused the outage. */
TEST(test_utils, globToRegex_output_always_compiles) {
    for (const char* spec : { "*", "", "?", "**", "*.*", "/dev/ttyACM*", "a,b,,c", "[a-z]", "+", "(", ")",
                              "a+b", "$^", "{2}", "\\", "tcp://host.local:45007", "*,*" }) {
        const std::string pattern = utils::globToRegex(spec);
        EXPECT_NO_THROW({ std::regex re(pattern); }) << "spec '" << spec << "' produced '" << pattern << "'";
    }
}

TEST(test_utils, globToRegex_star_matches_everything) {
    std::regex re(utils::globToRegex("*"));
    EXPECT_TRUE(std::regex_match(std::string("/dev/ttyACM0"), re));
    EXPECT_TRUE(std::regex_match(std::string("tcp://127.0.0.1:45007"), re));
    EXPECT_TRUE(std::regex_match(std::string("COM3"), re));
}

TEST(test_utils, globToRegex_empty_matches_everything) {
    std::regex re(utils::globToRegex(""));
    EXPECT_TRUE(std::regex_match(std::string("/dev/ttyACM0"), re));
}

TEST(test_utils, globToRegex_literal_name_matches_only_itself) {
    std::regex re(utils::globToRegex("/dev/ttyACM0"));
    EXPECT_TRUE(std::regex_match(std::string("/dev/ttyACM0"), re));
    EXPECT_FALSE(std::regex_match(std::string("/dev/ttyACM1"), re));
    EXPECT_FALSE(std::regex_match(std::string("/dev/ttyACM01"), re));   // full match, not a prefix
}

/** '.' must be escaped, or a hostname would match unrelated names differing at that character. */
TEST(test_utils, globToRegex_escapes_dot) {
    std::regex re(utils::globToRegex("tcp://host.local:45007"));
    EXPECT_TRUE(std::regex_match(std::string("tcp://host.local:45007"), re));
    EXPECT_FALSE(std::regex_match(std::string("tcp://hostXlocal:45007"), re));
}

TEST(test_utils, globToRegex_star_expands_within_a_name) {
    std::regex re(utils::globToRegex("/dev/ttyACM*"));
    EXPECT_TRUE(std::regex_match(std::string("/dev/ttyACM0"), re));
    EXPECT_TRUE(std::regex_match(std::string("/dev/ttyACM14"), re));
    EXPECT_TRUE(std::regex_match(std::string("/dev/ttyACM"), re));       // '*' allows zero characters
    EXPECT_FALSE(std::regex_match(std::string("/dev/ttyUSB0"), re));
}

TEST(test_utils, globToRegex_question_mark_matches_exactly_one) {
    std::regex re(utils::globToRegex("/dev/ttyACM?"));
    EXPECT_TRUE(std::regex_match(std::string("/dev/ttyACM0"), re));
    EXPECT_FALSE(std::regex_match(std::string("/dev/ttyACM14"), re));
    EXPECT_FALSE(std::regex_match(std::string("/dev/ttyACM"), re));
}

TEST(test_utils, globToRegex_comma_list_becomes_alternation) {
    std::regex re(utils::globToRegex("/dev/ttyACM0,/dev/ttyACM1"));
    EXPECT_TRUE(std::regex_match(std::string("/dev/ttyACM0"), re));
    EXPECT_TRUE(std::regex_match(std::string("/dev/ttyACM1"), re));
    EXPECT_FALSE(std::regex_match(std::string("/dev/ttyACM2"), re));
}

TEST(test_utils, globToRegex_ignores_empty_list_entries) {
    std::regex re(utils::globToRegex("/dev/ttyACM0,,/dev/ttyACM1,"));
    EXPECT_TRUE(std::regex_match(std::string("/dev/ttyACM0"), re));
    EXPECT_TRUE(std::regex_match(std::string("/dev/ttyACM1"), re));
    EXPECT_FALSE(std::regex_match(std::string(""), re));     // an empty entry must not match everything
}

/** Brackets are documented as NOT translated: matched literally rather than as a character class. */
TEST(test_utils, globToRegex_brackets_are_literal_not_a_character_class) {
    std::regex re(utils::globToRegex("port[ab]"));
    EXPECT_TRUE(std::regex_match(std::string("port[ab]"), re));
    EXPECT_FALSE(std::regex_match(std::string("porta"), re));
}

TEST(test_utils, globToRegex_escapes_regex_metacharacters) {
    std::regex re(utils::globToRegex("a+b(c)"));
    EXPECT_TRUE(std::regex_match(std::string("a+b(c)"), re));
    EXPECT_FALSE(std::regex_match(std::string("aab"), re));   // '+' must not act as a quantifier
}

// ---------------------------------------------------------------------------------------------
// compareFirmwareVersions()
// ---------------------------------------------------------------------------------------------

namespace {
/**
 * Builds a dev_info_t holding only a firmware version.
 * @param major firmwareVer[0]
 * @param minor firmwareVer[1]
 * @param patch firmwareVer[2]
 * @param build firmwareVer[3]
 * @return the populated dev_info_t
 */
dev_info_t makeFw(uint8_t major, uint8_t minor, uint8_t patch, uint8_t build = 0) {
    dev_info_t d = {};
    d.firmwareVer[0] = major;
    d.firmwareVer[1] = minor;
    d.firmwareVer[2] = patch;
    d.firmwareVer[3] = build;
    return d;
}
}  // namespace

namespace {
/**
 * Checks that lo orders strictly before hi, whichever field differs: compare(lo, hi) is negative and compare(hi, lo) positive.
 * @param lo the dev_info_t holding the lower version
 * @param hi the dev_info_t holding the higher version
 */
void expectOrdered(const dev_info_t& lo, const dev_info_t& hi) {
    EXPECT_LT(utils::compareFirmwareVersions(lo, hi, utils::DV_BIT_FIRMWARE_VER), 0);
    EXPECT_GT(utils::compareFirmwareVersions(hi, lo, utils::DV_BIT_FIRMWARE_VER), 0);
    EXPECT_LT(utils::compareFirmwareVersions(lo, hi), 0);
    EXPECT_GT(utils::compareFirmwareVersions(hi, lo), 0);
}
}  // namespace

TEST(test_utils, compareFirmwareVersions_equal_is_zero) {
    dev_info_t a = makeFw(3, 2, 1, 7);
    EXPECT_EQ(utils::compareFirmwareVersions(a, a, utils::DV_BIT_FIRMWARE_VER), 0);
    EXPECT_EQ(utils::compareFirmwareVersions(a, makeFw(3, 2, 1, 7), utils::DV_BIT_FIRMWARE_VER), 0);
}

TEST(test_utils, compareFirmwareVersions_major_minor_patch_build_ordering) {
    expectOrdered(makeFw(2, 9, 0), makeFw(3, 0, 0));        // major
    expectOrdered(makeFw(3, 1, 0), makeFw(3, 2, 0));        // minor
    expectOrdered(makeFw(3, 2, 0), makeFw(3, 2, 1));        // patch
    expectOrdered(makeFw(3, 2, 1, 5), makeFw(3, 2, 1, 6));  // build number (firmwareVer[3])
}

TEST(test_utils, compareFirmwareVersions_higher_field_wins_over_lower_fields) {
    // A lower minor/patch is older even when a lower-order field is higher.
    expectOrdered(makeFw(3, 1, 0, 146), makeFw(3, 2, 0, 100));
    expectOrdered(makeFw(3, 2, 0, 200), makeFw(3, 2, 1, 0));
    expectOrdered(makeFw(2, 255, 255, 255), makeFw(3, 0, 0, 0));
    expectOrdered(makeFw(3, 1, 255, 255), makeFw(3, 2, 0, 0));
}

TEST(test_utils, compareFirmwareVersions_swapping_arguments_flips_sign) {
    for (uint8_t i = 0; i < 4; i++) {
        dev_info_t a = makeFw(3, 2, 1, 7);
        dev_info_t b = a;
        b.firmwareVer[i] = (uint8_t)(b.firmwareVer[i] + 1);
        int64_t ab = utils::compareFirmwareVersions(a, b);
        int64_t ba = utils::compareFirmwareVersions(b, a);
        EXPECT_LT(ab, 0) << "field " << (int)i;
        EXPECT_GT(ba, 0) << "field " << (int)i;
    }
}

TEST(test_utils, compareFirmwareVersions_buildKey_and_datetime) {
    dev_info_t a = makeFw(3, 2, 0), b = makeFw(3, 2, 0);
    a.buildNumber = 100;
    b.buildNumber = 101;
    EXPECT_LT(utils::compareFirmwareVersions(a, b), 0);
    EXPECT_GT(utils::compareFirmwareVersions(b, a), 0);
    // buildNumber is ignored if the caller did not select it
    EXPECT_EQ(utils::compareFirmwareVersions(a, b, utils::DV_BIT_FIRMWARE_VER), 0);
    // a difference larger than 8 bits must not be truncated away
    a.buildNumber = 0;
    b.buildNumber = 256;
    EXPECT_LT(utils::compareFirmwareVersions(a, b, utils::DV_BIT_BUILD_KEY), 0);

    dev_info_t c = makeFw(3, 2, 0), d = makeFw(3, 2, 0);
    c.buildYear = 25;
    c.buildMonth = 12;
    c.buildDay = 1;
    d = c;
    d.buildYear = 26;
    EXPECT_LT(utils::compareFirmwareVersions(c, d, utils::DV_BIT_BUILD_DATE | utils::DV_BIT_BUILD_TIME), 0);
    EXPECT_GT(utils::compareFirmwareVersions(d, c, utils::DV_BIT_BUILD_DATE | utils::DV_BIT_BUILD_TIME), 0);
}

/** Versions parsed from strings, as ISFirmwareUpdater does for the image and the device. */
TEST(test_utils, compareFirmwareVersions_parsed_versions_if_newer) {
    auto cmp = [](const char* image, const char* device) {
        dev_info_t img = {}, dev = {};
        uint16_t parsed = utils::devInfoFromString(image, img);
        utils::devInfoFromString(device, dev);
        return utils::compareFirmwareVersions(img, dev, parsed);
    };
    EXPECT_GT(cmp("v3.3.0", "v3.2.0"), 0);  // newer: install
    EXPECT_EQ(cmp("v3.2.0", "v3.2.0"), 0);  // equal: skip
    EXPECT_LE(cmp("v3.1.0", "v3.2.0"), 0);  // older minor: skip
    EXPECT_LE(cmp("v3.2.0", "v3.2.1"), 0);  // older patch: skip
    EXPECT_LE(cmp("v2.9.0", "v3.0.0"), 0);  // older major: skip
    EXPECT_LT(cmp("v3.1.0", "v3.2.0"), 0);
    EXPECT_GT(cmp("v3.2.0", "v3.1.0"), 0);
}

namespace {
/**
 * Checks that lo orders strictly before hi when only the fields in the given mask are compared.
 * @param lo the dev_info_t holding the lower value
 * @param hi the dev_info_t holding the higher value
 * @param fields the DV_BIT_* mask of fields to compare
 */
void expectOrderedBy(const dev_info_t& lo, const dev_info_t& hi, uint16_t fields) {
    EXPECT_LT(utils::compareFirmwareVersions(lo, hi, fields), 0);
    EXPECT_GT(utils::compareFirmwareVersions(hi, lo, fields), 0);
    EXPECT_EQ(utils::compareFirmwareVersions(lo, lo, fields), 0);
    EXPECT_EQ(utils::compareFirmwareVersions(hi, hi, fields), 0);
}
}  // namespace

/** Each version field alone orders correctly at its lowest, highest and 8-bit boundary values. */
TEST(test_utils, compareFirmwareVersions_each_field_at_boundaries) {
    for (int field = 0; field < 4; field++) {
        const uint8_t pairs[][2] = {{0, 1}, {1, 2}, {254, 255}, {0, 255}};
        for (const auto& p : pairs) {
            dev_info_t lo = makeFw(3, 2, 1, 7), hi = lo;
            lo.firmwareVer[field] = p[0];
            hi.firmwareVer[field] = p[1];
            SCOPED_TRACE("field " + std::to_string(field) + ": " + std::to_string(p[0]) + " vs " + std::to_string(p[1]));
            expectOrderedBy(lo, hi, utils::DV_BIT_FIRMWARE_VER);
        }
    }
}

/** The extreme versions order correctly and a higher field outranks every lower field at its maximum. */
TEST(test_utils, compareFirmwareVersions_extremes_and_dominance) {
    expectOrderedBy(makeFw(0, 0, 0, 0), makeFw(255, 255, 255, 255), utils::DV_BIT_FIRMWARE_VER);
    expectOrderedBy(makeFw(3, 255, 255, 255), makeFw(4, 0, 0, 0), utils::DV_BIT_FIRMWARE_VER);
    expectOrderedBy(makeFw(3, 2, 255, 255), makeFw(3, 3, 0, 0), utils::DV_BIT_FIRMWARE_VER);
    expectOrderedBy(makeFw(3, 2, 1, 255), makeFw(3, 2, 2, 0), utils::DV_BIT_FIRMWARE_VER);
    // A lower higher field also loses when every lower field is maximal in the other version.
    expectOrderedBy(makeFw(3, 1, 0, 0), makeFw(3, 2, 0, 0), utils::DV_BIT_FIRMWARE_VER);
}

/** Fields that are not selected are ignored and selected fields past the 8-bit range are not truncated. */
TEST(test_utils, compareFirmwareVersions_field_selection_and_wide_values) {
    dev_info_t a = makeFw(3, 2, 1, 7), b = makeFw(4, 0, 0, 0);
    EXPECT_EQ(utils::compareFirmwareVersions(a, b, 0), 0);
    EXPECT_EQ(utils::compareFirmwareVersions(a, b, utils::DV_BIT_BUILD_KEY), 0);

    a.buildNumber = 0x00FFFFFF;
    b.buildNumber = 0x01000000;
    expectOrderedBy(a, b, utils::DV_BIT_BUILD_KEY);
    a.buildNumber = 0xFFFFFFFE;
    b.buildNumber = 0xFFFFFFFF;
    expectOrderedBy(a, b, utils::DV_BIT_BUILD_KEY);
}

/** Build date and build time order independently, including a time difference that crosses a date boundary. */
TEST(test_utils, compareFirmwareVersions_date_and_time_fields) {
    dev_info_t a = makeFw(3, 2, 1), b = makeFw(3, 2, 1);
    a.buildYear = 26;
    a.buildMonth = 11;
    a.buildDay = 15;
    a.buildHour = 5;
    a.buildMinute = 10;
    a.buildSecond = 30;
    b = a;
    const uint16_t dt = utils::DV_BIT_BUILD_DATE | utils::DV_BIT_BUILD_TIME;

    b.buildSecond = 31;
    expectOrderedBy(a, b, dt);
    b = a;
    b.buildMinute = 11;
    expectOrderedBy(a, b, dt);
    b = a;
    b.buildHour = 6;
    expectOrderedBy(a, b, dt);
    b = a;
    b.buildDay = 16;
    expectOrderedBy(a, b, dt);
    b = a;
    b.buildMonth = 12;
    expectOrderedBy(a, b, dt);
    b = a;
    b.buildYear = 27;
    expectOrderedBy(a, b, dt);
    // A later date outranks an earlier time of day.
    b = a;
    b.buildDay = 16;
    b.buildHour = 0;
    b.buildMinute = 0;
    b.buildSecond = 0;
    expectOrderedBy(a, b, dt);
}

/** The build type breaks ties only when every other field is equal and both versions carry a type. */
TEST(test_utils, compareFirmwareVersions_build_type_only_breaks_ties) {
    dev_info_t snap = makeFw(3, 2, 1, 95), rc = snap;
    snap.buildType = 's';
    rc.buildType = 'c';
    const uint16_t fw = utils::DV_BIT_FIRMWARE_VER;

    // Equal numbers: the type decides.
    EXPECT_NE(utils::compareFirmwareVersions(snap, rc, fw), 0);
    EXPECT_EQ(utils::compareFirmwareVersions(snap, rc, fw), -utils::compareFirmwareVersions(rc, snap, fw));

    // Any numeric difference overrides the type, in either direction.
    rc.firmwareVer[3] = 96;
    expectOrderedBy(snap, rc, fw);
    rc.firmwareVer[3] = 94;
    expectOrderedBy(rc, snap, fw);

    // A type of 0 (production) on either side is ignored.
    dev_info_t prod = makeFw(3, 2, 1, 95);
    EXPECT_EQ(utils::compareFirmwareVersions(snap, prod, fw), 0);
    EXPECT_EQ(utils::compareFirmwareVersions(prod, snap, fw), 0);

    // The dirty marker is a type like any other and never overrides a numeric difference.
    dev_info_t dirty = makeFw(3, 2, 1, 95);
    dirty.buildType = '^';
    EXPECT_NE(utils::compareFirmwareVersions(snap, dirty, fw), 0);
    dirty.firmwareVer[3] = 96;
    expectOrderedBy(snap, dirty, fw);
}

/** The ticket's scenarios, from version strings as the updater parses them: an older line with larger low fields is never newer. */
TEST(test_utils, compareFirmwareVersions_parsed_ticket_scenarios) {
    auto cmp = [](const char* image, const char* device) {
        dev_info_t img = {}, dev = {};
        uint16_t parsed = utils::devInfoFromString(image, img);
        utils::devInfoFromString(device, dev);
        return utils::compareFirmwareVersions(img, dev, parsed);
    };
    EXPECT_LT(cmp("v3.1.9-snap.200", "v3.2.0-snap.1"), 0);      // older minor, large snap number
    EXPECT_LT(cmp("v2.9.9-snap.255", "v3.0.0-snap.0"), 0);      // older major, everything else larger
    EXPECT_GT(cmp("v4.0.0-snap.1", "v3.255.255-snap.255"), 0);  // higher major wins
    EXPECT_GT(cmp("v3.2.1-snap.96", "v3.2.1-snap.95"), 0);      // newer snapshot
    EXPECT_EQ(cmp("v3.2.1-snap.95", "v3.2.1-snap.95"), 0);      // same snapshot
    EXPECT_LT(cmp("v3.2.1-snap.94", "v3.2.1-snap.95"), 0);      // older snapshot
    EXPECT_LT(cmp("v3.2.0-snap.88", "v3.2.1-snap.95"), 0);      // the hardware case: older patch
    EXPECT_GT(cmp("v3.2.1-snap.255", "v3.2.1-snap.254"), 0);    // top of the 8-bit range
    EXPECT_GT(cmp("v3.2.1-snap.1", "v3.2.1-snap.0"), 0);
}
