/**
 * @file test_GnssStatus.cpp
 * @brief Tests for the per-receiver GNSS status message, gnss_status_t (DID_GNSS1_STATUS, DID_GNSS2_STATUS).
 *
 * The layout tests pin the wire format of the structure: its size, the offset of each field, and that the
 * optional band table is a tail after a 4-byte aligned fixed part. The enum tests check that the status
 * bit fields do not overlap and that each enumeration fits the bits it is carried in. The mapping tests
 * check that both DIDs are registered with the field names, offsets and sizes the structure has, that every
 * cell of the band table is a named field, and that a message sent without the band table reads its band
 * fields as absent.
 *
 * @author Hephaestus on 2026-12-02
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <string>
#include <vector>

#include "ISDataMappings.h"
#include "ISDisplay.h"
#include "ISStatusDecode.h"
#include "data_sets.h"

namespace {

/** Bit flags in gnss_status_t.status that are single bits, in the order of eGnssRcvrStatus. */
const uint32_t SINGLE_BIT_FLAGS[] = {
    GNSS_RCVR_STATUS_CONFIG_DEGRADED, GNSS_RCVR_STATUS_CORRECTIONS_ACCEPTED, GNSS_RCVR_STATUS_DATA_STALE,      GNSS_RCVR_STATUS_RX_OVERRUN,
    GNSS_RCVR_STATUS_TX_LIMITED,      GNSS_RCVR_STATUS_TIME_FAULT,           GNSS_RCVR_STATUS_PPS_FAULT,       GNSS_RCVR_STATUS_CRITICAL_FAULT,
    GNSS_RCVR_STATUS_GENERAL_FAULT,   GNSS_RCVR_STATUS_FW_UPDATE_REQUIRED,   GNSS_RCVR_STATUS_ANTENNA_POWERED,
};

}  // namespace

TEST(GnssStatusLayout, SizeAndOffsetsAreStable) {
    EXPECT_EQ(sizeof(gnss_status_t), 104u);
    EXPECT_EQ(offsetof(gnss_status_t, timeOfWeekMs), 0u);
    EXPECT_EQ(offsetof(gnss_status_t, status), 4u);
    EXPECT_EQ(offsetof(gnss_status_t, initStep), 8u);
    EXPECT_EQ(offsetof(gnss_status_t, faultReason), 9u);
    EXPECT_EQ(offsetof(gnss_status_t, initCount), 10u);
    EXPECT_EQ(offsetof(gnss_status_t, rxErrorCount), 11u);
    EXPECT_EQ(offsetof(gnss_status_t, satsTracked), 13u);
    EXPECT_EQ(offsetof(gnss_status_t, satsUsed), 14u);
    EXPECT_EQ(offsetof(gnss_status_t, cnoUsed), 15u);
    EXPECT_EQ(offsetof(gnss_status_t, rcvrInfo), 16u);
    EXPECT_EQ(offsetof(gnss_status_t, band), 48u);
}

TEST(GnssStatusLayout, BandTableIsAnOptionalTailAfterAnAlignedFixedPart) {
    const size_t fixedPart = offsetof(gnss_status_t, band);
    EXPECT_EQ(fixedPart % 4, 0u) << "the fixed part must stay 4-byte aligned so the band table can be left off";
    EXPECT_EQ(sizeof(gnss_status_t) - fixedPart, sizeof(gnss_status_band_t) * GNSS_STATUS_NUM_CONST * GNSS_BAND_COUNT);
    EXPECT_EQ(sizeof(gnss_status_band_t), 2u);
}

TEST(GnssStatusLayout, ConstellationCountMatchesTheSatelliteIdEnum) { EXPECT_EQ(GNSS_STATUS_NUM_CONST, SAT_SV_GNSS_ID_IRN - SAT_SV_GNSS_ID_GPS + 1); }

TEST(GnssStatusLayout, DidsAreAdjacentInTheImxBlockAndDidCountIsUnchanged) {
    EXPECT_LT((int)DID_GNSS1_STATUS, (int)DID_COUNT);
    EXPECT_LT((int)DID_GNSS2_STATUS, (int)DID_COUNT);
    EXPECT_EQ((int)DID_GNSS1_STATUS, 117);
    EXPECT_EQ((int)DID_GNSS2_STATUS, 118);
    EXPECT_EQ((int)DID_COUNT, 132);
    EXPECT_EQ((int)DID_GNSS2_STATUS, (int)DID_GNSS1_STATUS + 1) << "the two DIDs sit side by side";
    EXPECT_LT((int)DID_GNSS2_STATUS, (int)DID_GPX_FIRST) << "in the IMX block, not the GPX one";
}

TEST(GnssStatusLayout, StepIdsFitTheOneByteInitStepAndNoneIsZero) {
    EXPECT_EQ(sizeof(gnss::GnssStep), sizeof(uint8_t)) << "initStep carries a GnssStep in one byte";
    EXPECT_EQ((int)gnss::GnssStep::None, 0) << "a zeroed initStep must read as no step";
    EXPECT_NE(gnss::GnssStep::SetNavRate, gnss::GnssStep::None);
    EXPECT_LT((int)gnss::GnssStep::StartBuiltInTest, 256);
}

TEST(GnssStatusBits, SingleBitFlagsAreOneBitAndDoNotOverlapAnyField) {
    uint32_t used = GNSS_RCVR_STATUS_PHASE_MASK | GNSS_RCVR_STATUS_ANTENNA_MASK;
    for (uint32_t flag : SINGLE_BIT_FLAGS) {
        EXPECT_EQ(flag & (flag - 1), 0u) << "flag 0x" << std::hex << flag << " is not a single bit";
        EXPECT_EQ(used & flag, 0u) << "flag 0x" << std::hex << flag << " overlaps another field";
        used |= flag;
    }
    EXPECT_EQ(used & 0xFFFF0000u, 0u) << "bits 16..31 are reserved and must stay unused";
}

TEST(GnssStatusBits, EnumerationsFitTheirFields) {
    EXPECT_LE((uint32_t)GNSS_RCVR_PHASE_FAULT, GNSS_RCVR_STATUS_PHASE_MASK >> GNSS_RCVR_STATUS_PHASE_OFFSET);
    EXPECT_LE((uint32_t)GNSS_RCVR_ANTENNA_SHORT, GNSS_RCVR_STATUS_ANTENNA_MASK >> GNSS_RCVR_STATUS_ANTENNA_OFFSET);
    EXPECT_EQ((uint32_t)GNSS_RCVR_ANTENNA_UNKNOWN, 0u) << "an unreported antenna must read as UNKNOWN";
    EXPECT_EQ((uint32_t)GNSS_RCVR_PHASE_OFF, 0u) << "a zeroed message must read as phase OFF";
}

TEST(GnssStatusBits, FaultMaskCoversExactlyTheReceiverReportedFaults) {
    const uint32_t expected =
        GNSS_RCVR_STATUS_RX_OVERRUN | GNSS_RCVR_STATUS_TX_LIMITED | GNSS_RCVR_STATUS_TIME_FAULT | GNSS_RCVR_STATUS_PPS_FAULT | GNSS_RCVR_STATUS_CRITICAL_FAULT | GNSS_RCVR_STATUS_GENERAL_FAULT;
    EXPECT_EQ((uint32_t)GNSS_RCVR_STATUS_FAULT_MASK, expected);
}

TEST(GnssStatusBits, BandEnumCountsTheBandsTheTableIsSizedFor) {
    EXPECT_EQ((int)GNSS_BAND_COUNT, 4);
    EXPECT_EQ((int)GNSS_BAND_E5B, (int)GNSS_BAND_COUNT - 1);
}

TEST(GnssStatusMapping, BothDidsAreRegisteredWithTheirNameAndSize) {
    EXPECT_STREQ(cISDataMappings::DataName(DID_GNSS1_STATUS), "DID_GNSS1_STATUS");
    EXPECT_STREQ(cISDataMappings::DataName(DID_GNSS2_STATUS), "DID_GNSS2_STATUS");
    EXPECT_EQ(cISDataMappings::DataSize(DID_GNSS1_STATUS), sizeof(gnss_status_t));
    EXPECT_EQ(cISDataMappings::DataSize(DID_GNSS2_STATUS), sizeof(gnss_status_t));
    EXPECT_EQ(cISDataMappings::NameToDid("DID_GNSS1_STATUS"), (uint32_t)DID_GNSS1_STATUS);
}

TEST(GnssStatusMapping, EveryFieldIsMappedAtItsStructOffset) {
    struct Expected {
        const char* name;
        size_t offset;
    };
    const Expected fields[] = {
        {"timeOfWeekMs", offsetof(gnss_status_t, timeOfWeekMs)}, {"status", offsetof(gnss_status_t, status)},       {"initStep", offsetof(gnss_status_t, initStep)},
        {"faultReason", offsetof(gnss_status_t, faultReason)},   {"initCount", offsetof(gnss_status_t, initCount)}, {"rxErrorCount", offsetof(gnss_status_t, rxErrorCount)},
        {"satsTracked", offsetof(gnss_status_t, satsTracked)},   {"satsUsed", offsetof(gnss_status_t, satsUsed)},   {"cnoUsed", offsetof(gnss_status_t, cnoUsed)},
        {"rcvrInfo", offsetof(gnss_status_t, rcvrInfo)},
    };
    for (uint32_t did : {(uint32_t)DID_GNSS1_STATUS, (uint32_t)DID_GNSS2_STATUS}) {
        const map_name_to_info_t* map = cISDataMappings::NameToInfoMap(did);
        ASSERT_NE(map, nullptr);
        for (const Expected& f : fields) {
            auto it = map->find(f.name);
            ASSERT_NE(it, map->end()) << "DID " << did << " is missing field " << f.name;
            EXPECT_EQ(it->second.offset, f.offset) << "DID " << did << " field " << f.name;
        }
    }
}

TEST(GnssStatusMapping, ReceiverInfoStringAndStatusRoundTripThroughTheMapping) {
    gnss_status_t msg = {};
    msg.status = GNSS_RCVR_PHASE_RUNNING | GNSS_RCVR_STATUS_CORRECTIONS_ACCEPTED;
    snprintf(msg.rcvrInfo, sizeof(msg.rcvrInfo), "%s", "mosaic-G5 4.14.10");

    const map_name_to_info_t* map = cISDataMappings::NameToInfoMap(DID_GNSS1_STATUS);
    ASSERT_NE(map, nullptr);

    data_mapping_string_t text;
    ASSERT_TRUE(cISDataMappings::DataToString(map->at("rcvrInfo"), nullptr, (const uint8_t*)&msg, text));
    EXPECT_NE(std::string(text).find("mosaic-G5 4.14.10"), std::string::npos);

    gnss_status_t parsed = {};
    ASSERT_TRUE(cISDataMappings::StringToData("0x12", 4, nullptr, (uint8_t*)&parsed, map->at("status"), 0));
    EXPECT_EQ(parsed.status, 18u);
}

TEST(GnssStatusDecode, EveryStepIdIsNamedAfterItsEnumerator) {
    const status_field_decode_t* dec = GetStatusDecodeByField("gnssInitStep");
    ASSERT_NE(dec, nullptr);
    EXPECT_NE(RenderStatusFromDecode(*dec, (uint32_t)gnss::GnssStep::SetNavRate).find("SetNavRate"), std::string::npos);
    EXPECT_NE(RenderStatusFromDecode(*dec, (uint32_t)gnss::GnssStep::VerifyConfig).find("VerifyConfig"), std::string::npos);
    EXPECT_NE(RenderStatusFromDecode(*dec, (uint32_t)gnss::GnssStep::StartBuiltInTest).find("StartBuiltInTest"), std::string::npos);
    for (uint32_t id = 1; id <= (uint32_t)gnss::GnssStep::StartBuiltInTest; id++) EXPECT_FALSE(RenderStatusFromDecode(*dec, id).empty()) << "step id " << id << " has no name";
}

TEST(GnssStatusDecode, StatusRendersThePhaseTheAntennaAndTheFlagsThatAreSet) {
    const status_field_decode_t* dec = GetStatusDecodeByField("gnssRcvrStatus");
    ASSERT_NE(dec, nullptr);
    const uint32_t status = GNSS_RCVR_PHASE_RUNNING | GNSS_RCVR_STATUS_CORRECTIONS_ACCEPTED | GNSS_RCVR_STATUS_RX_OVERRUN | ((uint32_t)GNSS_RCVR_ANTENNA_OPEN << GNSS_RCVR_STATUS_ANTENNA_OFFSET) |
                            GNSS_RCVR_STATUS_ANTENNA_POWERED;
    const std::string text = RenderStatusFromDecode(*dec, status);
    EXPECT_NE(text.find("Phase: running"), std::string::npos) << text;
    EXPECT_NE(text.find("Correction data is being forwarded"), std::string::npos) << text;
    EXPECT_NE(text.find("receive path overran"), std::string::npos) << text;
    EXPECT_NE(text.find("Antenna: open circuit"), std::string::npos) << text;
    EXPECT_NE(text.find("supplies power to the antenna"), std::string::npos) << text;
    EXPECT_EQ(text.find("PPS"), std::string::npos) << "a flag that is not set is not listed";
    EXPECT_NE((uint32_t)(dec->errorMask & GNSS_RCVR_STATUS_RX_OVERRUN), 0u) << "the receiver-reported faults are errors";
}

TEST(GnssStatusDecode, BothDidsRouteToTheTablesAndTheMappedFieldsRenderThem) {
    for (uint32_t did : {(uint32_t)DID_GNSS1_STATUS, (uint32_t)DID_GNSS2_STATUS}) {
        EXPECT_EQ(GetStatusDecode(did, "status"), GetStatusDecodeByField("gnssRcvrStatus"));
        EXPECT_EQ(GetStatusDecode(did, "initStep"), GetStatusDecodeByField("gnssInitStep"));

        const map_name_to_info_t* map = cISDataMappings::NameToInfoMap(did);
        ASSERT_NE(map, nullptr);
        const data_info_t& step = map->at("initStep");
        const std::string name = step.renderExtended(step, std::any((uint8_t)gnss::GnssStep::Identify), 0, 0);
        EXPECT_NE(name.find("Identify"), std::string::npos) << name;
        const data_info_t& status = map->at("status");
        EXPECT_NE(status.renderExtended(status, std::any((uint32_t)GNSS_RCVR_PHASE_FAULT), 0, 0).find("Phase: fault"), std::string::npos);
    }
}

TEST(GnssStatusDisplay, TheConsoleFormatNamesThePhaseTheStepTheFlagsAndTheBands) {
    gnss_status_t st = {};
    st.timeOfWeekMs = 345598000;
    st.status = GNSS_RCVR_PHASE_RUNNING | GNSS_RCVR_STATUS_CORRECTIONS_ACCEPTED | GNSS_RCVR_STATUS_RX_OVERRUN;
    st.initStep = (uint8_t)gnss::GnssStep::SetPortProtocols;
    st.initCount = 3;
    st.rxErrorCount = 7;
    st.satsTracked = 37;
    st.satsUsed = 29;
    st.cnoUsed = 40;
    snprintf(st.rcvrInfo, sizeof(st.rcvrInfo), "%s", "CORE 2.31 (abc)");
    st.band[0][GNSS_BAND_L1] = {12, 42};
    st.band[0][GNSS_BAND_L5] = {8, 39};
    st.band[2][GNSS_BAND_E5B] = {5, 37};
    p_data_hdr_t hdr = {};
    hdr.id = DID_GNSS1_STATUS;

    cInertialSenseDisplay display;
    display.SetDisplayMode(cInertialSenseDisplay::DMODE_PRETTY);
    const std::string pretty = display.DataToStringGnssStatus(st, hdr);
    for (const char* expected : {"DID_GNSS1_STATUS", "Running", "SetPortProtocols", "Restarts: 3", "Corrections accepted", "Rx overrun", "CORE 2.31 (abc)", "37 tracked, 29 used", "GPS",
                                 "L1  12 @ 42 dBHz", "L5   8 @ 39 dBHz", "Galileo", "E5B  5 @ 37 dBHz"})
        EXPECT_NE(pretty.find(expected), std::string::npos) << expected << " is missing from:\n" << pretty;
    EXPECT_EQ(pretty.find("BeiDou"), std::string::npos) << "a constellation with no tracked satellites is not listed";

    EXPECT_NE(pretty.find("Init step: SetPortProtocols"), std::string::npos) << "a receiver that is configuring labels the step as the step being run:\n" << pretty;

    // Running with a warning: the step is the one that failed, and says why.
    st.status |= GNSS_RCVR_STATUS_CONFIG_DEGRADED;
    st.faultReason = 2;
    const std::string degraded = display.DataToStringGnssStatus(st, hdr);
    EXPECT_NE(degraded.find("Running (with warnings)"), std::string::npos) << degraded;
    EXPECT_NE(degraded.find("Fault step: SetPortProtocols (code 2)"), std::string::npos) << degraded;
    EXPECT_EQ(degraded.find("Init step"), std::string::npos) << degraded;
    st.status &= ~(uint32_t)GNSS_RCVR_STATUS_CONFIG_DEGRADED;
    st.faultReason = 0;

    display.SetDisplayMode(cInertialSenseDisplay::DMODE_SCROLL);
    const std::string line = display.DataToStringGnssStatus(st, hdr);
    EXPECT_EQ(line.find('\n'), std::string::npos) << "scrolling mode is one line";
    EXPECT_NE(line.find("Running"), std::string::npos);
    EXPECT_NE(line.find("37 tracked"), std::string::npos);
}

TEST(GnssStatusMapping, EveryBandCellIsANamedFieldAtItsOffset) {
    const char* const CONST_NAME[GNSS_STATUS_NUM_CONST] = {"gps", "sbas", "galileo", "beidou", "qzss", "glonass", "navic"};
    const char* const BAND_NAME[GNSS_BAND_COUNT] = {"L1", "L2", "L5", "E5B"};
    for (uint32_t did : {(uint32_t)DID_GNSS1_STATUS, (uint32_t)DID_GNSS2_STATUS}) {
        const map_name_to_info_t* map = cISDataMappings::NameToInfoMap(did);
        ASSERT_NE(map, nullptr);
        for (int c = 0; c < GNSS_STATUS_NUM_CONST; c++) {
            for (int b = 0; b < GNSS_BAND_COUNT; b++) {
                const std::string field = std::string(CONST_NAME[c]) + BAND_NAME[b];
                const auto count = map->find(field + "Count");
                const auto cno = map->find(field + "Cno");
                ASSERT_NE(count, map->end()) << field << "Count";
                ASSERT_NE(cno, map->end()) << field << "Cno";
                EXPECT_EQ(count->second.offset, offsetof(gnss_status_t, band) + (c * GNSS_BAND_COUNT + b) * sizeof(gnss_status_band_t) + offsetof(gnss_status_band_t, count));
                EXPECT_EQ(cno->second.offset, offsetof(gnss_status_t, band) + (c * GNSS_BAND_COUNT + b) * sizeof(gnss_status_band_t) + offsetof(gnss_status_band_t, cno));
                EXPECT_EQ(count->second.type, DATA_TYPE_UINT8);
                EXPECT_EQ(cno->second.type, DATA_TYPE_UINT8);
                EXPECT_EQ(count->second.size, 1u);
                EXPECT_EQ(cno->second.size, 1u);
            }
        }
        for (const auto& kv : *map) {
            EXPECT_NE(kv.second.type, DATA_TYPE_BINARY) << kv.first << " is an opaque binary field";
        }
    }
}

TEST(GnssStatusMapping, TheMappingCoversEveryByteOfTheStructExactlyOnce) {
    // DataMapper only prints a warning when sizes disagree; this makes it a failure. Every byte on the wire belongs to one named field.
    const map_name_to_info_t* map = cISDataMappings::NameToInfoMap(DID_GNSS1_STATUS);
    ASSERT_NE(map, nullptr);
    std::vector<int> owner(sizeof(gnss_status_t), 0);
    for (const auto& kv : *map) {
        for (uint32_t i = kv.second.offset; i < kv.second.offset + kv.second.size; i++) {
            ASSERT_LT(i, owner.size()) << kv.first << " extends past the struct";
            owner[i]++;
        }
    }
    for (size_t i = 0; i < owner.size(); i++) {
        EXPECT_EQ(owner[i], 1) << "byte " << i << " is mapped " << owner[i] << " times";
    }
}

TEST(GnssStatusMapping, BandValuesReadThroughTheMapping) {
    gnss_status_t msg = {};
    msg.band[0][GNSS_BAND_L5].count = 5;
    msg.band[0][GNSS_BAND_L5].cno = 45;
    msg.band[5][GNSS_BAND_L2].count = 8;
    msg.band[5][GNSS_BAND_L2].cno = 39;
    const map_name_to_info_t* map = cISDataMappings::NameToInfoMap(DID_GNSS1_STATUS);
    ASSERT_NE(map, nullptr);
    data_mapping_string_t text;
    ASSERT_TRUE(cISDataMappings::DataToString(map->at("gpsL5Count"), nullptr, (const uint8_t*)&msg, text));
    EXPECT_STREQ(text, "5");
    ASSERT_TRUE(cISDataMappings::DataToString(map->at("gpsL5Cno"), nullptr, (const uint8_t*)&msg, text));
    EXPECT_STREQ(text, "45");
    ASSERT_TRUE(cISDataMappings::DataToString(map->at("glonassL2Count"), nullptr, (const uint8_t*)&msg, text));
    EXPECT_STREQ(text, "8");
    ASSERT_FALSE(map->at("glonassL2Cno").units.empty());
    EXPECT_EQ(map->at("glonassL2Cno").units[0], std::string("dBHz"));
}

TEST(GnssStatusMapping, AMessageWithoutTheBandTableReadsItsFixedFieldsAndNoBandFields) {
    // The band table is an optional tail: a 48-byte message carries only the fixed part.
    gnss_status_t msg = {};
    msg.satsTracked = 36;
    msg.band[0][GNSS_BAND_L1].count = 9;  // beyond the received size: must not be read
    p_data_hdr_t hdr = {};
    hdr.id = DID_GNSS1_STATUS;
    hdr.size = (uint32_t)offsetof(gnss_status_t, band);
    hdr.offset = 0;
    const map_name_to_info_t* map = cISDataMappings::NameToInfoMap(DID_GNSS1_STATUS);
    ASSERT_NE(map, nullptr);
    data_mapping_string_t text;
    ASSERT_TRUE(cISDataMappings::DataToString(map->at("satsTracked"), &hdr, (const uint8_t*)&msg, text));
    EXPECT_STREQ(text, "36");
    EXPECT_FALSE(cISDataMappings::DataToString(map->at("gpsL1Count"), &hdr, (const uint8_t*)&msg, text)) << "a band field past the received size is absent";
}
