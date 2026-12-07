/**
 * @file test_ISDeviceCal.cpp
 * @brief Unit tests for ISDeviceCal calibration load/save refactoring
 *
 * Tests the three loading methods:
 *   - loadCalibrationFromJsonFile() (file path)
 *   - loadCalibrationFromJsonObj() (pre-parsed json object)
 *   - loadCalibrationFromJsonString() (JSON string)
 *
 * Also verifies round-trip: save → load → compare, the identity keys of the calibration DB record, and loading a
 * calibration from the calibration DB (loadFromURL(), loadFromURLByUuid()) against a loopback HTTP server.
 *
 * @author Kyle Mallory on 2026-03-14
 * @copyright Copyright (c) 2025-2026 Inertial Sense, Inc. All rights reserved.
 */

#include <fstream>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <ctime>
#include <map>
#include <mutex>
#include <string>
#include <chrono>
#include <thread>
#include <vector>
#include <memory>


#include <gtest/gtest.h>
#include "gtest_helpers.h"

#include "ISDeviceCal.h"
#include "ISDevice.h"
#include "ISLogFile.h"
#include "IS_calibration_convert.h"
#include "data_sets.h"
#include "json.hpp"
#include "httplib.h"
#include "util/util.h"

using json = nlohmann::json;

// Helper: build a minimal but valid calibration JSON object
static json makeTestCalJson(uint32_t serialNum = 12345)
{
    json jObj;

    // Info section
    json jInfo;
    jInfo["version"] = "1.2.3 0";
    jInfo["calDate"] = "2025-06-15 0";
    jInfo["calTime"] = "14:30:00 0";
    jInfo["devSerialNum"] = (int)serialNum;
    jObj["info"] = jInfo;

    // Minimal tempComp section with 2 points for gyr1
    json jTC;
    json jGyr1 = json::array();
    for (int i = 0; i < 2; i++)
    {
        json pt;
        pt["index"] = i;
        pt["tmp"] = 25.0f + i * 10.0f;
        pt["SS"] = json::array({0.1f * (i + 1), 0.2f * (i + 1), 0.3f * (i + 1)});
        jGyr1.push_back(pt);
    }
    jTC["gyr1"] = jGyr1;
    jObj["tempComp"] = jTC;

    return jObj;
}

// Helper: write JSON to a temp file, return path
static std::string writeTempCalFile(const json& jObj, const std::string& filename = "test_cal.json")
{
    std::string path = "/tmp/" + filename;
    std::ofstream f(path);
    f << jObj.dump(2);
    f.close();
    return path;
}

class test_ISDeviceCal : public ::testing::Test {
protected:
    void SetUp() override {
        memset(&info, 0, sizeof(info));
        memset(&dinfo, 0, sizeof(dinfo));
        memset(&tcal, 0, sizeof(tcal));
        memset(&mcal, 0, sizeof(mcal));
    }

    sensor_cal_info_t info = {};
    sensor_data_info_t dinfo = {};
    sensor_tcal_group_t tcal = {};
    sensor_mcal_group_t mcal = {};
};

// ---- loadCalibrationFromJsonFile tests ----

TEST_F(test_ISDeviceCal, loadFromFile_validJson)
{
    json jObj = makeTestCalJson(99001);
    std::string path = writeTempCalFile(jObj, "test_cal_file.json");

    bool result = ISDeviceCal::loadCalibrationFromJsonFile(path, NULL, &info, &dinfo, &tcal, &mcal);
    ASSERT_TRUE(result);

    // Verify info was populated
    EXPECT_EQ(info.version[0], 1);
    EXPECT_EQ(info.version[1], 2);
    EXPECT_EQ(info.version[2], 3);
    EXPECT_EQ(info.devSerialNum, 99001u);

    // Verify date
    EXPECT_EQ(info.calDate[0], 25);  // 2025 - 2000
    EXPECT_EQ(info.calDate[1], 6);
    EXPECT_EQ(info.calDate[2], 15);

    // Verify tcal was populated
    EXPECT_EQ(tcal.gyr[0].numPts, 2u);
    EXPECT_NEAR(tcal.gyr[0].pt[0].temp, 25.0f, 0.001f);
    EXPECT_NEAR(tcal.gyr[0].pt[1].temp, 35.0f, 0.001f);

    std::remove(path.c_str());
}

TEST_F(test_ISDeviceCal, loadFromFile_missingFile)
{
    bool result = ISDeviceCal::loadCalibrationFromJsonFile("/tmp/nonexistent_cal_file.json", NULL, &info);
    EXPECT_FALSE(result);
}

TEST_F(test_ISDeviceCal, loadFromFile_invalidJson)
{
    std::string path = "/tmp/test_cal_invalid.json";
    std::ofstream f(path);
    f << "{ this is not valid json }}}";
    f.close();

    bool result = ISDeviceCal::loadCalibrationFromJsonFile(path, NULL, &info);
    EXPECT_FALSE(result);

    std::remove(path.c_str());
}

TEST_F(test_ISDeviceCal, loadFromFile_fallbackFilename)
{
    // JSON without "info" section — should extract serial/date from filename
    json jObj;
    jObj["tempComp"] = json::object();  // minimal non-empty
    std::string path = writeTempCalFile(jObj, "tc_SN12345_20250615_1430.json");

    bool result = ISDeviceCal::loadCalibrationFromJsonFile(path, NULL, &info);
    ASSERT_TRUE(result);

    EXPECT_EQ(info.devSerialNum, 12345u);
    EXPECT_EQ(info.calDate[0], 25);  // 2025 - 2000
    EXPECT_EQ(info.calDate[1], 6);
    EXPECT_EQ(info.calDate[2], 15);
    EXPECT_EQ(info.calTime[0], 14);
    EXPECT_EQ(info.calTime[1], 30);

    std::remove(path.c_str());
}

// ---- loadCalibrationFromJsonObj tests ----

TEST_F(test_ISDeviceCal, loadFromJsonObj_validJson)
{
    json jObj = makeTestCalJson(88001);

    bool result = ISDeviceCal::loadCalibrationFromJsonObj(jObj, NULL, &info, &dinfo, &tcal, &mcal);
    ASSERT_TRUE(result);

    EXPECT_EQ(info.devSerialNum, 88001u);
    EXPECT_EQ(info.version[0], 1);
    EXPECT_EQ(tcal.gyr[0].numPts, 2u);
}

TEST_F(test_ISDeviceCal, loadFromJsonObj_emptyJson)
{
    json jObj = json::object();
    // Empty object with no sections — should return false
    bool result = ISDeviceCal::loadCalibrationFromJsonObj(jObj, NULL, &info);
    EXPECT_FALSE(result);
}

TEST_F(test_ISDeviceCal, loadFromJsonObj_noInfoNoFilePath)
{
    // JSON without "info" section and no filePath — info should remain zeroed (no filename fallback)
    json jObj;
    jObj["tempComp"] = json::object();

    memset(&info, 0xFF, sizeof(info));  // fill with garbage to verify it gets cleared/set
    bool result = ISDeviceCal::loadCalibrationFromJsonObj(jObj, NULL, &info, &dinfo, &tcal, &mcal);
    ASSERT_TRUE(result);

    // Without filePath and no "info" in JSON, info fields should not be populated from filename
    // The info size and checksum should still be computed
    EXPECT_EQ(info.size, sizeof(sensor_cal_info_t));
}

// ---- data checksum (SN-9072) ----
//
// dinfo->checksum covers the whole calibration data payload, which on the device is dinfo, tcal and mcal laid out back to back (sensor_cal_data_t).
// The loaders take the three as independent pointers, so the checksum must be built from the tcal/mcal supplied rather than from whatever memory
// follows dinfo. The fixture above hides this because its dinfo, tcal and mcal members happen to be adjacent.

/** @return the XOR of the little-endian 32-bit words of @p a followed by @p b, computed here rather than by the library under test */
static uint32_t xorWords(const void* a, size_t aLen, const void* b, size_t bLen)
{
    std::vector<uint8_t> bytes(aLen + bLen);
    memcpy(bytes.data(), a, aLen);
    memcpy(bytes.data() + aLen, b, bLen);
    uint32_t sum = 0;
    for (size_t i = 0; i + 4 <= bytes.size(); i += 4)
    {
        uint32_t w;
        memcpy(&w, &bytes[i], 4);
        sum ^= w;
    }
    return sum;
}

TEST_F(test_ISDeviceCal, loadFromJsonObj_dataChecksumCoversSuppliedTcalAndMcalNotAdjacentMemory)
{
    // Separate allocations: nothing about the memory after the 8-byte dinfo is related to tcal and mcal.
    auto dout = std::make_unique<sensor_data_info_t>();
    auto tout = std::make_unique<sensor_tcal_group_t>();
    auto mout = std::make_unique<sensor_mcal_group_t>();
    memset(dout.get(), 0, sizeof(*dout));
    memset(tout.get(), 0, sizeof(*tout));
    memset(mout.get(), 0, sizeof(*mout));

    ASSERT_TRUE(ISDeviceCal::loadCalibrationFromJsonObj(makeTestCalJson(88002), NULL, &info, dout.get(), tout.get(), mout.get()));
    ASSERT_EQ(tout->gyr[0].numPts, 2u) << "the fixture JSON should have populated tcal, otherwise the checksum below proves little";

    EXPECT_EQ(dout->size, sizeof(sensor_cal_data_t));
    EXPECT_EQ(dout->checksum, xorWords(tout.get(), sizeof(*tout), mout.get(), sizeof(*mout)));
    EXPECT_NE(dout->checksum, 0u);
}

TEST_F(test_ISDeviceCal, loadFromJsonObj_dataChecksumMatchesWholeStructWhenEmbedded)
{
    // The layout every in-library caller uses: dinfo, tcal and mcal are the members of one sensor_cal_data_t. The checksum must be exactly what the
    // device computes over the whole struct.
    sensor_cal_data_t data = {};

    ASSERT_TRUE(ISDeviceCal::loadCalibrationFromJsonObj(makeTestCalJson(88003), NULL, &info, &data.dinfo, &data.tcal, &data.mcal));

    EXPECT_EQ(data.dinfo.size, sizeof(sensor_cal_data_t));
    EXPECT_EQ(data.dinfo.checksum, flashChecksum32(&data, sizeof(data)));
    EXPECT_NE(data.dinfo.checksum, 0u);
}

// ---- loadCalibrationFromJsonString tests ----

TEST_F(test_ISDeviceCal, loadFromJsonString_validJson)
{
    json jObj = makeTestCalJson(77001);
    std::string jsonStr = jObj.dump();

    bool result = ISDeviceCal::loadCalibrationFromJsonString(jsonStr, NULL, &info, &dinfo, &tcal, &mcal);
    ASSERT_TRUE(result);

    EXPECT_EQ(info.devSerialNum, 77001u);
    EXPECT_EQ(tcal.gyr[0].numPts, 2u);
}

TEST_F(test_ISDeviceCal, loadFromJsonString_invalidJson)
{
    std::string badJson = "not json at all {{{";
    bool result = ISDeviceCal::loadCalibrationFromJsonString(badJson, NULL, &info);
    EXPECT_FALSE(result);
}

TEST_F(test_ISDeviceCal, loadFromJsonString_emptyString)
{
    // Empty string should fail to parse
    bool result = ISDeviceCal::loadCalibrationFromJsonString("", NULL, &info);
    EXPECT_FALSE(result);
}

// ---- Consistency: all three methods produce the same result ----

TEST_F(test_ISDeviceCal, allMethods_produceConsistentResults)
{
    json jObj = makeTestCalJson(55001);
    std::string path = writeTempCalFile(jObj, "test_cal_consistency.json");
    std::string jsonStr = jObj.dump();

    // Load via file
    sensor_cal_info_t infoFile = {};
    sensor_tcal_group_t tcalFile = {};
    ASSERT_TRUE(ISDeviceCal::loadCalibrationFromJsonFile(path, NULL, &infoFile, NULL, &tcalFile));

    // Load via json object
    sensor_cal_info_t infoObj = {};
    sensor_tcal_group_t tcalObj = {};
    ASSERT_TRUE(ISDeviceCal::loadCalibrationFromJsonObj(jObj, NULL, &infoObj, NULL, &tcalObj));

    // Load via string
    sensor_cal_info_t infoStr = {};
    sensor_tcal_group_t tcalStr = {};
    ASSERT_TRUE(ISDeviceCal::loadCalibrationFromJsonString(jsonStr, NULL, &infoStr, NULL, &tcalStr));

    // All should produce the same info
    EXPECT_EQ(infoFile.devSerialNum, infoObj.devSerialNum);
    EXPECT_EQ(infoObj.devSerialNum, infoStr.devSerialNum);
    EXPECT_EQ(infoFile.version[0], infoObj.version[0]);
    EXPECT_EQ(infoObj.version[0], infoStr.version[0]);

    // All should produce the same tcal
    EXPECT_EQ(tcalFile.gyr[0].numPts, tcalObj.gyr[0].numPts);
    EXPECT_EQ(tcalObj.gyr[0].numPts, tcalStr.gyr[0].numPts);
    EXPECT_NEAR(tcalFile.gyr[0].pt[0].temp, tcalObj.gyr[0].pt[0].temp, 0.001f);
    EXPECT_NEAR(tcalObj.gyr[0].pt[0].temp, tcalStr.gyr[0].pt[0].temp, 0.001f);

    std::remove(path.c_str());
}

// ---- Round-trip: save → load → compare ----

TEST_F(test_ISDeviceCal, roundTrip_saveAndLoad)
{
    // Set up calibration data
    sensor_cal_info_t origInfo = {};
    origInfo.version[0] = 2;
    origInfo.version[1] = 1;
    origInfo.version[2] = 0;
    origInfo.version[3] = 0;
    origInfo.devSerialNum = 66001;
    origInfo.calDate[0] = 25;  // 2025
    origInfo.calDate[1] = 3;
    origInfo.calDate[2] = 13;
    origInfo.calTime[0] = 10;
    origInfo.calTime[1] = 30;
    origInfo.calTime[2] = 0;
    origInfo.size = sizeof(sensor_cal_info_t);

    sensor_mcal_group_t origMcal = {};
    // Set identity matrices for gyro
    for (int d = 0; d < MAX_IMU_DEVICES; d++)
    {
        origMcal.pqr[d].orth[0] = 1.01f; origMcal.pqr[d].orth[4] = 1.0f; origMcal.pqr[d].orth[8] = 1.0f;
        origMcal.pqr[d].bias[0] = 0.001f; origMcal.pqr[d].bias[1] = 0.002f; origMcal.pqr[d].bias[2] = 0.003f;
        origMcal.acc[d].orth[0] = 1.0f; origMcal.acc[d].orth[4] = 1.02f; origMcal.acc[d].orth[8] = 1.0f;
        origMcal.acc[d].bias[0] = 0.01f;
    }

    std::string path = "/tmp/test_cal_roundtrip.json";
    ASSERT_TRUE(ISDeviceCal::saveCalibrationToJsonObj(path, NULL, &origInfo, NULL, &origMcal));

    // Load it back
    sensor_cal_info_t loadInfo = {};
    sensor_mcal_group_t loadMcal = {};
    ASSERT_TRUE(ISDeviceCal::loadCalibrationFromJsonFile(path, NULL, &loadInfo, NULL, NULL, &loadMcal));

    EXPECT_EQ(loadInfo.devSerialNum, origInfo.devSerialNum);
    EXPECT_EQ(loadInfo.version[0], origInfo.version[0]);
    EXPECT_EQ(loadInfo.version[1], origInfo.version[1]);

    // Verify motion cal data survived round-trip
    EXPECT_NEAR(loadMcal.pqr[0].orth[0], origMcal.pqr[0].orth[0], 0.001f);
    EXPECT_NEAR(loadMcal.pqr[0].bias[0], origMcal.pqr[0].bias[0], 0.001f);
    EXPECT_NEAR(loadMcal.acc[0].orth[4], origMcal.acc[0].orth[4], 0.001f);

    std::remove(path.c_str());
}


// =====================================================================================
// SN-7966: v1.3 <-> v1.4 conversion + version-aware upload tests
// =====================================================================================

namespace {

// Populate a v1p4 cal with distinguishable per-device values, then compute info checksum.
static void buildV1p4Sample(sensor_cal_v1p4_t &cal, uint32_t serialNum = 60010)
{
    memset(&cal, 0, sizeof(cal));
    cal.info.size = sizeof(sensor_cal_info_t);
    cal.info.version[0] = 1;
    cal.info.version[1] = 4;
    cal.info.devSerialNum = serialNum;
    cal.info.checksum = flashChecksum32(&cal.info, cal.info.size);

    for (int d = 0; d < NUM_IMU_DEVICES_V1P4; d++)
    {
        cal.data.mcal.pqr[d].orth[0] = 1.0f + 0.01f * d;
        cal.data.mcal.pqr[d].bias[0] = 0.001f * (d + 1);
        cal.data.mcal.acc[d].orth[4] = 1.0f + 0.02f * d;
    }
    for (int d = 0; d < NUM_MAG_DEVICES_V1P4; d++)
    {
        cal.data.mcal.mag[d].orth[0] = 2.5f;
        cal.data.mcal.mag[d].bias[1] = 0.5f;
    }
    cal.data.dinfo.size = sizeof(sensor_cal_v1p4_data_t);
    cal.data.dinfo.checksum = flashChecksum32(&cal.data, cal.data.dinfo.size);
}

static void buildV1p3Sample(sensor_cal_v1p3_t &cal, uint32_t serialNum = 60010)
{
    memset(&cal, 0, sizeof(cal));
    cal.info.size = sizeof(sensor_cal_info_t);
    cal.info.version[0] = 1;
    cal.info.version[1] = 3;
    cal.info.devSerialNum = serialNum;
    cal.info.checksum = flashChecksum32(&cal.info, cal.info.size);

    for (int d = 0; d < NUM_IMU_DEVICES_V1P3; d++)
    {
        cal.data.mcal.pqr[d].orth[0] = 1.0f + 0.01f * d;
        cal.data.mcal.pqr[d].bias[0] = 0.001f * (d + 1);
    }
    for (int d = 0; d < NUM_MAG_DEVICES_V1P3; d++)
    {
        cal.data.mcal.mag[d].orth[0] = 2.5f + 0.1f * d;
    }
    cal.data.dinfo.size = sizeof(sensor_cal_v1p3_data_t);
    cal.data.dinfo.checksum = flashChecksum32(&cal.data, cal.data.dinfo.size);
}

} // namespace

TEST(ISDeviceCalConvert, V1p4ToV1p3PreservesSharedFields)
{
    sensor_cal_v1p4_t v1p4;
    buildV1p4Sample(v1p4, 60010);

    sensor_cal_v1p3_t v1p3;
    convert_sensor_cal_v1p4_to_v1p3(&v1p4, &v1p3);

    EXPECT_EQ(v1p3.info.version[0], 1);
    EXPECT_EQ(v1p3.info.version[1], 3);
    EXPECT_EQ(v1p3.info.devSerialNum, 60010u);

    // First NUM_IMU_DEVICES_V1P3 IMUs survive the downgrade
    for (int d = 0; d < NUM_IMU_DEVICES_V1P3; d++)
    {
        EXPECT_FLOAT_EQ(v1p3.data.mcal.pqr[d].orth[0], v1p4.data.mcal.pqr[d].orth[0]);
        EXPECT_FLOAT_EQ(v1p3.data.mcal.pqr[d].bias[0], v1p4.data.mcal.pqr[d].bias[0]);
    }
    // First mag survives
    EXPECT_FLOAT_EQ(v1p3.data.mcal.mag[0].orth[0], v1p4.data.mcal.mag[0].orth[0]);
    // v1p3.mag[1] (no v1.4 source) is set to identity defaults by set_sensor_cal_data_defaults_v1p3
    EXPECT_FLOAT_EQ(v1p3.data.mcal.mag[1].orth[0], 1.0f);
    EXPECT_FLOAT_EQ(v1p3.data.mcal.mag[1].orth[4], 1.0f);
    EXPECT_FLOAT_EQ(v1p3.data.mcal.mag[1].orth[8], 1.0f);
}

TEST(ISDeviceCalConvert, V1p3ToV1p4PreservesSharedFields)
{
    sensor_cal_v1p3_t v1p3;
    buildV1p3Sample(v1p3, 60011);

    sensor_cal_v1p4_t v1p4;
    convert_sensor_cal_v1p3_to_v1p4(&v1p3, &v1p4);

    EXPECT_EQ(v1p4.info.version[0], 1);
    EXPECT_EQ(v1p4.info.version[1], 4);
    EXPECT_EQ(v1p4.info.devSerialNum, 60011u);

    for (int d = 0; d < NUM_IMU_DEVICES_V1P3; d++)
    {
        EXPECT_FLOAT_EQ(v1p4.data.mcal.pqr[d].orth[0], v1p3.data.mcal.pqr[d].orth[0]);
        EXPECT_FLOAT_EQ(v1p4.data.mcal.pqr[d].bias[0], v1p3.data.mcal.pqr[d].bias[0]);
    }
    EXPECT_FLOAT_EQ(v1p4.data.mcal.mag[0].orth[0], v1p3.data.mcal.mag[0].orth[0]);
    // v1p4 IMU slots beyond v1p3 are identity
    for (int d = NUM_IMU_DEVICES_V1P3; d < NUM_IMU_DEVICES_V1P4; d++)
    {
        EXPECT_FLOAT_EQ(v1p4.data.mcal.pqr[d].orth[0], 1.0f);
        EXPECT_FLOAT_EQ(v1p4.data.mcal.pqr[d].orth[4], 1.0f);
        EXPECT_FLOAT_EQ(v1p4.data.mcal.pqr[d].orth[8], 1.0f);
    }
}

TEST(ISDeviceCalConvert, V1p4ToV1p3RecomputesChecksums)
{
    sensor_cal_v1p4_t v1p4;
    buildV1p4Sample(v1p4);

    sensor_cal_v1p3_t v1p3;
    convert_sensor_cal_v1p4_to_v1p3(&v1p4, &v1p3);

    EXPECT_EQ(v1p3.info.checksum, flashChecksum32(&v1p3.info, v1p3.info.size));
    EXPECT_EQ(v1p3.data.dinfo.checksum, flashChecksum32(&v1p3.data, v1p3.data.dinfo.size));
    EXPECT_EQ(v1p3.info.size, sizeof(sensor_cal_info_t));
    EXPECT_EQ(v1p3.data.dinfo.size, sizeof(sensor_cal_v1p3_data_t));
}

TEST(ISDeviceCalConvert, RoundTripV1p4ToV1p3ToV1p4PreservesSharedSlots)
{
    sensor_cal_v1p4_t orig;
    buildV1p4Sample(orig, 60012);

    sensor_cal_v1p3_t intermediate;
    convert_sensor_cal_v1p4_to_v1p3(&orig, &intermediate);

    sensor_cal_v1p4_t out;
    convert_sensor_cal_v1p3_to_v1p4(&intermediate, &out);

    EXPECT_EQ(out.info.devSerialNum, orig.info.devSerialNum);
    // Slots that fit in v1.3 (first 3 IMUs, first mag) round-trip exactly
    for (int d = 0; d < NUM_IMU_DEVICES_V1P3; d++)
    {
        EXPECT_FLOAT_EQ(out.data.mcal.pqr[d].orth[0], orig.data.mcal.pqr[d].orth[0]);
        EXPECT_FLOAT_EQ(out.data.mcal.pqr[d].bias[0], orig.data.mcal.pqr[d].bias[0]);
    }
    EXPECT_FLOAT_EQ(out.data.mcal.mag[0].orth[0], orig.data.mcal.mag[0].orth[0]);
}

TEST(ISDeviceCalUpload, RefusesUnknownHardwareVersion)
{
    sensor_cal_v1p4_t cal;
    buildV1p4Sample(cal);

    dev_info_t devInfo = {};
    devInfo.hardwareVer[0] = 0; // unresolved (e.g. bootloader / unconnected)

    int state = 0;
    ISDeviceCal::cal_upload_ctx_t ctx;
    int result = ISDeviceCal::uploadSensorCalStep(/*port=*/nullptr, state, cal, devInfo, ctx);
    EXPECT_EQ(result, -1) << "Upload must refuse when hardware version is unresolved";
}

TEST(ISDeviceCalUpload, AcceptsImx5AndImx6HardwareVersions)
{
    sensor_cal_v1p4_t cal;
    buildV1p4Sample(cal);

    // Note: full upload would call comManagerSendData on a port, which will fail
    // without a registered port and return non-zero from comManagerSendData. That
    // surfaces as state machine returning 0 (still "in progress"), not -1. So we
    // assert "not the refusal code" rather than "success".
    dev_info_t imx5 = {};
    imx5.hardwareVer[0] = 5;
    int state5 = 0;
    ISDeviceCal::cal_upload_ctx_t ctx5;
    EXPECT_NE(-1, ISDeviceCal::uploadSensorCalStep(nullptr, state5, cal, imx5, ctx5));

    dev_info_t imx6 = {};
    imx6.hardwareVer[0] = 6;
    int state6 = 0;
    ISDeviceCal::cal_upload_ctx_t ctx6;
    EXPECT_NE(-1, ISDeviceCal::uploadSensorCalStep(nullptr, state6, cal, imx6, ctx6));
}


// ---- SN-8984: unsigned serials and the Manufacturing Database info stanza ----

// The GPX unit that shares legacy SN910564648 with another wafer
static sCalDeviceIdentity makeGpxIdentity()
{
    sCalDeviceIdentity id;
    id.hwType = "GPX-1.0";
    id.serialNumber = 3054153446u;                 // v2 range: bit 31 set
    id.manf.uid[0] = 0x001D0028u; id.manf.uid[1] = 0x41465006u; id.manf.uid[2] = 0x20363841u; id.manf.uid[3] = 0;
    id.manf.lotNumber = 690;
    id.manf.hardwareId = 0x1040;
    id.manf.key = 2;
    id.manf.platformType = 0;
    id.manf.reserved = 7;
    memcpy(id.manf.date, "20261020144538Z", 15);
    id.calBitStatus = 65;
    id.calDateTimeMs = 1792508531000ll;            // 2026-10-20T15:02:11Z
    return id;
}

TEST_F(test_ISDeviceCal, serialAbove2G_writtenUnsignedAndRoundTrips)
{
    info.devSerialNum = 3054153446u;
    json j = ISDeviceCal::buildCalibrationJson("", nullptr, &info);
    ASSERT_TRUE(j["info"]["devSerialNum"].is_number_unsigned());
    EXPECT_EQ(j["info"]["devSerialNum"].get<uint32_t>(), 3054153446u);

    sensor_cal_info_t out = {};
    sensor_data_info_t dout = {};
    ASSERT_TRUE(ISDeviceCal::loadCalibrationFromJsonObj(j, nullptr, &out, &dout));
    EXPECT_EQ(out.devSerialNum, 3054153446u);
}

TEST_F(test_ISDeviceCal, serialAbove2G_legacyNegativeFileStillLoads)
{
    // Files written before the fix hold serials >= 2^31 as negative numbers
    json j = makeTestCalJson(12345);
    j["info"]["devSerialNum"] = (int64_t)(int32_t)3054153446u;      // -1240813850
    ASSERT_LT(j["info"]["devSerialNum"].get<int64_t>(), 0);

    sensor_cal_info_t out = {};
    sensor_data_info_t dout = {};
    ASSERT_TRUE(ISDeviceCal::loadCalibrationFromJsonObj(j, nullptr, &out, &dout));
    EXPECT_EQ(out.devSerialNum, 3054153446u);
}

TEST_F(test_ISDeviceCal, identityStanza_usesDbContractKeys)
{
    info.devSerialNum = 12345;      // a stale value in the device cal info must not win over the device's serial
    sCalDeviceIdentity id = makeGpxIdentity();
    json j = ISDeviceCal::buildCalibrationJson("", nullptr, &info, nullptr, nullptr, -1, &id);
    const json& i = j["info"];

    EXPECT_EQ(i["devSerialNum"].get<uint32_t>(), 3054153446u);
    EXPECT_EQ(i["hwType"], "GPX-1.0");
    EXPECT_EQ(i["manfUid"], "28001d00065046414138362000000000");
    EXPECT_EQ(i["manfLot"].get<uint32_t>(), 690u);
    EXPECT_TRUE(i["manfLot"].is_number());
    EXPECT_EQ(i["manfDateTime"], "2026-10-20T14:45:38Z");
    EXPECT_EQ(i["manfHardwareId"].get<uint32_t>(), 0x1040u);
    EXPECT_EQ(i["manfOtpWriteCount"].get<uint32_t>(), 2u);
    EXPECT_EQ(i["manfPlatformType"].get<int32_t>(), 0);
    ASSERT_TRUE(i["manfReserved"].is_array());
    ASSERT_EQ(i["manfReserved"].size(), 1u);
    EXPECT_EQ(i["manfReserved"][0].get<uint32_t>(), 7u);
    EXPECT_EQ(i["calBitStatus"].get<uint32_t>(), 65u);
    EXPECT_EQ(i["calDateTime"], "2026-10-20T15:02:11.000Z");

    // Server-owned or retired keys are never sent
    EXPECT_FALSE(i.contains("devUuid"));
    EXPECT_FALSE(i.contains("devSTM32UID"));
    EXPECT_FALSE(i.contains("manfInfoUid"));
    EXPECT_FALSE(i.contains("calType"));
}

TEST_F(test_ISDeviceCal, identityStanza_calUuidIsDerivedFromCalDateTime) {
    sCalDeviceIdentity id = makeGpxIdentity();
    json j = ISDeviceCal::buildCalibrationJson("", nullptr, &info, nullptr, nullptr, -1, &id);
    std::string u = j["info"]["calUuid"].get<std::string>();
    EXPECT_EQ(u, utils::deterministicCalUuid(id.calDateTimeMs, id.hwType, id.serialNumber, utils::manfUidToString(id.manf.uid)));  // what the Manufacturing Database derives
    EXPECT_EQ(u, ISDeviceCal::buildCalibrationJson("", nullptr, &info, nullptr, nullptr, -1, &id)["info"]["calUuid"].get<std::string>());
    ASSERT_EQ(u.size(), 36u);
    EXPECT_EQ(u[14], '7');
    char prefix[16];
    snprintf(prefix, sizeof(prefix), "%08llx%04llx", (unsigned long long)((id.calDateTimeMs >> 16) & 0xFFFFFFFFull), (unsigned long long)(id.calDateTimeMs & 0xFFFFull));
    EXPECT_EQ(u.substr(0, 8) + u.substr(9, 4), std::string(prefix));

    id.calUuid = "01a159d5-9138-7a3c-9e41-5b2d8f07c612";
    j = ISDeviceCal::buildCalibrationJson("", nullptr, &info, nullptr, nullptr, -1, &id);
    EXPECT_EQ(j["info"]["calUuid"], "01a159d5-9138-7a3c-9e41-5b2d8f07c612");

    id.calUuid.clear();
    id.calDateTimeMs = 0;
    j = ISDeviceCal::buildCalibrationJson("", nullptr, &info, nullptr, nullptr, -1, &id);
    EXPECT_FALSE(j["info"].contains("calUuid"));
    EXPECT_FALSE(j["info"].contains("calDateTime"));
}

/** Sets the process time zone for one test and restores the previous one afterwards. */
class ScopedTimeZone {
   public:
    /**
     * Sets TZ and applies it.
     * @param tz a POSIX TZ string, e.g. "MST7MDT,M3.2.0,M11.1.0"
     */
    explicit ScopedTimeZone(const char* tz) {
        const char* old = getenv("TZ");
        hadOld_ = (old != nullptr);
        if (hadOld_) old_ = old;
        setTz(tz);
    }
    ~ScopedTimeZone() { setTz(hadOld_ ? old_.c_str() : nullptr); }
    ScopedTimeZone(const ScopedTimeZone&) = delete;
    ScopedTimeZone& operator=(const ScopedTimeZone&) = delete;

   private:
    /**
     * Sets or unsets TZ and applies it.
     * @param tz the TZ value, or nullptr to unset it
     */
    static void setTz(const char* tz) {
#ifdef _WIN32
        _putenv_s("TZ", tz ? tz : "");
        _tzset();
#else
        if (tz)
            setenv("TZ", tz, 1);
        else
            unsetenv("TZ");
        tzset();
#endif
    }
    bool hadOld_ = false;  //!< TZ was set before
    std::string old_;      //!< its previous value
};

/** Host time zones the calibration time conversion must not depend on: UTC, US Mountain and Japan (no daylight time). */
#ifdef _WIN32
static const char* const HOST_TIME_ZONES[] = {"UTC0", "MST7MDT", "JST-9"};  // the MSVC runtime takes only zone names and applies US rules
#else
static const char* const HOST_TIME_ZONES[] = {"UTC0", "MST7MDT,M3.2.0,M11.1.0", "JST-9"};
#endif

// The vectors calibration-db checks (identity.rs, converter device.rs) and specifies for clients in CLIENT_API.md
static const char* const SN522807_UID = "16002b0016504b533339312000000000";

TEST(test_deterministicCalUuid, matchesManufacturingDatabase) {
    const int64_t ms = 1786028482000ll;  // 2026-08-06T15:01:22Z
    EXPECT_EQ(utils::deterministicCalUuid(ms, "IMX-5.0", 522807u, SN522807_UID), "019fd797-ddd0-7593-b168-58830a0216d6");
    EXPECT_EQ(utils::deterministicCalUuid(ms, "IMX-5.0", 522807u, ""), "019fd797-ddd0-70e2-ad25-dea78befac37");  // legacy device, no UID
    EXPECT_EQ(utils::deterministicCalUuid(ms, "IMX-6.0", 522807u, SN522807_UID), "019fd797-ddd0-7fdb-a0fc-573bb6284ed8");
}

TEST(test_deterministicCalUuid, sameInputsSameUuidAndEachInputMatters) {
    const std::string u = utils::deterministicCalUuid(1795152136000ll, "IMX-5.0", 944779286u, SN522807_UID);
    EXPECT_EQ(u, utils::deterministicCalUuid(1795152136000ll, "IMX-5.0", 944779286u, SN522807_UID));
    EXPECT_NE(u, utils::deterministicCalUuid(1795152137000ll, "IMX-5.0", 944779286u, SN522807_UID));
    EXPECT_NE(u, utils::deterministicCalUuid(1795152136000ll, "IMX-5.0", 944779287u, SN522807_UID));
    EXPECT_NE(u, utils::deterministicCalUuid(1795152136000ll, "IMX-6.0", 944779286u, SN522807_UID));
    EXPECT_NE(u, utils::deterministicCalUuid(1795152136000ll, "IMX-5.0", 944779286u, "28001d00065046414138362000000000"));  // a serial collision
    EXPECT_EQ(u.substr(0, 8) + u.substr(9, 4), "01a1f767c740");                                                             // 48-bit timestamp, big-endian
    EXPECT_EQ(u[14], '7');                                                                                                  // version 7
    EXPECT_NE(std::string("89ab").find(u[19]), std::string::npos);                                                          // variant 10xx
}

/**
 * A sensor_cal_info_t holding a calibration date and local time.
 * @param year four-digit year
 * @param month 1 to 12
 * @param day day of the month
 * @param hour 0 to 23
 * @param minute 0 to 59
 * @param second 0 to 59
 * @return the info
 */
static sensor_cal_info_t makeCalInfo(int year, int month, int day, int hour, int minute, int second) {
    sensor_cal_info_t ci = {};
    ci.calDate[0] = (uint8_t)(year - 2000);
    ci.calDate[1] = (uint8_t)month;
    ci.calDate[2] = (uint8_t)day;
    ci.calTime[0] = (uint8_t)hour;
    ci.calTime[1] = (uint8_t)minute;
    ci.calTime[2] = (uint8_t)second;
    return ci;
}

TEST_F(test_ISDeviceCal, calInfoToUnixMs_convertsStationLocalTimeToUtcOnAnyHost) {
    // The station records US Mountain time. Every host must read it the same way, as the Manufacturing Database does, or one
    // calibration would get a different calUuid on each workstation it is uploaded from.
    for (const char* hostZone : HOST_TIME_ZONES) {
        SCOPED_TRACE(hostZone);
        ScopedTimeZone tz(hostZone);
        int64_t ms = 0;

        // SN944779286's calibration: calDate 2026-11-19, calTime 22:22:16 (MST) is 2026-11-20T05:22:16Z
        ASSERT_TRUE(ISDeviceCal::calInfoToUnixMs(makeCalInfo(2026, 11, 19, 22, 22, 16), ms));
        EXPECT_EQ(ms, 1795152136000ll);

        ASSERT_TRUE(ISDeviceCal::calInfoToUnixMs(makeCalInfo(2026, 7, 4, 12, 0, 0), ms));  // MDT
        EXPECT_EQ(utils::unixMsToRfc3339(ms), "2026-07-04T18:00:00.000Z");

        ASSERT_TRUE(ISDeviceCal::calInfoToUnixMs(makeCalInfo(2026, 11, 1, 1, 30, 0), ms));  // repeated hour: the earlier, MDT
        EXPECT_EQ(utils::unixMsToRfc3339(ms), "2026-11-01T07:30:00.000Z");

        EXPECT_FALSE(ISDeviceCal::calInfoToUnixMs(makeCalInfo(2026, 3, 8, 2, 30, 0), ms));  // spring gap: never happened
    }
}

TEST(test_usMountainTimeToUnixMs, daylightSavingBoundaries) {
    // Each value is what America/Denver gives (the Manufacturing Database converter uses chrono-tz, earliest instant)
    int64_t ms = 0;
    ASSERT_TRUE(utils::usMountainTimeToUnixMs(2026, 3, 8, 1, 59, 59, ms));  // last second of MST
    EXPECT_EQ(utils::unixMsToRfc3339(ms), "2026-03-08T08:59:59.000Z");
    ASSERT_TRUE(utils::usMountainTimeToUnixMs(2026, 3, 8, 3, 0, 0, ms));  // first second of MDT
    EXPECT_EQ(utils::unixMsToRfc3339(ms), "2026-03-08T09:00:00.000Z");
    ASSERT_TRUE(utils::usMountainTimeToUnixMs(2026, 11, 1, 0, 59, 59, ms));
    EXPECT_EQ(utils::unixMsToRfc3339(ms), "2026-11-01T06:59:59.000Z");
    ASSERT_TRUE(utils::usMountainTimeToUnixMs(2026, 11, 1, 2, 0, 0, ms));  // MST again
    EXPECT_EQ(utils::unixMsToRfc3339(ms), "2026-11-01T09:00:00.000Z");

    // Before 2007: first Sunday of April to last Sunday of October
    EXPECT_FALSE(utils::usMountainTimeToUnixMs(2006, 4, 2, 2, 30, 0, ms));
    ASSERT_TRUE(utils::usMountainTimeToUnixMs(2006, 3, 12, 12, 0, 0, ms));  // the 2007 rule's start date, still MST in 2006
    EXPECT_EQ(utils::unixMsToRfc3339(ms), "2006-03-12T19:00:00.000Z");
    ASSERT_TRUE(utils::usMountainTimeToUnixMs(2006, 10, 29, 1, 30, 0, ms));
    EXPECT_EQ(utils::unixMsToRfc3339(ms), "2006-10-29T07:30:00.000Z");

    // Dates that do not exist
    EXPECT_FALSE(utils::usMountainTimeToUnixMs(2026, 2, 29, 12, 0, 0, ms));
    EXPECT_TRUE(utils::usMountainTimeToUnixMs(2024, 2, 29, 12, 0, 0, ms));
    EXPECT_FALSE(utils::usMountainTimeToUnixMs(2026, 4, 31, 12, 0, 0, ms));
}

TEST_F(test_ISDeviceCal, calInfoToUnixMs_rejectsBlankCalibration) {
    sensor_cal_info_t blank = {};
    int64_t ms = 0;
    EXPECT_FALSE(ISDeviceCal::calInfoToUnixMs(blank, ms));
    EXPECT_FALSE(ISDeviceCal::calInfoToUnixMs(makeCalInfo(2026, 13, 1, 0, 0, 0), ms));
    EXPECT_FALSE(ISDeviceCal::calInfoToUnixMs(makeCalInfo(2026, 1, 1, 24, 0, 0), ms));
}

TEST_F(test_ISDeviceCal, identityStanza_sameCalibrationSameCalUuidWhenSavedOrUploadedAgain) {
    // The station saves and uploads a calibration more than once, and a calibration loaded from the database onto the device is
    // uploaded again: each time the identity comes from the calibration's own date and time, so the calUuid is the same.
    sensor_cal_info_t ci = makeCalInfo(2026, 11, 19, 22, 22, 16);
    ci.devSerialNum = 944779286u;
    sCalDeviceIdentity id = makeGpxIdentity();
    id.serialNumber = 944779286u;
    ASSERT_TRUE(ISDeviceCal::calInfoToUnixMs(ci, id.calDateTimeMs));

    json first = ISDeviceCal::buildCalibrationJson("", nullptr, &ci, nullptr, nullptr, -1, &id);
    id.calBitStatus ^= 0x1;  // changes between uploads; not part of the identity
    json second = ISDeviceCal::buildCalibrationJson("", nullptr, &ci, nullptr, nullptr, -1, &id);

    EXPECT_EQ(first["info"]["calUuid"], second["info"]["calUuid"]);
    EXPECT_EQ(first["info"]["calDateTime"], "2026-11-20T05:22:16.000Z");
    EXPECT_EQ(first["info"]["calUuid"], "01a1f767-c740-7300-b84e-ebc91af5f15a");  // the calibration-db derivation for these inputs
}

TEST_F(test_ISDeviceCal, identityStanza_unsetUidIsNoUid) {
    // A UID that reads all zeros or all ones was never programmed. The device is a legacy one: no manfUid is sent, and the calUuid
    // uses the empty UID, as the Manufacturing Database derives it.
    for (uint32_t fill : {0u, 0xFFFFFFFFu}) {
        SCOPED_TRACE(fill);
        sCalDeviceIdentity id = makeGpxIdentity();
        for (uint32_t& w : id.manf.uid) w = fill;
        id.hwType = "IMX-5.0";
        id.serialNumber = 522807u;
        id.calDateTimeMs = 1786028482000ll;

        json j = ISDeviceCal::buildCalibrationJson("", nullptr, &info, nullptr, nullptr, -1, &id);
        EXPECT_FALSE(j["info"].contains("manfUid"));
        EXPECT_EQ(j["info"]["calUuid"], "019fd797-ddd0-70e2-ad25-dea78befac37");  // the no-UID vector
        EXPECT_FALSE(ISDeviceCal::buildDeviceJson(id).contains("manfUid"));
    }
}

TEST_F(test_ISDeviceCal, identityStanza_legacyZonelessDateIsOmitted)
{
    sCalDeviceIdentity id = makeGpxIdentity();
    memset(id.manf.date, 0, sizeof(id.manf.date));
    memcpy(id.manf.date, "20261020144538", 14);                       // written before the UTC "Z" marker
    json j = ISDeviceCal::buildCalibrationJson("", nullptr, &info, nullptr, nullptr, -1, &id);
    EXPECT_FALSE(j["info"].contains("manfDateTime"));
    EXPECT_TRUE(j["info"].contains("manfUid"));
}

TEST_F(test_ISDeviceCal, identityStanza_savedFileMatchesBuiltJson)
{
    info.devSerialNum = 3054153446u;
    sCalDeviceIdentity id = makeGpxIdentity();
    id.calUuid = "01a159d5-9138-7a3c-9e41-5b2d8f07c612";    // a generated calUuid has random bits, so two builds differ; callers build once and use that object for both
    std::string path = "/tmp/test_cal_identity_stanza.json";
    ASSERT_TRUE(ISDeviceCal::saveCalibrationToJsonObj(path, nullptr, &info, nullptr, nullptr, -1, &id));

    std::ifstream f(path);
    json fromFile = json::parse(f);
    json built = ISDeviceCal::buildCalibrationJson(path, nullptr, &info, nullptr, nullptr, -1, &id);
    EXPECT_EQ(fromFile, built) << "the uploaded stream and the saved file must be identical";
    std::remove(path.c_str());
}

TEST_F(test_ISDeviceCal, makeIdentity_fillsFromDevInfoAndManufacturingInfo)
{
    dev_info_t dev = {};
    dev.hardwareType = IS_HARDWARE_TYPE_IMX;
    dev.hardwareVer[0] = 6;
    dev.hardwareVer[1] = 0;
    dev.serialNumber = 2404493367u;
    manufacturing_info_t manf = {};
    manf.lotNumber = 690;
    sCalDeviceIdentity id = ISDeviceCal::makeIdentity(dev, manf, 65, 1000);
    EXPECT_EQ(id.hwType, "IMX-6.0");
    EXPECT_EQ(id.serialNumber, 2404493367u);
    EXPECT_EQ(id.manf.lotNumber, 690u);
    EXPECT_EQ(id.calBitStatus, 65u);
    EXPECT_EQ(id.calDateTimeMs, 1000);
}


// ---- SN-8984: ISDeviceCal::loadFromURL against a mocked calibration DB ----

// Loopback HTTP server (cpp-httplib, as test_RelayPortFactory.cpp uses) that answers any request from a path -> (status, body) table
// (404 for an unknown path) and records every request's path, method and body.
class RoutedHttpServer {
public:
    void addRoute(const std::string& path, int status, const std::string& body) { m_routes[path] = {status, body}; }

    bool start()
    {
        m_port = m_server.bind_to_any_port("127.0.0.1");        // an ephemeral port: tests can run in parallel
        if (m_port <= 0) return false;

        auto handler = [this](const httplib::Request& req, httplib::Response& res) {
            { std::lock_guard<std::mutex> lock(m_mutex); m_requests.push_back(req.path); m_methods.push_back(req.method); m_bodies[req.path] = req.body; }
            auto it = m_routes.find(req.path);
            res.status = (it != m_routes.end()) ? it->second.first : 404;
            res.set_content((it != m_routes.end()) ? it->second.second : "{}", "application/json");
        };
        m_server.Get(".*", handler);
        m_server.Put(".*", handler);
        m_server.Post(".*", handler);

        m_thread = std::thread([this] { m_server.listen_after_bind(); });
        while (!m_server.is_running()) std::this_thread::sleep_for(std::chrono::milliseconds(5));
        return true;
    }

    ~RoutedHttpServer()
    {
        m_server.stop();
        if (m_thread.joinable()) m_thread.join();
    }

    std::string url() const { return "http://127.0.0.1:" + std::to_string(m_port); }
    std::vector<std::string> requests() { std::lock_guard<std::mutex> lock(m_mutex); return m_requests; }
    std::vector<std::string> methods() { std::lock_guard<std::mutex> lock(m_mutex); return m_methods; }
    std::string lastBody(const std::string& path) { std::lock_guard<std::mutex> lock(m_mutex); auto it = m_bodies.find(path); return it == m_bodies.end() ? "" : it->second; }

private:
    httplib::Server m_server;
    std::map<std::string, std::pair<int, std::string>> m_routes;
    std::vector<std::string> m_requests, m_methods;
    std::map<std::string, std::string> m_bodies;
    std::mutex m_mutex;
    std::thread m_thread;
    int m_port = 0;
};

class test_ISDeviceCal_loadFromURL : public ::testing::Test {
protected:
    void SetUp() override {
        dev = {};
        dev.hardwareType = IS_HARDWARE_TYPE_IMX;
        dev.hardwareVer[0] = 6;
        dev.serialNumber = 3054153446u;
        manf = {};
        manf.uid[0] = 0x001D0028u; manf.uid[1] = 0x41465006u; manf.uid[2] = 0x20363841u;
        uidHex = "28001d00065046414138362000000000";
        base = "/api/calibration/device/IMX-6.0/3054153446";
    }

    // The calibration the DB returns for calUuid "cal-1", with a matching identity unless overridden
    std::string calBody(uint32_t serial = 3054153446u, const std::string& hw = "IMX-6.0", const std::string& uid = "28001d00065046414138362000000000")
    {
        json j = makeTestCalJson(serial);
        j["info"]["devSerialNum"] = serial;
        j["info"]["hwType"] = hw;
        j["info"]["manfUid"] = uid;
        return j.dump();
    }
    static std::string list(const std::vector<std::string>& deviceUuids)
    {
        json j = json::object();
        for (const auto& d : deviceUuids)
            j[d] = json::array({ json{{"calUuid", "cal-1"}, {"calDateTime", "2026-10-01T00:00:00Z"}} });
        return j.dump();
    }

    dev_info_t dev;
    manufacturing_info_t manf;
    std::string uidHex, base;
};

TEST_F(test_ISDeviceCal_loadFromURL, uidRouteIsTriedFirst)
{
    RoutedHttpServer srv;
    srv.addRoute(base + "/" + uidHex, 200, list({"dev-A"}));
    srv.addRoute("/api/calibration/cal-1", 200, calBody());
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    auto r = cal.loadFromURL(srv.url(), dev, &manf);
    EXPECT_EQ(r.statusCode, 200) << r.statusMessage;
    EXPECT_EQ(cal.info.devSerialNum, 3054153446u);
    auto reqs = srv.requests();
    ASSERT_FALSE(reqs.empty());
    EXPECT_EQ(reqs[0], base + "/" + uidHex);
    for (const auto& q : reqs) EXPECT_NE(q, base) << "serial-only route must not be used when the UID route answers";
}

TEST_F(test_ISDeviceCal_loadFromURL, legacyDevice_singleRecord_fallsBackToSerialRoute)
{
    RoutedHttpServer srv;                                   // no route for the UID -> 404
    srv.addRoute(base, 200, list({"dev-A"}));
    srv.addRoute("/api/calibration/cal-1", 200, calBody());
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    auto r = cal.loadFromURL(srv.url(), dev, &manf);
    EXPECT_EQ(r.statusCode, 200) << r.statusMessage;
    auto reqs = srv.requests();
    ASSERT_GE(reqs.size(), 2u);
    EXPECT_EQ(reqs[0], base + "/" + uidHex);
    EXPECT_EQ(reqs[1], base);
}

TEST_F(test_ISDeviceCal_loadFromURL, ambiguousSerial_refusesAndFetchesNoCalibration)
{
    RoutedHttpServer srv;
    srv.addRoute(base, 200, list({"dev-A", "dev-B"}));
    srv.addRoute("/api/calibration/cal-1", 200, calBody());
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    auto r = cal.loadFromURL(srv.url(), dev, &manf);
    EXPECT_EQ(r.statusCode, 409) << r.statusMessage;
    EXPECT_EQ(cal.info.devSerialNum, 0u) << "nothing may be applied";
    for (const auto& q : srv.requests()) EXPECT_NE(q, "/api/calibration/cal-1");
}

TEST_F(test_ISDeviceCal_loadFromURL, noManfInfo_usesSerialRouteOnly)
{
    RoutedHttpServer srv;
    srv.addRoute(base, 200, list({"dev-A"}));
    srv.addRoute("/api/calibration/cal-1", 200, calBody());
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    EXPECT_EQ(cal.loadFromURL(srv.url(), dev).statusCode, 200);
    EXPECT_EQ(srv.requests()[0], base);
}

TEST_F(test_ISDeviceCal_loadFromURL, calibrationForAnotherSerialIsRefused)
{
    RoutedHttpServer srv;
    srv.addRoute(base + "/" + uidHex, 200, list({"dev-A"}));
    srv.addRoute("/api/calibration/cal-1", 200, calBody(910564648u));
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    auto r = cal.loadFromURL(srv.url(), dev, &manf);
    EXPECT_EQ(r.statusCode, 409) << r.statusMessage;
    EXPECT_EQ(cal.info.devSerialNum, 0u);
}

TEST_F(test_ISDeviceCal_loadFromURL, calibrationForAnotherHardwareTypeIsRefused)
{
    RoutedHttpServer srv;
    srv.addRoute(base + "/" + uidHex, 200, list({"dev-A"}));
    srv.addRoute("/api/calibration/cal-1", 200, calBody(3054153446u, "IMX-5.0"));
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    EXPECT_EQ(cal.loadFromURL(srv.url(), dev, &manf).statusCode, 409);
    EXPECT_EQ(cal.info.devSerialNum, 0u);
}

TEST_F(test_ISDeviceCal_loadFromURL, calibrationForAnotherUidIsRefused)
{
    RoutedHttpServer srv;
    srv.addRoute(base, 200, list({"dev-A"}));
    srv.addRoute("/api/calibration/cal-1", 200, calBody(3054153446u, "IMX-6.0", "28001d00055046414138362000000000"));
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    EXPECT_EQ(cal.loadFromURL(srv.url(), dev, &manf).statusCode, 409);
    EXPECT_EQ(cal.info.devSerialNum, 0u);
}

TEST_F(test_ISDeviceCal_loadFromURL, legacyCalibrationWithoutIdentityKeysStillLoads)
{
    // Calibrations stored before the identity keys existed carry only the legacy info stanza
    RoutedHttpServer srv;
    srv.addRoute(base, 200, list({"dev-A"}));
    json legacy = makeTestCalJson(3054153446u);
    legacy["info"]["devSerialNum"] = 3054153446u;
    srv.addRoute("/api/calibration/cal-1", 200, legacy.dump());
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    EXPECT_EQ(cal.loadFromURL(srv.url(), dev).statusCode, 200);
}

TEST_F(test_ISDeviceCal_loadFromURL, invalidSerial_failsWithoutAnyRequest)
{
    RoutedHttpServer srv;
    ASSERT_TRUE(srv.start());
    for (uint32_t bad : { 0u, 0xFFFFFFFFu })
    {
        dev.serialNumber = bad;
        ISDeviceCal cal;
        EXPECT_EQ(cal.loadFromURL(srv.url(), dev, &manf).statusCode, 400) << bad;
    }
    EXPECT_TRUE(srv.requests().empty());
}

// A caller that has just stored a calibration must load that record, not whichever one the device's list orders as newest:
// loadFromURLByUuid() fetches the named calibration directly and never consults the list.
TEST_F(test_ISDeviceCal_loadFromURL, byUuid_loadsTheNamedCalibrationNotTheNewest)
{
    RoutedHttpServer srv;
    srv.addRoute(base + "/" + uidHex, 200, list({"dev-A"}));   // the list names cal-1 as the newest
    srv.addRoute("/api/calibration/cal-1", 200, calBody());
    srv.addRoute("/api/calibration/cal-2", 200, calBody());
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    auto r = cal.loadFromURLByUuid(srv.url(), dev, &manf, "cal-2");
    EXPECT_EQ(r.statusCode, 200) << r.statusMessage;
    EXPECT_EQ(cal.dbCalUuid(), "cal-2");
    EXPECT_EQ(cal.info.devSerialNum, 3054153446u);
    EXPECT_EQ(srv.requests(), std::vector<std::string>{"/api/calibration/cal-2"});
}

// The identity checks of loadFromURL() apply to a calibration named by calUuid as well
TEST_F(test_ISDeviceCal_loadFromURL, byUuid_calibrationForAnotherDeviceIsRefused)
{
    RoutedHttpServer srv;
    srv.addRoute("/api/calibration/cal-2", 200, calBody(910564648u));
    srv.addRoute("/api/calibration/cal-3", 200, calBody(3054153446u, "IMX-6.0", "28001d00055046414138362000000000"));
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    EXPECT_EQ(cal.loadFromURLByUuid(srv.url(), dev, &manf, "cal-2").statusCode, 409);
    EXPECT_EQ(cal.loadFromURLByUuid(srv.url(), dev, &manf, "cal-3").statusCode, 409);
    EXPECT_EQ(cal.info.devSerialNum, 0u) << "nothing may be applied";
    EXPECT_TRUE(cal.dbCalUuid().empty());
}

// An unknown calUuid is reported as not found, and nothing is applied
TEST_F(test_ISDeviceCal_loadFromURL, byUuid_unknownUuidIsNotFound)
{
    RoutedHttpServer srv;
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    EXPECT_EQ(cal.loadFromURLByUuid(srv.url(), dev, &manf, "cal-9").statusCode, 404);
    EXPECT_EQ(cal.info.devSerialNum, 0u);
}

// Without a calUuid or a valid serial there is nothing to load, so no request is sent
TEST_F(test_ISDeviceCal_loadFromURL, byUuid_emptyUuidOrInvalidSerial_failsWithoutAnyRequest)
{
    RoutedHttpServer srv;
    srv.addRoute("/api/calibration/cal-1", 200, calBody());
    ASSERT_TRUE(srv.start());

    ISDeviceCal cal;
    EXPECT_EQ(cal.loadFromURLByUuid(srv.url(), dev, &manf, "").statusCode, 400);
    dev.serialNumber = 0;
    EXPECT_EQ(cal.loadFromURLByUuid(srv.url(), dev, &manf, "cal-1").statusCode, 400);
    EXPECT_TRUE(srv.requests().empty());
}

// A DB that cannot be reached is a connection failure (-1), which callers must not mistake for "no calibration on file" (404)
TEST_F(test_ISDeviceCal_loadFromURL, byUuid_unreachableDbIsAConnectionFailure)
{
    int port = 0;
    {   // a port that was just free and is closed again, so a connection to it is refused
        RoutedHttpServer srv;
        ASSERT_TRUE(srv.start());
        port = std::stoi(srv.url().substr(srv.url().rfind(':') + 1));
    }

    ISDeviceCal cal;
    EXPECT_EQ(cal.loadFromURLByUuid("http://127.0.0.1:" + std::to_string(port), dev, &manf, "cal-1").statusCode, -1);
}


// ---- SN-8984: registering a device in the Manufacturing Database ----

static manufacturing_info_t makeWrittenManf()
{
    manufacturing_info_t m = {};
    m.serialNumber = 3054153446u;
    m.uid[0] = 0x001D0028u; m.uid[1] = 0x41465006u; m.uid[2] = 0x20363841u;
    m.lotNumber = 690;
    m.hardwareId = 0x1040;
    m.key = 2;
    memcpy(m.date, "20261020144538Z", 15);
    return m;
}

TEST(test_manufacturing_info_isWritten, requiresKeySerialRecordAndUid)
{
    manufacturing_info_t m = makeWrittenManf();
    EXPECT_TRUE(manufacturing_info_isWritten(&m));

    manufacturing_info_t x = m; x.key = 0;                              EXPECT_FALSE(manufacturing_info_isWritten(&x)) << "OTP never written";
    x = m; x.serialNumber = 0;                                         EXPECT_FALSE(manufacturing_info_isWritten(&x));
    x = m; x.serialNumber = 0xFFFFFFFFu;                               EXPECT_FALSE(manufacturing_info_isWritten(&x));
    x = m; x.lotNumber = 0;                                            EXPECT_FALSE(manufacturing_info_isWritten(&x));
    x = m; x.hardwareId = 0;                                           EXPECT_FALSE(manufacturing_info_isWritten(&x));
    x = m; memset(x.date, 0, sizeof(x.date));                          EXPECT_FALSE(manufacturing_info_isWritten(&x));
    x = m; memset(x.uid, 0, sizeof(x.uid));                            EXPECT_FALSE(manufacturing_info_isWritten(&x)) << "all-zero UID";
    x = m; memset(x.uid, 0xFF, sizeof(x.uid));                         EXPECT_FALSE(manufacturing_info_isWritten(&x)) << "all-ones UID";
}

TEST(test_ISDeviceCal_deviceJson, hasContractKeysAndNoLegacyOnes)
{
    dev_info_t dev = {};
    dev.hardwareType = IS_HARDWARE_TYPE_GPX;
    dev.hardwareVer[0] = 1;
    dev.serialNumber = 3054153446u;
    sCalDeviceIdentity id = ISDeviceCal::makeIdentity(dev, makeWrittenManf(), 0, 0);
    json j = ISDeviceCal::buildDeviceJson(id);

    EXPECT_EQ(j["hwType"], "GPX-1.0");
    EXPECT_EQ(j["devSerialNum"].get<uint32_t>(), 3054153446u);
    EXPECT_EQ(j["manfUid"], "28001d00065046414138362000000000");
    EXPECT_EQ(j["manfLot"].get<uint32_t>(), 690u);
    EXPECT_EQ(j["manfDateTime"], "2026-10-20T14:45:38Z");
    EXPECT_EQ(j["manfHardwareId"].get<uint32_t>(), 0x1040u);
    EXPECT_EQ(j["manfOtpWriteCount"].get<uint32_t>(), 2u);
    ASSERT_TRUE(j["manfReserved"].is_array());
    for (const char* gone : { "dev_stm32_uid", "manufacture_time", "last_qa_time", "last_qa_hdw_bit_status", "devUuid", "devSTM32UID", "calUuid", "calBitStatus" })
        EXPECT_FALSE(j.contains(gone)) << gone;
}

TEST(test_ISDevice_registerToDb, putsContractBodyAndReturnsServerStatus)
{
    RoutedHttpServer srv;
    srv.addRoute("/api/device", 201, "{\"uuid\":\"x\"}");
    ASSERT_TRUE(srv.start());

    dev_info_t dev = {};
    dev.hardwareType = IS_HARDWARE_TYPE_GPX;
    dev.hardwareVer[0] = 1;
    dev.serialNumber = 3054153446u;
    auto r = ISDevice::RegisterManufacturingInfoToDb(srv.url(), dev, makeWrittenManf());
    EXPECT_EQ(r.statusCode, 201);
    ASSERT_EQ(srv.requests().size(), 1u);
    EXPECT_EQ(srv.methods()[0], "PUT");
    json body = json::parse(srv.lastBody("/api/device"));
    EXPECT_EQ(body["manfUid"], "28001d00065046414138362000000000");
    EXPECT_EQ(body["devSerialNum"].get<uint32_t>(), 3054153446u);
}

TEST(test_ISDevice_registerToDb, sendsNothingWhenOtpNotWritten)
{
    RoutedHttpServer srv;
    ASSERT_TRUE(srv.start());
    dev_info_t dev = {};
    dev.hardwareType = IS_HARDWARE_TYPE_GPX;
    dev.hardwareVer[0] = 1;
    dev.serialNumber = 3054153446u;
    manufacturing_info_t m = makeWrittenManf();
    m.key = 0;
    EXPECT_EQ(ISDevice::RegisterManufacturingInfoToDb(srv.url(), dev, m).statusCode, 412);
    EXPECT_TRUE(srv.requests().empty());
}

// StringToMatrix() must stay dimension-aware: loading a legacy-sized string (e.g. the pre-SN-8833
// 3x144 mag Y/Xhat the magnetometer least-squares ocal used to carry) into a now-narrower
// destination (e.g. 3x36, after NUM_HEADINGS_PER_POSE 8->2) must map each source row onto the
// same-index destination row, truncating columns as needed -- never flatten across row
// boundaries. A flat fill would spill legacy row 0's own later columns into destination rows 1
// and 2, discarding legacy rows 1 and 2 entirely and silently corrupting any re-save.
TEST(test_StringToMatrix, narrowerDestinationPreservesRowCorrespondence)
{
    const int legacyRows = 3, legacyCols = 144;
    std::vector<float> legacy(legacyRows * legacyCols);
    for (int r = 0; r < legacyRows; r++)
        for (int c = 0; c < legacyCols; c++)
            legacy[r * legacyCols + c] = (float)(r * 1000 + c);   // distinguishable per-row values
    std::string str = MatrixToString(legacy.data(), legacyRows, legacyCols);

    const int newRows = 3, newCols = 36;
    std::vector<float> dest(newRows * newCols, -1.0f);
    StringToMatrix(str, dest.data(), newRows, newCols);

    for (int r = 0; r < newRows; r++)
        for (int c = 0; c < newCols; c++)
            EXPECT_FLOAT_EQ(dest[r * newCols + c], (float)(r * 1000 + c))
                << "row " << r << " col " << c;
}
