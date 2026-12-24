/**
 * @file test_registry_metadata.cpp
 * @brief Tests of the CBOR registry metadata behind the data mappings: what a configuration field shows, unit preferences,
 *        the units of YAML, JSON and argument text, and the generated defaults and limits.
 *
 * @author Kyle Mallory on 2026-12-23
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <cmath>
#include <cstring>
#include <string>

#include <gtest/gtest.h>

#include "DataJSON.h"
#include "ISDataMappings.h"
#include "cbor/did/flash_config.h"
#include "cbor/cbor_registry_members.h"

namespace
{

/**
 * @brief The metadata of one field.
 * @param did   data set ID
 * @param name  field name, which must exist
 * @return the field's metadata
 */
const data_info_t& field(uint32_t did, const std::string& name) { return cISDataMappings::NameToInfoMap(did)->at(name); }

/**
 * @brief The text of one field of a flash configuration, as a table or a "-flashCfg" reply shows it.
 * @param cfg    the configuration
 * @param name   field name
 * @param index  element of an array field
 * @return the formatted text
 */
std::string shown(const nvm_flash_cfg_t& cfg, const std::string& name, int index = 0)
{
    data_mapping_string_t text;
    cISDataMappings::DataToString(field(DID_FLASH_CONFIG, name), nullptr, reinterpret_cast<const uint8_t*>(&cfg), text, index);
    return text;
}

/**
 * @brief A flash configuration holding the registry defaults and a few angles and positions.
 * @return the configuration
 */
nvm_flash_cfg_t sampleConfig()
{
    nvm_flash_cfg_t cfg = {};
    cbor_config_defaults(&cfg);
    cfg.insRotation[2] = static_cast<float>(C_PI / 2.0);
    cfg.refLla[0] = 40.123456789012;
    cfg.refLla[1] = -111.987654321098;
    cfg.refLla[2] = 1423.25;
    return cfg;
}

/** Unit preferences are process-wide, so each test leaves them cleared. */
class RegistryMetadata : public ::testing::Test
{
   protected:
    /** @brief Removes any unit preference the test set. */
    void TearDown() override { cISDataMappings::ClearUnitPreferences(); }
};

}  // namespace

TEST_F(RegistryMetadata, EveryMemberThatHoldsKeysIsAMappedFieldDescribedAsItsKeysAre)
{
    for (uint32_t did : {(uint32_t)DID_FLASH_CONFIG, (uint32_t)DID_GPX_FLASH_CFG, (uint32_t)DID_CAN_CONFIG})
    {
        size_t count = 0;
        const cbor_member_t* members = cbor_registry_members(did, &count);
        ASSERT_GT(count, 0u) << "DID " << did;

        for (size_t i = 0; i < count; i++)
        {
            const cbor_field_meta_t* meta = members[i].text;
            if (!meta)
                meta = &cbor_registry_domain_meta(members[i].keys[0].domain)->fields[members[i].keys[0].field];
            ASSERT_NE(meta->doc, nullptr) << "DID " << did << ", offset " << members[i].offset;

            bool found = false;
            for (const auto& entry : *cISDataMappings::NameToInfoMap(did))
            {
                const data_info_t& info = entry.second;
                if (info.offset == members[i].offset && info.size == members[i].size)
                {
                    found = true;
                    EXPECT_NE(info.description.at(0).find(meta->elements && meta->elements->docCount ? meta->elements->docs[0] : meta->doc), std::string::npos) << info.name;
                }
            }
            EXPECT_TRUE(found) << "DID " << did << ", offset " << members[i].offset << ": " << meta->doc;
        }
    }
}

TEST_F(RegistryMetadata, AnglesShowInDegreesExceptWhereTheRegistryKeepsRadians)
{
    EXPECT_DOUBLE_EQ(field(DID_FLASH_CONFIG, "insRotation").conversion, C_RAD2DEG);
    EXPECT_EQ(field(DID_FLASH_CONFIG, "insRotation").units.at(0), "\xC2\xB0");
    EXPECT_DOUBLE_EQ(field(DID_FLASH_CONFIG, "wheelConfig.transform.e_b2w").conversion, 1.0);
    EXPECT_EQ(field(DID_FLASH_CONFIG, "wheelConfig.transform.e_b2w").units.at(0), "rad");
    EXPECT_EQ(field(DID_FLASH_CONFIG, "wheelConfig.transform.t_b2w_sigma").units.at(0), "m");
    EXPECT_EQ(shown(sampleConfig(), "gnssMinimumElevation"), "10.0");
}

TEST_F(RegistryMetadata, AUnitPreferenceOverridesAFieldsUnitsButNotALockedOne)
{
    ASSERT_TRUE(cISDataMappings::SetUnitPreference("rad"));
    EXPECT_DOUBLE_EQ(field(DID_FLASH_CONFIG, "insRotation").conversion, 1.0);
    EXPECT_EQ(field(DID_FLASH_CONFIG, "insRotation").units.at(2), "rad");
    EXPECT_EQ(shown(sampleConfig(), "gnssMinimumElevation"), "0.17453292");
    EXPECT_DOUBLE_EQ(field(DID_FLASH_CONFIG, "refLla").conversion, 1.0);
    EXPECT_EQ(field(DID_FLASH_CONFIG, "refLla").units.at(0), "\xC2\xB0");

    ASSERT_TRUE(cISDataMappings::SetUnitPreference("deg"));
    EXPECT_DOUBLE_EQ(field(DID_FLASH_CONFIG, "wheelConfig.transform.e_b2w").conversion, C_RAD2DEG);

    cISDataMappings::ClearUnitPreferences();
    EXPECT_DOUBLE_EQ(field(DID_FLASH_CONFIG, "wheelConfig.transform.e_b2w").conversion, 1.0);
    EXPECT_EQ(shown(sampleConfig(), "gnssMinimumElevation"), "10.0");
    EXPECT_FALSE(cISDataMappings::SetUnitPreference("furlong"));
}

TEST_F(RegistryMetadata, AYamlDocumentHoldsStoredValuesAndReadsBackTheSameUnderAnyPreference)
{
    const nvm_flash_cfg_t cfg = sampleConfig();
    YAML::Node yaml;
    ASSERT_TRUE(cISDataMappings::DataToYaml(DID_FLASH_CONFIG, reinterpret_cast<const uint8_t*>(&cfg), yaml));
    EXPECT_EQ(yaml["isUnits"].as<std::string>(), "wire");
    EXPECT_NEAR(yaml["DID_FLASH_CONFIG"]["insRotation"][2].as<double>(), C_PI / 2.0, 1e-6);

    ASSERT_TRUE(cISDataMappings::SetUnitPreference("rad"));
    nvm_flash_cfg_t read = {};
    ASSERT_TRUE(cISDataMappings::YamlToData(DID_FLASH_CONFIG, yaml, reinterpret_cast<uint8_t*>(&read)));
    ASSERT_TRUE(cISDataMappings::SetUnitPreference("deg"));
    EXPECT_EQ(memcmp(read.insRotation, cfg.insRotation, sizeof(cfg.insRotation)), 0);
    EXPECT_EQ(memcmp(read.refLla, cfg.refLla, sizeof(cfg.refLla)), 0) << "latitude and longitude keep every bit";
    EXPECT_EQ(memcmp(&read.gnssMinimumElevation, &cfg.gnssMinimumElevation, sizeof(float)), 0);
}

TEST_F(RegistryMetadata, AnUnmarkedYamlDocumentIsReadInDegreesUnderAnyPreference)
{
    const YAML::Node yaml = YAML::Load("{DID_FLASH_CONFIG: {insRotation: [0, 0, 90], gnssMinimumElevation: 10}}");
    ASSERT_TRUE(cISDataMappings::SetUnitPreference("rad"));

    nvm_flash_cfg_t cfg = {};
    ASSERT_TRUE(cISDataMappings::YamlToData(DID_FLASH_CONFIG, yaml, reinterpret_cast<uint8_t*>(&cfg)));
    EXPECT_NEAR(cfg.insRotation[2], C_PI / 2.0, 1e-6);
    EXPECT_NEAR(cfg.gnssMinimumElevation, 10.0 * C_DEG2RAD, 1e-7);

    sys_params_t params = {};
    const YAML::Node sys = YAML::Load("{DID_SYS_PARAMS: {sensorTruePeriod: 4000}}");
    ASSERT_TRUE(cISDataMappings::YamlToData(DID_SYS_PARAMS, sys, reinterpret_cast<uint8_t*>(&params)));
    EXPECT_NEAR(params.sensorTruePeriod, 0.004, 1e-12) << "data sets outside the registry keep their unmarked units too";
}

TEST_F(RegistryMetadata, AnUnknownUnitsMarkerIsRefused)
{
    const YAML::Node yaml = YAML::Load("{isUnits: degrees, DID_FLASH_CONFIG: {insRotation: [0, 0, 90]}}");
    nvm_flash_cfg_t cfg = {};
    EXPECT_FALSE(cISDataMappings::YamlToData(DID_FLASH_CONFIG, yaml, reinterpret_cast<uint8_t*>(&cfg)));
}

TEST_F(RegistryMetadata, ArgumentStringsStayInDisplayUnits)
{
    nvm_flash_cfg_t cfg = {};
    ASSERT_TRUE(cISDataMappings::StringToDidBuffer(DID_FLASH_CONFIG, "insRotation[2]=90", reinterpret_cast<uint8_t*>(&cfg)));
    EXPECT_NEAR(cfg.insRotation[2], C_PI / 2.0, 1e-6);
}

TEST_F(RegistryMetadata, AJsonRecordHoldsStoredValuesAndAnUnmarkedOneIsReadInDegrees)
{
    // The JSON record carries one value per field name, which for an array field is its element 1 (pitch here).
    nvm_flash_cfg_t cfg = sampleConfig();
    cfg.insRotation[1] = static_cast<float>(C_PI / 2.0);
    p_data_hdr_t hdr = {};
    hdr.id = DID_FLASH_CONFIG;
    hdr.size = sizeof(cfg);

    cDataJSON json;
    std::string record;
    ASSERT_TRUE(json.DataToStringJSON(hdr, reinterpret_cast<const uint8_t*>(&cfg), record));
    EXPECT_NE(record.find("\"isUnits\":\"wire\""), std::string::npos) << record;
    EXPECT_NE(record.find("\"insRotation\":1.5707964"), std::string::npos) << record;

    nvm_flash_cfg_t read = {};
    std::string marked = "{\"id\":" + std::to_string(DID_FLASH_CONFIG) + ",\"isUnits\":\"wire\",\"insRotation\":1.5707964}";
    ASSERT_TRUE(json.StringJSONToData(marked, hdr, reinterpret_cast<uint8_t*>(&read), sizeof(read)));
    EXPECT_FLOAT_EQ(read.insRotation[1], cfg.insRotation[1]);

    std::string unmarked = "{\"id\":" + std::to_string(DID_FLASH_CONFIG) + ",\"insRotation\":90}";
    read = {};
    ASSERT_TRUE(json.StringJSONToData(unmarked, hdr, reinterpret_cast<uint8_t*>(&read), sizeof(read)));
    EXPECT_NEAR(read.insRotation[1], C_PI / 2.0, 1e-6);
}

TEST_F(RegistryMetadata, TheRegistryDefaultsAreTheSdkDefaults)
{
    nvm_flash_cfg_t cfg = {};
    cbor_config_defaults(&cfg);
    EXPECT_EQ(cfg.gnssMinimumElevation, DEFAULT_GNSS_MIN_ELEVATION_ANGLE);
    EXPECT_EQ(cfg.dynamicModel, DEFAULT_DYNAMIC_MODEL);
    EXPECT_EQ(cfg.gnssSatSigConst, GNSS_SAT_SIG_CONST_DEFAULT);
    EXPECT_EQ(cfg.deadReckoningTimeout, DEFAULT_DEAD_RECKONING_TIMEOUT);
}

TEST_F(RegistryMetadata, TheFixedLimitsAcceptTheirEndsAndRejectBeyondThem)
{
    nvm_flash_cfg_t cfg = {};
    cbor_config_defaults(&cfg);
    EXPECT_TRUE(cbor_config_in_limits(&cfg));
    EXPECT_TRUE(cbor_config_in_device_limits(&cfg));

    cfg.gnssMinimumElevation = 90.0f * C_DEG2RAD_F;
    cfg.magDeclination = -C_TWOPI_F;
    EXPECT_TRUE(cbor_config_in_limits(&cfg));

    cfg.gnssMinimumElevation = 91.0f * C_DEG2RAD_F;
    EXPECT_FALSE(cbor_config_in_limits(&cfg));
    cfg.gnssMinimumElevation = NAN;
    EXPECT_FALSE(cbor_config_in_limits(&cfg));
    cfg.gnssMinimumElevation = 0.0f;

    cfg.startupGnssDtMs = 99;
    EXPECT_FALSE(cbor_config_in_device_limits(&cfg));
    cfg.startupGnssDtMs = 1000;
    cfg.startupNavDtMs = 501;
    EXPECT_FALSE(cbor_config_in_device_limits(&cfg));
}
