/**
 * @file test_cbor_registry_meta.cpp
 * @brief The generated host metadata (cbor_registry_meta.h): it covers every domain that has a schema, lines up with
 *        the domain's name table, and carries what a configuration editor shows.
 *
 * @author Kyle Mallory on 2026-12-22
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <gtest/gtest.h>
#include <string>

#include "cbor/cbor_registry_meta.h"

namespace {

/**
 * Finds a key's metadata by its dotted path within a domain.
 *
 * @param domain  root domain key
 * @param path    names separated by '.'
 * @return the metadata, or nullptr if the registry has no such key
 */
const cbor_field_meta_t* metaOf(uint16_t domain, const std::string& path)
{
    int index = CBOR_REGISTRY_NO_PARENT;
    for (size_t at = 0; at <= path.size(); )
    {
        size_t dot = path.find('.', at);
        std::string name = path.substr(at, dot == std::string::npos ? std::string::npos : dot - at);
        index = cbor_registry_field_index_by_name(domain, index, name.c_str());
        if (index < 0)
            return nullptr;
        at = (dot == std::string::npos) ? path.size() + 1 : dot + 1;
    }
    return &cbor_registry_domain_meta(domain)->fields[index];
}

}   // namespace

TEST(CborRegistryMeta, EveryDomainWithASchemaHasMetadata)
{
    for (uint32_t key = 0; key <= 0x7FFF; key++)
    {
        const cbor_schema_t* schema = cbor_registry_did_schema((uint16_t)key);
        const cbor_domain_meta_t* meta = cbor_registry_domain_meta((uint16_t)key);
        ASSERT_EQ(schema != nullptr, meta != nullptr) << key;
        if (!meta)
            continue;
        EXPECT_EQ(meta->schema, schema);
        EXPECT_EQ(cbor_registry_field_at((uint16_t)key, meta->fieldCount), nullptr);
        EXPECT_NE(cbor_registry_field_at((uint16_t)key, meta->fieldCount - 1), nullptr);
    }
}

TEST(CborRegistryMeta, AKeyCarriesItsDescriptionUnitsAndValueNames)
{
    const cbor_field_meta_t* period = metaOf(CBOR_DOMAIN_CONFIG_GNSS, "periodMs");
    ASSERT_NE(period, nullptr);
    EXPECT_STREQ(period->units, "ms");
    EXPECT_NE(period->doc, nullptr);
    EXPECT_NE(period->doc[0], '(');

    const cbor_field_meta_t* model = metaOf(CBOR_DOMAIN_CONFIG_INS, "dynamicModel");
    ASSERT_NE(model, nullptr);
    ASSERT_NE(model->values, nullptr);
    EXPECT_FALSE(model->values->bits);
    EXPECT_STREQ(model->values->values[DYNAMIC_MODEL_AIRBORNE_4G].name, "AIRBORNE_4G");

    // A pin's function values are that pin's own
    EXPECT_NE(metaOf(CBOR_DOMAIN_CONFIG_IO, "Pin.G9.function")->values, metaOf(CBOR_DOMAIN_CONFIG_IO, "Pin.G1G2.function")->values);
    EXPECT_TRUE(metaOf(CBOR_DOMAIN_CONFIG_GNSS, "Receiver.GNSS2.satSignals")->values->bits);
}

TEST(CborRegistryMeta, RestrictionAndComputedDefaultsAreFlagged)
{
    EXPECT_TRUE(cbor_registry_domain_meta(CBOR_DOMAIN_STATE)->flags & CBOR_FIELD_RESTRICTED);
    EXPECT_FALSE(cbor_registry_domain_meta(CBOR_DOMAIN_CONFIG_INS)->flags & CBOR_FIELD_RESTRICTED);
    EXPECT_TRUE(metaOf(CBOR_DOMAIN_CONFIG_SYSTEM, "debug")->flags & CBOR_FIELD_RESTRICTED);
    EXPECT_FALSE(metaOf(CBOR_DOMAIN_CONFIG_SYSTEM, "navPeriodMs")->flags & CBOR_FIELD_FIXED_DEFAULT);
    EXPECT_TRUE(metaOf(CBOR_DOMAIN_CONFIG_SYSTEM, "ledsEnabled")->flags & CBOR_FIELD_FIXED_DEFAULT);
    EXPECT_STREQ(metaOf(CBOR_DOMAIN_CONFIG_GNSS, "Rtk.basePosition")->controlledBy, "CONFIG_INS.nedOrigin");
}
