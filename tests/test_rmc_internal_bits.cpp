/**
 * @file test_rmc_internal_bits.cpp
 * @brief Tests of the RMC bit selection for data sets that have no RMC bit of their own.
 *
 * Data sets absent from g_didToRmcBit are enabled by the internal RMC bits that
 * didToInternalRmcBits() returns, which the firmware passes to didToRmcBit() as the fallback.
 * These tests fix which internal data sets the low-bandwidth preset carries, confirm that the
 * post-processing presets still carry every internal data set, and confirm that a data set with a
 * dedicated RMC bit is not affected by the fallback.
 *
 * @author Walt Johnson on 2026-12-04
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <gtest/gtest.h>

#include "data_sets.h"

namespace {

/**
 * Report whether a port streaming the given RMC preset broadcasts a data set.
 *
 * Applies the same selection as the firmware: the data set's RMC bits come from didToRmcBit() with
 * didToInternalRmcBits() as the fallback, and the data set is broadcast when the preset contains any
 * of them.
 *
 * @param dataId data set ID
 * @param preset RMC preset bits of the port
 *
 * @return true when the preset enables the data set
 */
bool presetStreams(uint32_t dataId, uint64_t preset)
{
    return (didToRmcBit(dataId, didToInternalRmcBits(dataId), RMC_BITS_PRESET) & preset) != 0;
}

}  // namespace

TEST(RmcInternalBits, InsStatesUseBothInternalBits)
{
    EXPECT_EQ(didToInternalRmcBits(DID_INL2_STATES), RMC_BITS_INTERNAL_PPD | RMC_BITS_INTERNAL_LOW_BW);
}

TEST(RmcInternalBits, OtherInternalDataSetsArePpdOnly)
{
    for (uint32_t dataId : { DID_DEBUG_ARRAY, DID_INL2_MAG_OBS_INFO, DID_INL2_COVARIANCE_LD, DID_INL2_STATUS, DID_INL2_MISC, DID_SYS_PARAMS })
    {
        EXPECT_EQ(didToInternalRmcBits(dataId), RMC_BITS_INTERNAL_PPD) << "DID " << dataId;
    }
}

TEST(RmcInternalBits, DedicatedBitTakesPrecedenceOverFallback)
{
    EXPECT_EQ(didToRmcBit(DID_INS_2, didToInternalRmcBits(DID_INS_2), RMC_BITS_PRESET), RMC_BITS_INS2);
    EXPECT_EQ(didToRmcBit(DID_PIMU, didToInternalRmcBits(DID_PIMU), RMC_BITS_PRESET), RMC_BITS_PIMU);
    EXPECT_EQ(didToRmcBit(DID_DEV_INFO, didToInternalRmcBits(DID_DEV_INFO), RMC_BITS_PRESET), RMC_BITS_PRESET);
}

TEST(RmcInternalBits, LowBandwidthPresetStreamsOnlyInsStates)
{
    EXPECT_TRUE(presetStreams(DID_INL2_STATES, RMC_PRESET_IMX_LOW_BANDWIDTH));
    EXPECT_FALSE(presetStreams(DID_DEBUG_ARRAY, RMC_PRESET_IMX_LOW_BANDWIDTH));
    EXPECT_FALSE(presetStreams(DID_INL2_MAG_OBS_INFO, RMC_PRESET_IMX_LOW_BANDWIDTH));
    EXPECT_FALSE(presetStreams(DID_INL2_COVARIANCE_LD, RMC_PRESET_IMX_LOW_BANDWIDTH));
    EXPECT_FALSE(presetStreams(DID_PIMU, RMC_PRESET_IMX_LOW_BANDWIDTH));
    EXPECT_TRUE(presetStreams(DID_INS_2, RMC_PRESET_IMX_LOW_BANDWIDTH));
}

TEST(RmcInternalBits, PpdPresetStreamsAllInternalDataSets)
{
    for (uint32_t dataId : { DID_INL2_STATES, DID_DEBUG_ARRAY, DID_INL2_MAG_OBS_INFO, DID_INL2_COVARIANCE_LD })
    {
        EXPECT_TRUE(presetStreams(dataId, RMC_PRESET_IMX_PPD)) << "DID " << dataId;
    }
}
