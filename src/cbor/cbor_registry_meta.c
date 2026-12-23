/**
 * @file cbor_registry_meta.c
 * @brief Descriptions, units, value names and flags of every domain key, with each domain's schemas and recorded
 *        defaults. Host only: firmware does not build it.
 *
 * Generated from the CBOR key registry by is-common scripts/cbor_registry.py -- do not edit.
 *
 * @author Kyle Mallory on 2026-12-22
 * @copyright Copyright (c) 2026 Inertial Sense, Inc.
 */

#include <stddef.h>
#include "cbor/cbor_registry_meta.h"

static const cbor_meta_value_t s_values_acc_dlpf[] = {
    { (int32_t)(SENSOR_CFG_ACC_DLPF_218HZ), "BW_218HZ" },
    { (int32_t)(SENSOR_CFG_ACC_DLPF_218HZb), "BW_218HZ_B" },
    { (int32_t)(SENSOR_CFG_ACC_DLPF_99HZ), "BW_99HZ" },
    { (int32_t)(SENSOR_CFG_ACC_DLPF_45HZ), "BW_45HZ" },
    { (int32_t)(SENSOR_CFG_ACC_DLPF_21HZ), "BW_21HZ" },
    { (int32_t)(SENSOR_CFG_ACC_DLPF_10HZ), "BW_10HZ" },
    { (int32_t)(SENSOR_CFG_ACC_DLPF_5HZ), "BW_5HZ" },
};
static const cbor_meta_values_t s_set_acc_dlpf = { "acc_dlpf", s_values_acc_dlpf, sizeof(s_values_acc_dlpf) / sizeof(s_values_acc_dlpf[0]), false };

static const cbor_meta_value_t s_values_acc_fs[] = {
    { (int32_t)(SENSOR_CFG_ACC_FS_2G), "RANGE_2G" },
    { (int32_t)(SENSOR_CFG_ACC_FS_4G), "RANGE_4G" },
    { (int32_t)(SENSOR_CFG_ACC_FS_8G), "RANGE_8G" },
    { (int32_t)(SENSOR_CFG_ACC_FS_16G), "RANGE_16G" },
    { (int32_t)(SENSOR_CFG_ACC_FS_32G), "RANGE_32G" },
    { (int32_t)(SENSOR_CFG_ACC_FS_MAX), "SENSOR_MAX" },
};
static const cbor_meta_values_t s_set_acc_fs = { "acc_fs", s_values_acc_fs, sizeof(s_values_acc_fs) / sizeof(s_values_acc_fs[0]), false };

static const cbor_meta_value_t s_values_acc_hg_fs[] = {
    { (int32_t)(SENSOR_CFG2_ACC_HG_FS_DISABLED), "DISABLED" },
    { (int32_t)(SENSOR_CFG2_ACC_HG_FS_32G), "RANGE_32G" },
    { (int32_t)(SENSOR_CFG2_ACC_HG_FS_64G), "RANGE_64G" },
    { (int32_t)(SENSOR_CFG2_ACC_HG_FS_128G), "RANGE_128G" },
    { (int32_t)(SENSOR_CFG2_ACC_HG_FS_256G), "RANGE_256G" },
    { (int32_t)(SENSOR_CFG2_ACC_HG_FS_MAX), "SENSOR_MAX" },
};
static const cbor_meta_values_t s_set_acc_hg_fs = { "acc_hg_fs", s_values_acc_hg_fs, sizeof(s_values_acc_hg_fs) / sizeof(s_values_acc_hg_fs[0]), false };

static const cbor_meta_value_t s_values_dynamic_model[] = {
    { (int32_t)(DYNAMIC_MODEL_PORTABLE), "PORTABLE" },
    { (int32_t)(DYNAMIC_MODEL_FIXED_POSITION), "FIXED_POSITION" },
    { (int32_t)(DYNAMIC_MODEL_STATIONARY), "STATIONARY" },
    { (int32_t)(DYNAMIC_MODEL_PEDESTRIAN), "PEDESTRIAN" },
    { (int32_t)(DYNAMIC_MODEL_GROUND_VEHICLE), "GROUND_VEHICLE" },
    { (int32_t)(DYNAMIC_MODEL_MARINE), "MARINE" },
    { (int32_t)(DYNAMIC_MODEL_AIRBORNE_1G), "AIRBORNE_1G" },
    { (int32_t)(DYNAMIC_MODEL_AIRBORNE_2G), "AIRBORNE_2G" },
    { (int32_t)(DYNAMIC_MODEL_AIRBORNE_4G), "AIRBORNE_4G" },
    { (int32_t)(DYNAMIC_MODEL_WRIST), "WRIST" },
    { (int32_t)(DYNAMIC_MODEL_INDOOR), "INDOOR" },
};
static const cbor_meta_values_t s_set_dynamic_model = { "dynamic_model", s_values_dynamic_model, sizeof(s_values_dynamic_model) / sizeof(s_values_dynamic_model[0]), false };

static const cbor_meta_value_t s_values_encoder_source[] = {
    { (int32_t)(0), "MODULE" },
    { (int32_t)(1), "EVALUATION_BOARD" },
};
static const cbor_meta_values_t s_set_encoder_source = { "encoder_source", s_values_encoder_source, sizeof(s_values_encoder_source) / sizeof(s_values_encoder_source[0]), false };

static const cbor_meta_value_t s_values_gnss1_pps[] = {
    { (int32_t)(IO_CFG_GNSS1_PPS_SOURCE_DISABLED), "DISABLED" },
    { (int32_t)(IO_CFG_GNSS1_PPS_SOURCE_G15), "G15" },
    { (int32_t)(IO_CFG_GNSS1_PPS_SOURCE_G2), "G2" },
    { (int32_t)(IO_CFG_GNSS1_PPS_SOURCE_G5), "G5" },
    { (int32_t)(IO_CFG_GNSS1_PPS_SOURCE_G12), "G12" },
    { (int32_t)(IO_CFG_GNSS1_PPS_SOURCE_G9), "G9" },
};
static const cbor_meta_values_t s_set_gnss1_pps = { "gnss1_pps", s_values_gnss1_pps, sizeof(s_values_gnss1_pps) / sizeof(s_values_gnss1_pps[0]), false };

static const cbor_meta_value_t s_values_gnss2_pps[] = {
    { (int32_t)(IO_CFG2_GNSS2_PPS_SOURCE_DISABLED), "DISABLED" },
    { (int32_t)(IO_CFG2_GNSS2_PPS_SOURCE_G8), "G8" },
    { (int32_t)(IO_CFG2_GNSS2_PPS_SOURCE_G11), "G11" },
    { (int32_t)(IO_CFG2_GNSS2_PPS_SOURCE_G13), "G13" },
};
static const cbor_meta_values_t s_set_gnss2_pps = { "gnss2_pps", s_values_gnss2_pps, sizeof(s_values_gnss2_pps) / sizeof(s_values_gnss2_pps[0]), false };

static const cbor_meta_value_t s_values_gnss_signals[] = {
    { (int32_t)(GNSS_SAT_SIG_CONST_GPS), "GPS" },
    { (int32_t)(GNSS_SAT_SIG_CONST_QZS), "QZS" },
    { (int32_t)(GNSS_SAT_SIG_CONST_GAL), "GAL" },
    { (int32_t)(GNSS_SAT_SIG_CONST_BDS), "BDS" },
    { (int32_t)(GNSS_SAT_SIG_CONST_GLO), "GLO" },
    { (int32_t)(GNSS_SAT_SIG_CONST_SBS), "SBS" },
    { (int32_t)(GNSS_SAT_SIG_CONST_IRN), "IRN" },
    { (int32_t)(GNSS_SAT_SIG_CONST_IME), "IME" },
};
static const cbor_meta_values_t s_set_gnss_signals = { "gnss_signals", s_values_gnss_signals, sizeof(s_values_gnss_signals) / sizeof(s_values_gnss_signals[0]), true };

static const cbor_meta_value_t s_values_gnss_source[] = {
    { (int32_t)(IO_CONFIG_GNSS_SOURCE_DISABLE), "DISABLE" },
    { (int32_t)(IO_CONFIG_GNSS_SOURCE_SER0), "SER0" },
    { (int32_t)(IO_CONFIG_GNSS_SOURCE_SER1), "SER1" },
    { (int32_t)(IO_CONFIG_GNSS_SOURCE_SER2), "SER2" },
};
static const cbor_meta_values_t s_set_gnss_source = { "gnss_source", s_values_gnss_source, sizeof(s_values_gnss_source) / sizeof(s_values_gnss_source[0]), false };

static const cbor_meta_value_t s_values_gnss_type[] = {
    { (int32_t)(IO_CONFIG_GNSS_TYPE_NONE), "NONE" },
    { (int32_t)(IO_CONFIG_GNSS_TYPE_UBLOX), "UBLOX" },
    { (int32_t)(IO_CONFIG_GNSS_TYPE_NMEA), "NMEA" },
    { (int32_t)(IO_CONFIG_GNSS_TYPE_GPX), "GPX" },
    { (int32_t)(IO_CONFIG_GNSS_TYPE_SEPTENTRIO), "SEPTENTRIO" },
    { (int32_t)(IO_CONFIG_GNSS_TYPE_ISB), "ISB" },
    { (int32_t)(IO_CONFIG_GNSS_TYPE_NOVATEL), "NOVATEL" },
};
static const cbor_meta_values_t s_set_gnss_type = { "gnss_type", s_values_gnss_type, sizeof(s_values_gnss_type) / sizeof(s_values_gnss_type[0]), false };

static const cbor_meta_value_t s_values_gsv_bands[] = {
    { (int32_t)(NMEA_GNGSV_FREQ_BAND1_BIT), "BAND1" },
    { (int32_t)(NMEA_GNGSV_FREQ_BAND2_BIT), "BAND2" },
    { (int32_t)(NMEA_GNGSV_FREQ_BAND3_BIT), "BAND3" },
    { (int32_t)(NMEA_GNGSV_FREQ_5_BIT), "BAND5" },
};
static const cbor_meta_values_t s_set_gsv_bands = { "gsv_bands", s_values_gsv_bands, sizeof(s_values_gsv_bands) / sizeof(s_values_gsv_bands[0]), true };

static const cbor_meta_value_t s_values_gyr_dlpf[] = {
    { (int32_t)(SENSOR_CFG_GYR_DLPF_250HZ), "BW_250HZ" },
    { (int32_t)(SENSOR_CFG_GYR_DLPF_184HZ), "BW_184HZ" },
    { (int32_t)(SENSOR_CFG_GYR_DLPF_92HZ), "BW_92HZ" },
    { (int32_t)(SENSOR_CFG_GYR_DLPF_41HZ), "BW_41HZ" },
    { (int32_t)(SENSOR_CFG_GYR_DLPF_20HZ), "BW_20HZ" },
    { (int32_t)(SENSOR_CFG_GYR_DLPF_10HZ), "BW_10HZ" },
    { (int32_t)(SENSOR_CFG_GYR_DLPF_5HZ), "BW_5HZ" },
};
static const cbor_meta_values_t s_set_gyr_dlpf = { "gyr_dlpf", s_values_gyr_dlpf, sizeof(s_values_gyr_dlpf) / sizeof(s_values_gyr_dlpf[0]), false };

static const cbor_meta_value_t s_values_gyr_fs[] = {
    { (int32_t)(SENSOR_CFG_GYR_FS_250), "DPS_250" },
    { (int32_t)(SENSOR_CFG_GYR_FS_500), "DPS_500" },
    { (int32_t)(SENSOR_CFG_GYR_FS_1000), "DPS_1000" },
    { (int32_t)(SENSOR_CFG_GYR_FS_2000), "DPS_2000" },
    { (int32_t)(SENSOR_CFG_GYR_FS_4000), "DPS_4000" },
    { (int32_t)(SENSOR_CFG_GYR_FS_MAX), "SENSOR_MAX" },
};
static const cbor_meta_values_t s_set_gyr_fs = { "gyr_fs", s_values_gyr_fs, sizeof(s_values_gyr_fs) / sizeof(s_values_gyr_fs[0]), false };

static const cbor_meta_value_t s_values_imu_odr[] = {
    { (int32_t)(IMU_ODR_DISABLED), "DISABLED" },
    { (int32_t)(IMU_ODR_2000HZ), "ODR_2000HZ" },
    { (int32_t)(IMU_ODR_1000HZ), "ODR_1000HZ" },
    { (int32_t)(IMU_ODR_500HZ), "ODR_500HZ" },
    { (int32_t)(IMU_ODR_250HZ), "ODR_250HZ" },
    { (int32_t)(IMU_ODR_125HZ), "ODR_125HZ" },
    { (int32_t)(IMU_ODR_62_5HZ), "ODR_62_5HZ" },
    { (int32_t)(IMU_ODR_31_25HZ), "ODR_31_25HZ" },
    { (int32_t)(IMU_ODR_15_625HZ), "ODR_15_625HZ" },
    { (int32_t)(IMU_ODR_4000HZ), "ODR_4000HZ" },
    { (int32_t)(IMU_ODR_8000HZ), "ODR_8000HZ" },
};
static const cbor_meta_values_t s_set_imu_odr = { "imu_odr", s_values_imu_odr, sizeof(s_values_imu_odr) / sizeof(s_values_imu_odr[0]), false };

static const cbor_meta_value_t s_values_io_g11[] = {
    { (int32_t)(IO_CFG2_G11_SWDIO), "SWDIO" },
    { (int32_t)(IO_CFG2_G11_STROBE_INPUT), "STROBE_INPUT" },
};
static const cbor_meta_values_t s_set_io_g11 = { "io_g11", s_values_io_g11, sizeof(s_values_io_g11) / sizeof(s_values_io_g11[0]), false };

static const cbor_meta_value_t s_values_io_g12[] = {
    { (int32_t)(IO_CFG2_G12_SWO), "SWO" },
    { (int32_t)(IO_CFG2_G12_XSCL), "XSCL" },
    { (int32_t)(IO_CFG2_G12_STROBE_INPUT), "STROBE_INPUT" },
};
static const cbor_meta_values_t s_set_io_g12 = { "io_g12", s_values_io_g12, sizeof(s_values_io_g12) / sizeof(s_values_io_g12[0]), false };

static const cbor_meta_value_t s_values_io_g13[] = {
    { (int32_t)(IO_CFG2_G13_DRDY), "DRDY" },
    { (int32_t)(IO_CFG2_G13_XSDA), "XSDA" },
    { (int32_t)(IO_CFG2_G13_STROBE_INPUT), "STROBE_INPUT" },
};
static const cbor_meta_values_t s_set_io_g13 = { "io_g13", s_values_io_g13, sizeof(s_values_io_g13) / sizeof(s_values_io_g13[0]), false };

static const cbor_meta_value_t s_values_io_g15[] = {
    { (int32_t)(0), "PPS_OR_OFF" },
    { (int32_t)(IO_CONFIG_G15_STROBE_INPUT >> 11), "STROBE_INPUT" },
};
static const cbor_meta_values_t s_set_io_g15 = { "io_g15", s_values_io_g15, sizeof(s_values_io_g15) / sizeof(s_values_io_g15[0]), false };

static const cbor_meta_value_t s_values_io_g1g2[] = {
    { (int32_t)(0), "OFF" },
    { (int32_t)(IO_CONFIG_G1G2_STROBE_INPUT_G2 >> 1), "STROBE_INPUT_G2" },
    { (int32_t)(IO_CONFIG_G1G2_CAN_BUS >> 1), "CAN_BUS" },
    { (int32_t)(IO_CONFIG_G1G2_COM2 >> 1), "COM2" },
    { (int32_t)(IO_CONFIG_G1G2_I2C >> 1), "I2C" },
};
static const cbor_meta_values_t s_set_io_g1g2 = { "io_g1g2", s_values_io_g1g2, sizeof(s_values_io_g1g2) / sizeof(s_values_io_g1g2[0]), false };

static const cbor_meta_value_t s_values_io_g5g8[] = {
    { (int32_t)(0), "OFF" },
    { (int32_t)(IO_CONFIG_G5G8_STROBE_INPUT_G5 >> 8), "G5G8_STROBE_INPUT_G5" },
    { (int32_t)(IO_CONFIG_G5G8_STROBE_INPUT_G8 >> 8), "G5G8_STROBE_INPUT_G8" },
    { (int32_t)(IO_CONFIG_G5G8_STROBE_INPUT_G5_G8 >> 8), "G5G8_STROBE_INPUT_G5_G8" },
    { (int32_t)(IO_CONFIG_G5G8_G6G7_SPI_ENABLE >> 8), "G5G8_G6G7_SPI_ENABLE" },
    { (int32_t)(IO_CONFIG_G5G8_QDEC_INPUT >> 8), "G5G8_QDEC_INPUT" },
};
static const cbor_meta_values_t s_set_io_g5g8 = { "io_g5g8", s_values_io_g5g8, sizeof(s_values_io_g5g8) / sizeof(s_values_io_g5g8[0]), false };

static const cbor_meta_value_t s_values_io_g6g7[] = {
    { (int32_t)(0), "OFF" },
    { (int32_t)(IO_CONFIG_G6G7_COM1 >> 6), "COM1" },
};
static const cbor_meta_values_t s_set_io_g6g7 = { "io_g6g7", s_values_io_g6g7, sizeof(s_values_io_g6g7) / sizeof(s_values_io_g6g7[0]), false };

static const cbor_meta_value_t s_values_io_g9[] = {
    { (int32_t)(0), "OFF" },
    { (int32_t)(IO_CONFIG_G9_STROBE_INPUT >> 4), "STROBE_INPUT" },
    { (int32_t)(IO_CONFIG_G9_STROBE_OUTPUT_NAV >> 4), "STROBE_OUTPUT_NAV" },
    { (int32_t)(IO_CONFIG_G9_SPI_DRDY >> 4), "SPI_DRDY" },
};
static const cbor_meta_values_t s_set_io_g9 = { "io_g9", s_values_io_g9, sizeof(s_values_io_g9) / sizeof(s_values_io_g9[0]), false };

static const cbor_meta_value_t s_values_mag_recal_mode[] = {
    { (int32_t)(MAG_CAL_STATE_MULTI_AXIS), "MULTI_AXIS" },
    { (int32_t)(MAG_CAL_STATE_SINGLE_AXIS), "SINGLE_AXIS" },
};
static const cbor_meta_values_t s_set_mag_recal_mode = { "mag_recal_mode", s_values_mag_recal_mode, sizeof(s_values_mag_recal_mode) / sizeof(s_values_mag_recal_mode[0]), false };

static const cbor_meta_value_t s_values_platform_type[] = {
    { (int32_t)(PLATFORM_CFG_TYPE_NONE), "NONE" },
    { (int32_t)(PLATFORM_CFG_TYPE_BRK_GPX), "BRK_GPX" },
    { (int32_t)(PLATFORM_CFG_TYPE_BRK_2_X20), "BRK_2_X20" },
    { (int32_t)(PLATFORM_CFG_TYPE_BRK_2_SG5), "BRK_2_SG5" },
    { (int32_t)(PLATFORM_CFG_TYPE_RUG4_X20), "RUG4_X20" },
    { (int32_t)(PLATFORM_CFG_TYPE_RUG4_SG5), "RUG4_SG5" },
    { (int32_t)(PLATFORM_CFG_TYPE_RUG4_GPX), "RUG4_GPX" },
    { (int32_t)(PLATFORM_CFG_TYPE_RUGn_G0), "RUGn_G0" },
    { (int32_t)(PLATFORM_CFG_TYPE_RUG3_G1), "RUG3_G1" },
    { (int32_t)(PLATFORM_CFG_TYPE_RUG3_G2), "RUG3_G2" },
    { (int32_t)(PLATFORM_CFG_TYPE_EVB2_G2), "EVB2_G2" },
    { (int32_t)(PLATFORM_CFG_TYPE_TBED3), "TBED3" },
    { (int32_t)(PLATFORM_CFG_TYPE_IG1_0_G2), "IG1_0_G2" },
    { (int32_t)(PLATFORM_CFG_TYPE_IG1_G1), "IG1_G1" },
    { (int32_t)(PLATFORM_CFG_TYPE_IG1_G2), "IG1_G2" },
    { (int32_t)(PLATFORM_CFG_TYPE_IG2), "IG2" },
    { (int32_t)(PLATFORM_CFG_TYPE_LAMBDA_G1), "LAMBDA_G1" },
    { (int32_t)(PLATFORM_CFG_TYPE_LAMBDA_G2), "LAMBDA_G2" },
    { (int32_t)(PLATFORM_CFG_TYPE_TBED2_G1_W_LAMBDA), "TBED2_G1_W_LAMBDA" },
    { (int32_t)(PLATFORM_CFG_TYPE_TBED2_G2_W_LAMBDA), "TBED2_G2_W_LAMBDA" },
    { (int32_t)(PLATFORM_CFG_TYPE_IG2_1), "IG2_1" },
    { (int32_t)(PLATFORM_CFG_TYPE_BRIDGE_BOARD), "BRIDGE_BOARD" },
};
static const cbor_meta_values_t s_set_platform_type = { "platform_type", s_values_platform_type, sizeof(s_values_platform_type) / sizeof(s_values_platform_type[0]), false };

static const cbor_meta_value_t s_values_receiver_id[] = {
    { 0, "GNSS1" },
    { 1, "GNSS2" },
};
static const cbor_meta_values_t s_set_receiver_id = { "receiver_id", s_values_receiver_id, sizeof(s_values_receiver_id) / sizeof(s_values_receiver_id[0]), false };

static const cbor_meta_value_t s_values_rover_mode[] = {
    { (int32_t)(RTK_CFG_BITS_ROVER_MODE_RTK_POSITIONING), "RTK_POSITIONING" },
    { (int32_t)(RTK_CFG_BITS_ROVER_MODE_RTK_COMPASSING), "RTK_COMPASSING" },
    { (int32_t)(RTK_CFG_BITS_ROVER_MODE_RTK_POSITIONING_DEPRECATED), "RTK_POSITIONING_DEPRECATED" },
    { (int32_t)(RTK_CFG_BITS_ROVER_MODE_RTK_COMPASSING_DEPRECATED), "RTK_COMPASSING_DEPRECATED" },
};
static const cbor_meta_values_t s_set_rover_mode = { "rover_mode", s_values_rover_mode, sizeof(s_values_rover_mode) / sizeof(s_values_rover_mode[0]), true };

static const cbor_meta_value_t s_values_sensor_rotation[] = {
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_0_0), "ROT_0_0_0" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_0_90), "ROT_0_0_90" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_0_180), "ROT_0_0_180" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_0_N90), "ROT_0_0_N90" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_90_0_0), "ROT_90_0_0" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_90_0_90), "ROT_90_0_90" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_90_0_180), "ROT_90_0_180" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_90_0_N90), "ROT_90_0_N90" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_180_0_0), "ROT_180_0_0" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_180_0_90), "ROT_180_0_90" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_180_0_180), "ROT_180_0_180" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_180_0_N90), "ROT_180_0_N90" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_N90_0_0), "ROT_N90_0_0" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_N90_0_90), "ROT_N90_0_90" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_N90_0_180), "ROT_N90_0_180" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_N90_0_N90), "ROT_N90_0_N90" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_90_0), "ROT_0_90_0" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_90_90), "ROT_0_90_90" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_90_180), "ROT_0_90_180" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_90_N90), "ROT_0_90_N90" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_N90_0), "ROT_0_N90_0" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_N90_90), "ROT_0_N90_90" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_N90_180), "ROT_0_N90_180" },
    { (int32_t)(SENSOR_CFG_SENSOR_ROTATION_0_N90_N90), "ROT_0_N90_N90" },
};
static const cbor_meta_values_t s_set_sensor_rotation = { "sensor_rotation", s_values_sensor_rotation, sizeof(s_values_sensor_rotation) / sizeof(s_values_sensor_rotation[0]), false };

static const cbor_field_meta_t s_fields_CONFIG_SYSTEM[CBOR_CONFIG_SYSTEM_NAME_COUNT] = {
    { "Navigation output period at startup.", "ms", NULL, NULL, 0 },   /* navPeriodMs */
    { "IMU output data rate at startup (eImuOdr). Raised if its period would exceed navPeriodMs; IMU_ODR_DISABLED stops IMU sampling.", NULL, &s_set_imu_odr, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* imuOdr */
    { "Drive the status LEDs.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* ledsEnabled */
    { "MCU brown-out reset threshold level.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* brownOutLevel */
    { "Run the built-in test (BIT) automatically at startup.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* bitOnStartup */
    { "The carrier board the module is on, which selects the GNSS and I/O defaults.", NULL, NULL, NULL, 0 },   /* platform */
    { "Carrier board type (PLATFORM_CFG_TYPE_*). Overrides the factory default; absent, the factory default applies.", NULL, &s_set_platform_type, NULL, 0 },   /* platform.type */
    { "Carrier-specific configuration preset.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* platform.preset */
    { "Raw I/O expander bits, used only when presets are disabled.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* platform.ioExpanderBits */
    { "Internal diagnostics settings.", NULL, NULL, NULL, CBOR_FIELD_RESTRICTED },   /* debug */
};

static const cbor_field_meta_t s_fields_CONFIG_INS[CBOR_CONFIG_INS_NAME_COUNT] = {
    { "Rotation about X, Y, Z from the sensor frame to the intermediate output frame, applied Z, Y, X.", "rad", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* rotation */
    { "X, Y, Z offset from the intermediate output frame to the INS output frame.", "m", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* offset */
    { "Latitude, longitude and height above the ellipsoid of the origin for north-east-down positions.", "deg, deg, m", NULL, NULL, 0 },   /* nedOrigin */
    { "INS dynamic platform model (eDynamicModel), which balances noise against responsiveness.", NULL, &s_set_dynamic_model, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* dynamicModel */
    { "Run the INS extended Kalman filter updates.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* ekfEnabled */
    { "Time without position, velocity or wheel aiding after which the INS drops from NAV to AHRS mode. 0 never times out.", "s", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* deadReckoningTimeoutS */
    { "Distance from the stored last position that triggers an update of STATE.lastPosition.", "m", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* lastPositionUpdateDistanceM */
    { "Use the reference IMU in the EKF instead of the onboard IMU.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* referenceImu */
    { "Treat the reference point as stationary while the strobe input is asserted.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* stationaryOnStrobe */
    { "Aiding sources fused in the INS. GNSS fusion is per receiver: CONFIG_GNSS Receiver fusionEnabled.", NULL, NULL, NULL, 0 },   /* fusion */
    { "Fuse the magnetometer.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* fusion.mag */
    { "Fuse the barometer.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* fusion.baro */
    { "Fuse the wheel encoders.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* fusion.wheel */
    { "Zero-velocity and zero-angular-rate updates.", NULL, NULL, NULL, 0 },   /* zeroVelocity */
    { "Euler rotation from the sensor frame to the intermediate zero-velocity frame, applied heading, pitch, roll.", "rad", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* zeroVelocity.rotation */
    { "X, Y, Z offset from the intermediate zero-velocity frame to the zero-velocity frame.", "m", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* zeroVelocity.offset */
    { "Apply zero-velocity updates (ZUPT) automatically.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* zeroVelocity.autoZupt */
    { "Apply zero-angular-rate updates (ZARU) automatically.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* zeroVelocity.autoZaru */
    { "IMU shock detection and rejection.", NULL, NULL, NULL, 0 },   /* shock */
    { "Detect IMU shocks and reject the IMU data during them.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* shock.enabled */
    { "Minimise attitude error after a shock that happens during rotation, at the cost of more error during the shock.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* shock.fastRecovery */
    { "Detection latency, the time the EKF rewinds so a shock does not influence its estimates.", "ms", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* shock.detectLatencyMs */
    { "Time after a shock ends before shock rejection is released.", "ms", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* shock.rejectLatchMs */
    { "Minimum acceleration difference between IMUs that starts a shock.", "m/s^2", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* shock.deltaAccHigh */
    { "Maximum acceleration difference between IMUs, within the latch time, that ends a shock.", "m/s^2", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* shock.deltaAccLow */
    { "Minimum angular rate difference between IMUs that starts a shock.", "deg/s", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* shock.deltaGyroHigh */
    { "Maximum angular rate difference between IMUs, within the latch time, that ends a shock.", "deg/s", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* shock.deltaGyroLow */
    { "Multiple-IMU fault detection.", NULL, NULL, NULL, 0 },   /* faultDetect */
    { "Detect gyro faults across IMUs. Required by the other gyro fault detection modes.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* faultDetect.gyr */
    { "Detect accelerometer faults across IMUs. Required by the other accelerometer fault detection modes.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* faultDetect.acc */
    { "Gyro fault rejection threshold, low.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* faultDetect.gyroRejectThreshLow */
    { "Gyro fault rejection threshold, high.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* faultDetect.gyroRejectThreshHigh */
    { "Complementary filter gains. 0 disables the correction.", NULL, NULL, NULL, 0 },   /* complementaryFilter */
    { "Gyro bias estimation gain.", NULL, NULL, NULL, 0 },   /* complementaryFilter.bKpqr */
    { "Accelerometer bias estimation gain.", NULL, NULL, NULL, 0 },   /* complementaryFilter.bKuvw */
    { "Attitude level observer gain (accelerometer).", NULL, NULL, NULL, 0 },   /* complementaryFilter.oKat1 */
    { "Attitude heading observer gain (magnetometer).", NULL, NULL, NULL, 0 },   /* complementaryFilter.oKat2 */
    { "Velocity observer alpha gain (GNSS).", NULL, NULL, NULL, 0 },   /* complementaryFilter.oKuvw */
    { "Position observer alpha gain (GNSS).", NULL, NULL, NULL, 0 },   /* complementaryFilter.oKlla */
};

static const cbor_field_meta_t s_fields_CONFIG_MAG[CBOR_CONFIG_MAG_NAME_COUNT] = {
    { "Calibrate the magnetometer slowly in the background, in the EKF.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* continuousCal */
    { "Recalibrate the magnetometer automatically.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* autoRecal */
    { "Magnetometer recalibration mode (eMagCalState): 1 = multi-axis, 2 = single-axis. The mag calibration command also sets it.", NULL, &s_set_mag_recal_mode, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* recalMode */
    { "Magnetic interference detection sensitivity. Typically 2 to 10; 1000 disables interference detection.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* interferenceThreshold */
    { "Calibration quality sensitivity. Typically 10 to 20; 1000 disables the check, so the calibration is always treated as good.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* calQualityThreshold */
    { "Magnetic declination, the heading offset of magnetic north from true north.", NULL, NULL, NULL, 0 },   /* declination */
    { "Declination.", "rad", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* declination.valueRad */
    { "Estimate the declination in the EKF.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* declination.estimate */
    { "Set the declination from the World Magnetic Model.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* declination.useWmm */
};

static const cbor_field_meta_t s_fields_CONFIG_GROUND_VEHICLE[CBOR_CONFIG_GROUND_VEHICLE_NAME_COUNT] = {
    { "The transform from the IMU (body) frame to the wheel frame, at the centre of the non-steering axle.", NULL, NULL, NULL, 0 },   /* transform */
    { "Euler angles of the rotation from the body frame to the wheel frame.", "rad", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* transform.rotation */
    { "Standard deviation of the rotation.", "rad", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* transform.rotationSigma */
    { "Translation from the body frame to the wheel frame origin, in the body frame.", "m", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* transform.translation */
    { "Standard deviation of the translation.", "m", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* transform.translationSigma */
    { "Distance between the left and right wheels.", "m", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* trackWidthM */
    { "Wheel radius estimate.", "m", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* radiusM */
    { "Enable wheel-based velocity control.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* controlEnabled */
    { "The wheel encoders.", NULL, NULL, NULL, 0 },   /* encoder */
    { "Enable the wheel encoders. Their fusion in the INS is CONFIG_INS.fusion.wheel.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* encoder.enabled */
    { "Where the wheel encoder hardware is connected: 0 = the module, 1 = the evaluation board.", NULL, &s_set_encoder_source, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* encoder.source */
    { "Reverse the reported direction of the left wheel.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* encoder.reverseLeft */
    { "Reverse the reported direction of the right wheel.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* encoder.reverseRight */
};

static const cbor_field_meta_t s_fields_CONFIG_PORTS[CBOR_CONFIG_PORTS_NAME_COUNT] = {
    { "Settings common to every port. A port's own value, in Port, overrides them.", NULL, NULL, NULL, 0 },   /* Ports */
    { "Baud rate.", "bps", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Ports.baudRate */
    { "NMEA GSV frequency bands reported per constellation, indexed by eSatSvGnssId (NMEA_GNGSV_FREQ_*_BIT).", NULL, &s_set_gsv_bands, NULL, 0 },   /* Ports.gsvBands */
    { "Settings per port, keyed by port_id.", NULL, NULL, NULL, 0 },   /* Port */
    { NULL, NULL, NULL, NULL, 0 },   /* Port.SER0 */
    { "Baud rate.", "bps", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Port.SER0.baudRate */
    { "NMEA GSV frequency bands reported per constellation, indexed by eSatSvGnssId (NMEA_GNGSV_FREQ_*_BIT).", NULL, &s_set_gsv_bands, NULL, 0 },   /* Port.SER0.gsvBands */
    { NULL, NULL, NULL, NULL, 0 },   /* Port.SER1 */
    { "Baud rate.", "bps", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Port.SER1.baudRate */
    { "NMEA GSV frequency bands reported per constellation, indexed by eSatSvGnssId (NMEA_GNGSV_FREQ_*_BIT).", NULL, &s_set_gsv_bands, NULL, 0 },   /* Port.SER1.gsvBands */
    { NULL, NULL, NULL, NULL, 0 },   /* Port.SER2 */
    { "Baud rate.", "bps", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Port.SER2.baudRate */
    { "NMEA GSV frequency bands reported per constellation, indexed by eSatSvGnssId (NMEA_GNGSV_FREQ_*_BIT).", NULL, &s_set_gsv_bands, NULL, 0 },   /* Port.SER2.gsvBands */
    { NULL, NULL, NULL, NULL, 0 },   /* Port.USB */
    { "Baud rate.", "bps", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Port.USB.baudRate */
    { "NMEA GSV frequency bands reported per constellation, indexed by eSatSvGnssId (NMEA_GNGSV_FREQ_*_BIT).", NULL, &s_set_gsv_bands, NULL, 0 },   /* Port.USB.gsvBands */
    { NULL, NULL, NULL, NULL, 0 },   /* Port.SPI */
    { "Baud rate.", "bps", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Port.SPI.baudRate */
    { "NMEA GSV frequency bands reported per constellation, indexed by eSatSvGnssId (NMEA_GNGSV_FREQ_*_BIT).", NULL, &s_set_gsv_bands, NULL, 0 },   /* Port.SPI.gsvBands */
};

static const cbor_field_meta_t s_fields_CONFIG_SENSORS[CBOR_CONFIG_SENSORS_NAME_COUNT] = {
    { "Mounting rotation of the IMUs and magnetometer (SENSOR_CFG_SENSOR_ROTATION_*).", NULL, &s_set_sensor_rotation, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* rotation */
    { "Settings common to every IMU. An IMU's own value, in Imu, overrides them.", NULL, NULL, NULL, 0 },   /* Imus */
    { "Sample the IMU and use it.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imus.enabled */
    { "Gyro channels, keyed by imu_channel.", NULL, NULL, NULL, 0 },   /* Imus.Gyr */
    { NULL, NULL, NULL, NULL, 0 },   /* Imus.Gyr.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imus.Gyr.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imus.Gyr.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imus.Gyr.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imus.Gyr.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imus.Gyr.HIGH_G.dlpf */
    { "Accelerometer channels, keyed by imu_channel: the primary channel, and the high-g channel used above the primary range.", NULL, NULL, NULL, 0 },   /* Imus.Acc */
    { NULL, NULL, NULL, NULL, 0 },   /* Imus.Acc.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_fs, NULL, 0 },   /* Imus.Acc.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imus.Acc.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imus.Acc.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_hg_fs, NULL, 0 },   /* Imus.Acc.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imus.Acc.HIGH_G.dlpf */
    { "Settings per IMU, keyed by imu_slot.", NULL, NULL, NULL, 0 },   /* Imu */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU1 */
    { "Sample the IMU and use it.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU1.enabled */
    { "Gyro channels, keyed by imu_channel.", NULL, NULL, NULL, 0 },   /* Imu.IMU1.Gyr */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU1.Gyr.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imu.IMU1.Gyr.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU1.Gyr.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU1.Gyr.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imu.IMU1.Gyr.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU1.Gyr.HIGH_G.dlpf */
    { "Accelerometer channels, keyed by imu_channel: the primary channel, and the high-g channel used above the primary range.", NULL, NULL, NULL, 0 },   /* Imu.IMU1.Acc */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU1.Acc.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_fs, NULL, 0 },   /* Imu.IMU1.Acc.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU1.Acc.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU1.Acc.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_hg_fs, NULL, 0 },   /* Imu.IMU1.Acc.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU1.Acc.HIGH_G.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU2 */
    { "Sample the IMU and use it.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU2.enabled */
    { "Gyro channels, keyed by imu_channel.", NULL, NULL, NULL, 0 },   /* Imu.IMU2.Gyr */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU2.Gyr.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imu.IMU2.Gyr.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU2.Gyr.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU2.Gyr.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imu.IMU2.Gyr.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU2.Gyr.HIGH_G.dlpf */
    { "Accelerometer channels, keyed by imu_channel: the primary channel, and the high-g channel used above the primary range.", NULL, NULL, NULL, 0 },   /* Imu.IMU2.Acc */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU2.Acc.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_fs, NULL, 0 },   /* Imu.IMU2.Acc.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU2.Acc.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU2.Acc.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_hg_fs, NULL, 0 },   /* Imu.IMU2.Acc.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU2.Acc.HIGH_G.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU3 */
    { "Sample the IMU and use it.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU3.enabled */
    { "Gyro channels, keyed by imu_channel.", NULL, NULL, NULL, 0 },   /* Imu.IMU3.Gyr */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU3.Gyr.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imu.IMU3.Gyr.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU3.Gyr.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU3.Gyr.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imu.IMU3.Gyr.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU3.Gyr.HIGH_G.dlpf */
    { "Accelerometer channels, keyed by imu_channel: the primary channel, and the high-g channel used above the primary range.", NULL, NULL, NULL, 0 },   /* Imu.IMU3.Acc */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU3.Acc.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_fs, NULL, 0 },   /* Imu.IMU3.Acc.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU3.Acc.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU3.Acc.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_hg_fs, NULL, 0 },   /* Imu.IMU3.Acc.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU3.Acc.HIGH_G.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU4 */
    { "Sample the IMU and use it.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU4.enabled */
    { "Gyro channels, keyed by imu_channel.", NULL, NULL, NULL, 0 },   /* Imu.IMU4.Gyr */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU4.Gyr.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imu.IMU4.Gyr.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU4.Gyr.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU4.Gyr.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imu.IMU4.Gyr.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU4.Gyr.HIGH_G.dlpf */
    { "Accelerometer channels, keyed by imu_channel: the primary channel, and the high-g channel used above the primary range.", NULL, NULL, NULL, 0 },   /* Imu.IMU4.Acc */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU4.Acc.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_fs, NULL, 0 },   /* Imu.IMU4.Acc.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU4.Acc.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU4.Acc.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_hg_fs, NULL, 0 },   /* Imu.IMU4.Acc.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU4.Acc.HIGH_G.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU5 */
    { "Sample the IMU and use it.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU5.enabled */
    { "Gyro channels, keyed by imu_channel.", NULL, NULL, NULL, 0 },   /* Imu.IMU5.Gyr */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU5.Gyr.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imu.IMU5.Gyr.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU5.Gyr.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU5.Gyr.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_gyr_fs, NULL, 0 },   /* Imu.IMU5.Gyr.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_gyr_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU5.Gyr.HIGH_G.dlpf */
    { "Accelerometer channels, keyed by imu_channel: the primary channel, and the high-g channel used above the primary range.", NULL, NULL, NULL, 0 },   /* Imu.IMU5.Acc */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU5.Acc.PRIMARY */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_fs, NULL, 0 },   /* Imu.IMU5.Acc.PRIMARY.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU5.Acc.PRIMARY.dlpf */
    { NULL, NULL, NULL, NULL, 0 },   /* Imu.IMU5.Acc.HIGH_G */
    { "Full-scale range code: SENSOR_CFG_GYR_FS_* for a gyro, SENSOR_CFG_ACC_FS_* or SENSOR_CFG2_ACC_HG_FS_* for an accelerometer.", NULL, &s_set_acc_hg_fs, NULL, 0 },   /* Imu.IMU5.Acc.HIGH_G.fullScale */
    { "Digital low-pass filter bandwidth code (SENSOR_CFG_*_DLPF_*).", NULL, &s_set_acc_dlpf, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Imu.IMU5.Acc.HIGH_G.dlpf */
    { "Settings common to every magnetometer.", NULL, NULL, NULL, 0 },   /* Mags */
    { "Sample the sensor.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Mags.enabled */
    { "Settings per magnetometer, keyed by mag_id.", NULL, NULL, NULL, 0 },   /* Mag */
    { NULL, NULL, NULL, NULL, 0 },   /* Mag.MAG1 */
    { "Sample the sensor.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Mag.MAG1.enabled */
    { "Settings common to every barometer.", NULL, NULL, NULL, 0 },   /* Baros */
    { "Sample the sensor.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Baros.enabled */
    { "Settings per barometer, keyed by baro_id.", NULL, NULL, NULL, 0 },   /* Baro */
    { NULL, NULL, NULL, NULL, 0 },   /* Baro.BARO1 */
    { "Sample the sensor.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Baro.BARO1.enabled */
};

static const cbor_field_meta_t s_fields_CONFIG_IO[CBOR_CONFIG_IO_NAME_COUNT] = {
    { "Strobe input and output trigger on the rising edge. False triggers on the falling edge.", NULL, NULL, NULL, 0 },   /* strobeActiveHigh */
    { "Pin functions, keyed by pin_id. A pair of pins that is configured together has one entry.", NULL, NULL, NULL, 0 },   /* Pin */
    { NULL, NULL, NULL, NULL, 0 },   /* Pin.G1G2 */
    { "What the pin, or pin pair, is used for. The values are the pin's own IO_CONFIG_* (or IO_CFG2_*) field values, unshifted.", NULL, &s_set_io_g1g2, NULL, 0 },   /* Pin.G1G2.function */
    { NULL, NULL, NULL, NULL, 0 },   /* Pin.G5G8 */
    { "What the pin, or pin pair, is used for. The values are the pin's own IO_CONFIG_* (or IO_CFG2_*) field values, unshifted.", NULL, &s_set_io_g5g8, NULL, 0 },   /* Pin.G5G8.function */
    { NULL, NULL, NULL, NULL, 0 },   /* Pin.G6G7 */
    { "What the pin, or pin pair, is used for. The values are the pin's own IO_CONFIG_* (or IO_CFG2_*) field values, unshifted.", NULL, &s_set_io_g6g7, NULL, 0 },   /* Pin.G6G7.function */
    { NULL, NULL, NULL, NULL, 0 },   /* Pin.G9 */
    { "What the pin, or pin pair, is used for. The values are the pin's own IO_CONFIG_* (or IO_CFG2_*) field values, unshifted.", NULL, &s_set_io_g9, NULL, 0 },   /* Pin.G9.function */
    { NULL, NULL, NULL, NULL, 0 },   /* Pin.G11 */
    { "What the pin, or pin pair, is used for. The values are the pin's own IO_CONFIG_* (or IO_CFG2_*) field values, unshifted.", NULL, &s_set_io_g11, NULL, 0 },   /* Pin.G11.function */
    { NULL, NULL, NULL, NULL, 0 },   /* Pin.G12 */
    { "What the pin, or pin pair, is used for. The values are the pin's own IO_CONFIG_* (or IO_CFG2_*) field values, unshifted.", NULL, &s_set_io_g12, NULL, 0 },   /* Pin.G12.function */
    { NULL, NULL, NULL, NULL, 0 },   /* Pin.G13 */
    { "What the pin, or pin pair, is used for. The values are the pin's own IO_CONFIG_* (or IO_CFG2_*) field values, unshifted.", NULL, &s_set_io_g13, NULL, 0 },   /* Pin.G13.function */
    { NULL, NULL, NULL, NULL, 0 },   /* Pin.G15 */
    { "What the pin, or pin pair, is used for. The values are the pin's own IO_CONFIG_* (or IO_CFG2_*) field values, unshifted.", NULL, &s_set_io_g15, NULL, 0 },   /* Pin.G15.function */
};

static const cbor_field_meta_t s_fields_CONFIG_GNSS[CBOR_CONFIG_GNSS_NAME_COUNT] = {
    { "GNSS measurement period at startup. 200 ms minimum.", "ms", NULL, "CONFIG_GNSS.periodMs", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* periodMs */
    { "The receiver (receiver_id) used as the NMEA data source.", NULL, &s_set_receiver_id, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* primaryReceiver */
    { "Synchronisation to GPS time.", NULL, NULL, NULL, 0 },   /* timeSync */
    { "Time between GPS time synchronisation pulses. Takes effect after a reset.", "ms", NULL, "CONFIG_GNSS.timeSync.periodMs", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* timeSync.periodMs */
    { "Delay added to GPS time, for example to account for antenna cable delay.", "s", NULL, "CONFIG_GNSS.timeSync.userDelayS", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* timeSync.userDelayS */
    { "The GNSS1 and GNSS2 PPS (timepulse) outputs are enabled. When disabled, each PPS pin stays at its idle level and GNSS solutions and serial output are unchanged. A change reinitializes the receivers.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* timeSync.ppsOutputEnabled */
    { "External aiding observations the device outputs.", NULL, NULL, NULL, 0 },   /* externalAiding */
    { "Timestamp external aiding position and velocity with a fixed latency instead of GNSS time of week, for a consumer that has no GNSS time.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* externalAiding.fixedLatency */
    { "Settings common to every receiver. A receiver's own value, in Receiver, overrides them.", NULL, NULL, NULL, 0 },   /* Receivers */
    { "Receiver type (IO_CONFIG_GNSS_TYPE_*): none, u-blox, NMEA, GPX, Septentrio or host pass-through.", NULL, &s_set_gnss_type, NULL, 0 },   /* Receivers.type */
    { "Port the receiver is connected on (IO_CONFIG_GNSS_SOURCE_*): disabled, or serial port 0, 1 or 2.", NULL, &s_set_gnss_source, NULL, 0 },   /* Receivers.port */
    { "Pin the receiver's PPS (time pulse) arrives on.", NULL, NULL, NULL, 0 },   /* Receivers.ppsPin */
    { "Configure the receiver at startup. When false the receiver is used as it is already configured.", NULL, NULL, NULL, 0 },   /* Receivers.configure */
    { "Use the receiver's measurements in the INS solution.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receivers.fusionEnabled */
    { "Satellite constellations and signals used in the solution (eGnssSatSigConst bits).", NULL, &s_set_gnss_signals, "CONFIG_GNSS.Receivers.satSignals", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Receivers.satSignals */
    { "Minimum elevation above the horizon of a satellite used in the solution.", "rad", NULL, "CONFIG_GNSS.Receivers.minElevation", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Receivers.minElevation */
    { "Absolute minimum carrier-to-noise density of a signal used in the RTK solution and in the receiver's own solution (not NovAtel). 0 leaves the receiver's own limit.", "dBHz", NULL, "CONFIG_GNSS.Receivers.cn0Min", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Receivers.cn0Min */
    { "A signal more than this far below the strongest signal's carrier-to-noise density is not used in the RTK solution. 0 disables the dynamic threshold.", "dBHz", NULL, "CONFIG_GNSS.Receivers.cn0DynOffset", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Receivers.cn0DynOffset */
    { "The receiver's dynamic platform model (eDynamicModel).", NULL, &s_set_dynamic_model, "CONFIG_INS.dynamicModel", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Receivers.dynamicModel */
    { "Settings per receiver, keyed by receiver_id.", NULL, NULL, NULL, 0 },   /* Receiver */
    { NULL, NULL, NULL, NULL, 0 },   /* Receiver.GNSS1 */
    { "Receiver type (IO_CONFIG_GNSS_TYPE_*): none, u-blox, NMEA, GPX, Septentrio or host pass-through.", NULL, &s_set_gnss_type, NULL, 0 },   /* Receiver.GNSS1.type */
    { "Port the receiver is connected on (IO_CONFIG_GNSS_SOURCE_*): disabled, or serial port 0, 1 or 2.", NULL, &s_set_gnss_source, NULL, 0 },   /* Receiver.GNSS1.port */
    { "Pin the receiver's PPS (time pulse) arrives on.", NULL, &s_set_gnss1_pps, NULL, 0 },   /* Receiver.GNSS1.ppsPin */
    { "Configure the receiver at startup. When false the receiver is used as it is already configured.", NULL, NULL, NULL, 0 },   /* Receiver.GNSS1.configure */
    { "Use the receiver's measurements in the INS solution.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS1.fusionEnabled */
    { "Satellite constellations and signals used in the solution (eGnssSatSigConst bits).", NULL, &s_set_gnss_signals, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS1.satSignals */
    { "Minimum elevation above the horizon of a satellite used in the solution.", "rad", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS1.minElevation */
    { "Absolute minimum carrier-to-noise density of a signal used in the RTK solution and in the receiver's own solution (not NovAtel). 0 leaves the receiver's own limit.", "dBHz", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS1.cn0Min */
    { "A signal more than this far below the strongest signal's carrier-to-noise density is not used in the RTK solution. 0 disables the dynamic threshold.", "dBHz", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS1.cn0DynOffset */
    { "The receiver's dynamic platform model (eDynamicModel).", NULL, &s_set_dynamic_model, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS1.dynamicModel */
    { NULL, NULL, NULL, NULL, 0 },   /* Receiver.GNSS2 */
    { "Receiver type (IO_CONFIG_GNSS_TYPE_*): none, u-blox, NMEA, GPX, Septentrio or host pass-through.", NULL, &s_set_gnss_type, NULL, 0 },   /* Receiver.GNSS2.type */
    { "Port the receiver is connected on (IO_CONFIG_GNSS_SOURCE_*): disabled, or serial port 0, 1 or 2.", NULL, &s_set_gnss_source, NULL, 0 },   /* Receiver.GNSS2.port */
    { "Pin the receiver's PPS (time pulse) arrives on.", NULL, &s_set_gnss2_pps, NULL, 0 },   /* Receiver.GNSS2.ppsPin */
    { "Configure the receiver at startup. When false the receiver is used as it is already configured.", NULL, NULL, NULL, 0 },   /* Receiver.GNSS2.configure */
    { "Use the receiver's measurements in the INS solution.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS2.fusionEnabled */
    { "Satellite constellations and signals used in the solution (eGnssSatSigConst bits).", NULL, &s_set_gnss_signals, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS2.satSignals */
    { "Minimum elevation above the horizon of a satellite used in the solution.", "rad", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS2.minElevation */
    { "Absolute minimum carrier-to-noise density of a signal used in the RTK solution and in the receiver's own solution (not NovAtel). 0 leaves the receiver's own limit.", "dBHz", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS2.cn0Min */
    { "A signal more than this far below the strongest signal's carrier-to-noise density is not used in the RTK solution. 0 disables the dynamic threshold.", "dBHz", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS2.cn0DynOffset */
    { "The receiver's dynamic platform model (eDynamicModel).", NULL, &s_set_dynamic_model, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Receiver.GNSS2.dynamicModel */
    { "Settings common to every antenna. An antenna's own value, in Antenna, overrides them.", NULL, NULL, NULL, 0 },   /* Antennas */
    { "The receiver (receiver_id) the antenna feeds.", NULL, &s_set_receiver_id, NULL, 0 },   /* Antennas.receiver */
    { "X, Y, Z offset from the sensor frame origin to the antenna, in the sensor frame.", "m", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Antennas.offset */
    { "Estimate the rover antenna offset in RTK compassing mode.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Antennas.offsetEstimation */
    { "Power the active antenna (VCC_RF).", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Antennas.powerEnabled */
    { "Settings per antenna, keyed by antenna_id.", NULL, NULL, NULL, 0 },   /* Antenna */
    { NULL, NULL, NULL, NULL, 0 },   /* Antenna.ANT1 */
    { "The receiver (receiver_id) the antenna feeds.", NULL, &s_set_receiver_id, NULL, 0 },   /* Antenna.ANT1.receiver */
    { "X, Y, Z offset from the sensor frame origin to the antenna, in the sensor frame.", "m", NULL, "CONFIG_GNSS.Antenna.ANT1.offset", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Antenna.ANT1.offset */
    { "Estimate the rover antenna offset in RTK compassing mode.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Antenna.ANT1.offsetEstimation */
    { "Power the active antenna (VCC_RF).", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Antenna.ANT1.powerEnabled */
    { NULL, NULL, NULL, NULL, 0 },   /* Antenna.ANT2 */
    { "The receiver (receiver_id) the antenna feeds.", NULL, &s_set_receiver_id, NULL, 0 },   /* Antenna.ANT2.receiver */
    { "X, Y, Z offset from the sensor frame origin to the antenna, in the sensor frame.", "m", NULL, "CONFIG_GNSS.Antenna.ANT2.offset", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Antenna.ANT2.offset */
    { "Estimate the rover antenna offset in RTK compassing mode.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Antenna.ANT2.offsetEstimation */
    { "Power the active antenna (VCC_RF).", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Antenna.ANT2.powerEnabled */
    { "RTK rover and base settings.", NULL, NULL, NULL, 0 },   /* Rtk */
    { "RTK rover mode (RTK_CFG_BITS_ROVER_MODE_* bits): positioning, dual-receiver compassing, or both.", NULL, &s_set_rover_mode, "CONFIG_GNSS.Rtk.mode", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.mode */
    { "Latitude, longitude and height above the ellipsoid of the RTK base, set directly or by survey-in.", "deg, deg, m", NULL, "CONFIG_INS.nedOrigin", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.basePosition */
    { "The base is moving. Reserved: not implemented, and must be false.", NULL, NULL, "CONFIG_GNSS.Rtk.basePositionMoving", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.basePositionMoving */
    { "The base is the same hardware as this rover, which lets the solution reach a fix faster.", NULL, NULL, "CONFIG_GNSS.Rtk.baseIdenticalToRover", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.baseIdenticalToRover */
    { "Forward every message between the receiver and the serial port. Disable for base use, to forward only raw measurements and use basePosition.", NULL, NULL, "CONFIG_GNSS.Rtk.passThrough", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.passThrough */
    { "Detect and mitigate multipath in the RTK solution.", NULL, NULL, "CONFIG_GNSS.Rtk.multipathMitigation", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.multipathMitigation */
    { "As an RTK base, the ports each correction stream (base_stream: receiver and format) is sent on.", NULL, NULL, NULL, 0 },   /* Rtk.BaseOutput */
    { NULL, NULL, NULL, NULL, 0 },   /* Rtk.BaseOutput.GNSS1_UBLOX */
    { "Send this correction stream on serial port 0.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS1_UBLOX.ser0", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS1_UBLOX.ser0 */
    { "Send this correction stream on serial port 1.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS1_UBLOX.ser1", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS1_UBLOX.ser1 */
    { "Send this correction stream on serial port 2.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS1_UBLOX.ser2", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS1_UBLOX.ser2 */
    { "Send this correction stream on the USB port.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS1_UBLOX.usb", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS1_UBLOX.usb */
    { NULL, NULL, NULL, NULL, 0 },   /* Rtk.BaseOutput.GNSS1_RTCM3 */
    { "Send this correction stream on serial port 0.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS1_RTCM3.ser0", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS1_RTCM3.ser0 */
    { "Send this correction stream on serial port 1.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS1_RTCM3.ser1", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS1_RTCM3.ser1 */
    { "Send this correction stream on serial port 2.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS1_RTCM3.ser2", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS1_RTCM3.ser2 */
    { "Send this correction stream on the USB port.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS1_RTCM3.usb", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS1_RTCM3.usb */
    { NULL, NULL, NULL, NULL, 0 },   /* Rtk.BaseOutput.GNSS2_UBLOX */
    { "Send this correction stream on serial port 0.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS2_UBLOX.ser0", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS2_UBLOX.ser0 */
    { "Send this correction stream on serial port 1.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS2_UBLOX.ser1", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS2_UBLOX.ser1 */
    { "Send this correction stream on serial port 2.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS2_UBLOX.ser2", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS2_UBLOX.ser2 */
    { "Send this correction stream on the USB port.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS2_UBLOX.usb", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS2_UBLOX.usb */
    { NULL, NULL, NULL, NULL, 0 },   /* Rtk.BaseOutput.GNSS2_RTCM3 */
    { "Send this correction stream on serial port 0.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS2_RTCM3.ser0", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS2_RTCM3.ser0 */
    { "Send this correction stream on serial port 1.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS2_RTCM3.ser1", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS2_RTCM3.ser1 */
    { "Send this correction stream on serial port 2.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS2_RTCM3.ser2", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS2_RTCM3.ser2 */
    { "Send this correction stream on the USB port.", NULL, NULL, "CONFIG_GNSS.Rtk.BaseOutput.GNSS2_RTCM3.usb", CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_IMX_CONTROLS_GPX },   /* Rtk.BaseOutput.GNSS2_RTCM3.usb */
};

static const cbor_field_meta_t s_fields_CONFIG_CAN[CBOR_CONFIG_CAN_NAME_COUNT] = {
    { "CAN bus bit rate (can_baudrate_t).", "kbps", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* bitRateKbps */
    { "Use CAN FD framing with bit-rate switching for messages over 8 bytes, on hardware that supports it.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* fdEnabled */
    { "CAN identifier the device receives on.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* receiveAddress */
    { "Broadcast messages, keyed by can_message. With CAN FD enabled the same slots hold the CAN FD messages.", NULL, NULL, NULL, 0 },   /* Message */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_TIME */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_TIME.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_TIME.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_STATUS */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_STATUS.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_STATUS.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_EULER */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_EULER.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_EULER.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_QUATN2B */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_QUATN2B.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_QUATN2B.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_QUATE2B */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_QUATE2B.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_QUATE2B.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_UVW */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_UVW.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_UVW.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_VE */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_VE.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_VE.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_LAT */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_LAT.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_LAT.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_LON */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_LON.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_LON.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_ALT */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_ALT.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_ALT.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_NORTH_EAST */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_NORTH_EAST.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_NORTH_EAST.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_DOWN */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_DOWN.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_DOWN.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_ECEF_X */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_ECEF_X.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_ECEF_X.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_ECEF_Y */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_ECEF_Y.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_ECEF_Y.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_ECEF_Z */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_ECEF_Z.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_ECEF_Z.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.INS_MSL */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_MSL.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.INS_MSL.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.PREINT_PX */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.PREINT_PX.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.PREINT_PX.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.PREINT_QY */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.PREINT_QY.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.PREINT_QY.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.PREINT_RZ */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.PREINT_RZ.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.PREINT_RZ.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.DUAL_PX */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.DUAL_PX.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.DUAL_PX.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.DUAL_QY */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.DUAL_QY.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.DUAL_QY.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.DUAL_RZ */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.DUAL_RZ.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.DUAL_RZ.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.GNSS1_POS */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.GNSS1_POS.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.GNSS1_POS.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.GNSS2_POS */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.GNSS2_POS.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.GNSS2_POS.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.GNSS1_RTK_POS_REL */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.GNSS1_RTK_POS_REL.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.GNSS1_RTK_POS_REL.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.GNSS2_RTK_CMP_REL */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.GNSS2_RTK_CMP_REL.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.GNSS2_RTK_CMP_REL.transmitAddress */
    { NULL, NULL, NULL, NULL, 0 },   /* Message.ROLL_ROLLRATE */
    { "Broadcast period, as a multiple of the navigation period. 0 disables the message.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.ROLL_ROLLRATE.periodMultiple */
    { "CAN identifier the message is sent with. 0, or a value above 0x1FFFFFFF, takes a default identifier.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT },   /* Message.ROLL_ROLLRATE.transmitAddress */
};

static const cbor_field_meta_t s_fields_STATE[CBOR_STATE_NAME_COUNT] = {
    { "The last known position, written by the firmware as the device moves.", NULL, NULL, NULL, CBOR_FIELD_RESTRICTED },   /* lastPosition */
    { "Latitude, longitude and height above the ellipsoid.", "deg, deg, m", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_RESTRICTED },   /* lastPosition.lla */
    { "GPS time of week of the position.", "ms", NULL, NULL, CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_RESTRICTED },   /* lastPosition.timeOfWeekMs */
    { "GPS week of the position.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_RESTRICTED },   /* lastPosition.week */
    { "Magnetometer calibration state, keyed by mag_id.", NULL, NULL, NULL, CBOR_FIELD_RESTRICTED },   /* Mag */
    { NULL, NULL, NULL, NULL, CBOR_FIELD_RESTRICTED },   /* Mag.MAG1 */
    { "Which directions the magnetometer calibration has sampled: a count per cell of an equal-area grid over the sphere of field directions.", NULL, NULL, NULL, CBOR_FIELD_RESTRICTED },   /* Mag.MAG1.coverage */
    { "The grid the cells are laid out on (eMagCalGrid). 0 is 8 bands of equal sin(latitude) by 16 longitude sectors, 128 cells.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_RESTRICTED },   /* Mag.MAG1.coverage.grid */
    { "A 4-bit saturating sample count per cell, two cells per byte, the even-numbered cell in the low nibble. All zero means no map.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_RESTRICTED },   /* Mag.MAG1.coverage.counts */
    { "The number of samples in the calibration's least-squares accumulator when the map was saved. The map belongs to the calibration with this count.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_RESTRICTED },   /* Mag.MAG1.coverage.sampleCount */
    { "The magnetometer calibration solver's state, kept so a calibration in progress survives a reset.", NULL, NULL, NULL, CBOR_FIELD_RESTRICTED },   /* Mag.MAG1.solver */
    { "The least-squares accumulator (DtD) of the in-field magnetometer calibration.", NULL, NULL, NULL, CBOR_FIELD_FIXED_DEFAULT | CBOR_FIELD_RESTRICTED },   /* Mag.MAG1.solver.dtd */
};

static const cbor_domain_meta_t s_domains[] = {
    { CBOR_DOMAIN_CONFIG_SYSTEM, 0, sizeof(cbor_config_system_t), &g_cborSchema_CONFIG_SYSTEM, &g_cborSchema_CONFIG_SYSTEM_imx, &g_cborSchema_CONFIG_SYSTEM_gpx, &g_cborDefaults_CONFIG_SYSTEM, s_fields_CONFIG_SYSTEM, CBOR_CONFIG_SYSTEM_NAME_COUNT },
    { CBOR_DOMAIN_CONFIG_INS, 0, sizeof(cbor_config_ins_t), &g_cborSchema_CONFIG_INS, &g_cborSchema_CONFIG_INS_imx, NULL, &g_cborDefaults_CONFIG_INS, s_fields_CONFIG_INS, CBOR_CONFIG_INS_NAME_COUNT },
    { CBOR_DOMAIN_CONFIG_MAG, 0, sizeof(cbor_config_mag_t), &g_cborSchema_CONFIG_MAG, &g_cborSchema_CONFIG_MAG_imx, NULL, &g_cborDefaults_CONFIG_MAG, s_fields_CONFIG_MAG, CBOR_CONFIG_MAG_NAME_COUNT },
    { CBOR_DOMAIN_CONFIG_GROUND_VEHICLE, 0, sizeof(cbor_config_ground_vehicle_t), &g_cborSchema_CONFIG_GROUND_VEHICLE, &g_cborSchema_CONFIG_GROUND_VEHICLE_imx, NULL, &g_cborDefaults_CONFIG_GROUND_VEHICLE, s_fields_CONFIG_GROUND_VEHICLE, CBOR_CONFIG_GROUND_VEHICLE_NAME_COUNT },
    { CBOR_DOMAIN_CONFIG_PORTS, 0, sizeof(cbor_config_ports_t), &g_cborSchema_CONFIG_PORTS, &g_cborSchema_CONFIG_PORTS_imx, &g_cborSchema_CONFIG_PORTS_gpx, &g_cborDefaults_CONFIG_PORTS, s_fields_CONFIG_PORTS, CBOR_CONFIG_PORTS_NAME_COUNT },
    { CBOR_DOMAIN_CONFIG_SENSORS, 0, sizeof(cbor_config_sensors_t), &g_cborSchema_CONFIG_SENSORS, &g_cborSchema_CONFIG_SENSORS_imx, NULL, &g_cborDefaults_CONFIG_SENSORS, s_fields_CONFIG_SENSORS, CBOR_CONFIG_SENSORS_NAME_COUNT },
    { CBOR_DOMAIN_CONFIG_IO, 0, sizeof(cbor_config_io_t), &g_cborSchema_CONFIG_IO, &g_cborSchema_CONFIG_IO_imx, NULL, &g_cborDefaults_CONFIG_IO, s_fields_CONFIG_IO, CBOR_CONFIG_IO_NAME_COUNT },
    { CBOR_DOMAIN_CONFIG_GNSS, 0, sizeof(cbor_config_gnss_t), &g_cborSchema_CONFIG_GNSS, &g_cborSchema_CONFIG_GNSS_imx, &g_cborSchema_CONFIG_GNSS_gpx, &g_cborDefaults_CONFIG_GNSS, s_fields_CONFIG_GNSS, CBOR_CONFIG_GNSS_NAME_COUNT },
    { CBOR_DOMAIN_CONFIG_CAN, 0, sizeof(cbor_config_can_t), &g_cborSchema_CONFIG_CAN, &g_cborSchema_CONFIG_CAN_imx, NULL, &g_cborDefaults_CONFIG_CAN, s_fields_CONFIG_CAN, CBOR_CONFIG_CAN_NAME_COUNT },
    { CBOR_DOMAIN_STATE, CBOR_FIELD_RESTRICTED, sizeof(cbor_state_t), &g_cborSchema_STATE, &g_cborSchema_STATE_imx, NULL, &g_cborDefaults_STATE, s_fields_STATE, CBOR_STATE_NAME_COUNT },
};

/**
 * Looks up a domain's metadata.
 *
 * @param domain  root domain key
 * @return the metadata, or NULL for a key that is not a domain with a schema
 */
const cbor_domain_meta_t *cbor_registry_domain_meta(uint16_t domain)
{
    for (size_t i = 0; i < sizeof(s_domains) / sizeof(s_domains[0]); i++)
        if (s_domains[i].domain == domain)
            return &s_domains[i];
    return NULL;
}
