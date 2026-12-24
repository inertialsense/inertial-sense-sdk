/**
 * @file cbor_registry_defaults.h
 * @brief The default and the fixed limits of each member of the configuration structs that CBOR keys are held in, as
 *        inline functions the firmware builds its flash configuration defaults and checks from. Presets, values kept
 *        across a reset and checks that involve more than one member are the caller's.
 *
 * Generated from the CBOR key registry by is-common scripts/cbor_registry.py -- do not edit.
 *
 * @copyright Copyright (c) 2026 Inertial Sense, Inc.
 */

#ifndef CBOR_REGISTRY_DEFAULTS_H
#define CBOR_REGISTRY_DEFAULTS_H

#include "data_sets.h"

/** A field's value placed at the position of its mask. */
#define CBOR_FIELD_BITS(mask, value) (((uint32_t)(value) * ((mask) & (0u - (mask)))) & (mask))

#ifdef __cplusplus
#define CBOR_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define CBOR_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

#if defined(IMX_5)
#define CBOR_DEFAULT_NVM_FLASH_CFG_STARTUP_NAV_DT_MS 7
#elif defined(IMX_6)
#define CBOR_DEFAULT_NVM_FLASH_CFG_STARTUP_NAV_DT_MS 5
#else
#define CBOR_DEFAULT_NVM_FLASH_CFG_STARTUP_NAV_DT_MS 5
#endif
#define CBOR_DEFAULT_NVM_FLASH_CFG_STARTUP_IMU_ODR 1
#define CBOR_DEFAULT_NVM_FLASH_CFG_SYS_CFG_BITS (CBOR_FIELD_BITS(((uint32_t)(SYS_CFG_BITS_MAG_RECAL_MODE_MASK)), 1))
#define CBOR_DEFAULT_NVM_FLASH_CFG_DYNAMIC_MODEL 8
#define CBOR_DEFAULT_NVM_FLASH_CFG_DEAD_RECKONING_TIMEOUT 30
#define CBOR_DEFAULT_NVM_FLASH_CFG_LAST_LLA_UPDATE_DISTANCE 1000.0f
#define CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_OPTIONS (CBOR_FIELD_BITS(((uint32_t)(IMU_SHOCK_OPTIONS_FAST_RECOVERY)), 1))
#define CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_DETECT_LATENCY_MS 10
#define CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_REJECT_LATCH_MS 5
#define CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_DELTA_ACC_HIGH_THRESHOLD 20
#define CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_DELTA_ACC_LOW_THRESHOLD 3
#define CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_DELTA_GYRO_HIGH_THRESHOLD 120
#define CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_DELTA_GYRO_LOW_THRESHOLD 12
#define CBOR_DEFAULT_NVM_FLASH_CFG_SENSOR_CONFIG (0x00000077u)
#define CBOR_DEFAULT_NVM_FLASH_CFG_IMU_REJECT_THRESH_GYRO_LOW 2
#define CBOR_DEFAULT_NVM_FLASH_CFG_IMU_REJECT_THRESH_GYRO_HIGH 3
#define CBOR_DEFAULT_NVM_FLASH_CFG_MAG_INTERFERENCE_THRESHOLD 3.0f
#define CBOR_DEFAULT_NVM_FLASH_CFG_MAG_CALIBRATION_QUALITY_THRESHOLD 10.0f
#define CBOR_DEFAULT_NVM_FLASH_CFG_SER0_BAUD_RATE 921600
#define CBOR_DEFAULT_NVM_FLASH_CFG_SER1_BAUD_RATE 921600
#define CBOR_DEFAULT_NVM_FLASH_CFG_SER2_BAUD_RATE 921600
#define CBOR_DEFAULT_NVM_FLASH_CFG_IO_CONFIG (0x00000046u)
#define CBOR_DEFAULT_NVM_FLASH_CFG_STARTUP_GNSS_DT_MS 200
#define CBOR_DEFAULT_NVM_FLASH_CFG_GNSS_TIME_SYNC_PERIOD_MS 1000
#define CBOR_DEFAULT_NVM_FLASH_CFG_GNSS_SAT_SIG_CONST 5119
#define CBOR_DEFAULT_NVM_FLASH_CFG_GNSS_MINIMUM_ELEVATION 0.17453292f
#define CBOR_DEFAULT_NVM_FLASH_CFG_GNSS_CN0_MINIMUM 30
#define CBOR_DEFAULT_NVM_FLASH_CFG_GNSS_RTK_CN0_DYN_MIN_OFFSET 20

CBOR_STATIC_ASSERT((0x00000077u & (((uint32_t)(SENSOR_CFG_IMU_FAULT_DETECT_GYR)) |
    ((uint32_t)(SENSOR_CFG_IMU_FAULT_DETECT_ACC)) |
    ((uint32_t)(SENSOR_CFG_SENSOR_ROTATION_MASK)) |
    ((uint32_t)(SENSOR_CFG_GYR_DLPF_MASK)) |
    ((uint32_t)(SENSOR_CFG_ACC_DLPF_MASK)) |
    ((uint32_t)(SENSOR_CFG_DISABLE_MAGNETOMETER)) |
    ((uint32_t)(SENSOR_CFG_DISABLE_BAROMETER)))) == 0,
    "the sensorConfig member default overlaps a key that has its own default");

/**
 * @brief Sets every member of a nvm_flash_cfg_t that has a registry default.
 * @param cfg  the struct to set, zeroed by the caller
 */
static inline void cbor_defaults_nvm_flash_cfg(nvm_flash_cfg_t* cfg)
{
    cfg->startupNavDtMs = CBOR_DEFAULT_NVM_FLASH_CFG_STARTUP_NAV_DT_MS;
    cfg->startupImuOdr = CBOR_DEFAULT_NVM_FLASH_CFG_STARTUP_IMU_ODR;
    cfg->sysCfgBits = CBOR_DEFAULT_NVM_FLASH_CFG_SYS_CFG_BITS;
    cfg->dynamicModel = CBOR_DEFAULT_NVM_FLASH_CFG_DYNAMIC_MODEL;
    cfg->deadReckoningTimeout = CBOR_DEFAULT_NVM_FLASH_CFG_DEAD_RECKONING_TIMEOUT;
    cfg->lastLlaUpdateDistance = CBOR_DEFAULT_NVM_FLASH_CFG_LAST_LLA_UPDATE_DISTANCE;
    cfg->imuShockOptions = CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_OPTIONS;
    cfg->imuShockDetectLatencyMs = CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_DETECT_LATENCY_MS;
    cfg->imuShockRejectLatchMs = CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_REJECT_LATCH_MS;
    cfg->imuShockDeltaAccHighThreshold = CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_DELTA_ACC_HIGH_THRESHOLD;
    cfg->imuShockDeltaAccLowThreshold = CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_DELTA_ACC_LOW_THRESHOLD;
    cfg->imuShockDeltaGyroHighThreshold = CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_DELTA_GYRO_HIGH_THRESHOLD;
    cfg->imuShockDeltaGyroLowThreshold = CBOR_DEFAULT_NVM_FLASH_CFG_IMU_SHOCK_DELTA_GYRO_LOW_THRESHOLD;
    cfg->sensorConfig = CBOR_DEFAULT_NVM_FLASH_CFG_SENSOR_CONFIG;
    cfg->imuRejectThreshGyroLow = CBOR_DEFAULT_NVM_FLASH_CFG_IMU_REJECT_THRESH_GYRO_LOW;
    cfg->imuRejectThreshGyroHigh = CBOR_DEFAULT_NVM_FLASH_CFG_IMU_REJECT_THRESH_GYRO_HIGH;
    cfg->magInterferenceThreshold = CBOR_DEFAULT_NVM_FLASH_CFG_MAG_INTERFERENCE_THRESHOLD;
    cfg->magCalibrationQualityThreshold = CBOR_DEFAULT_NVM_FLASH_CFG_MAG_CALIBRATION_QUALITY_THRESHOLD;
    cfg->wheelConfig.transform.e_b2w_sigma[0] = 0.0174532924f;
    cfg->wheelConfig.transform.e_b2w_sigma[1] = 0.0174532924f;
    cfg->wheelConfig.transform.e_b2w_sigma[2] = 0.0174532924f;
    cfg->wheelConfig.transform.t_b2w_sigma[0] = 0.300000012f;
    cfg->wheelConfig.transform.t_b2w_sigma[1] = 0.300000012f;
    cfg->wheelConfig.transform.t_b2w_sigma[2] = 0.300000012f;
    cfg->ser0BaudRate = CBOR_DEFAULT_NVM_FLASH_CFG_SER0_BAUD_RATE;
    cfg->ser1BaudRate = CBOR_DEFAULT_NVM_FLASH_CFG_SER1_BAUD_RATE;
    cfg->ser2BaudRate = CBOR_DEFAULT_NVM_FLASH_CFG_SER2_BAUD_RATE;
    cfg->ioConfig = CBOR_DEFAULT_NVM_FLASH_CFG_IO_CONFIG;
    cfg->startupGnssDtMs = CBOR_DEFAULT_NVM_FLASH_CFG_STARTUP_GNSS_DT_MS;
    cfg->gnssTimeSyncPeriodMs = CBOR_DEFAULT_NVM_FLASH_CFG_GNSS_TIME_SYNC_PERIOD_MS;
    cfg->gnssSatSigConst = CBOR_DEFAULT_NVM_FLASH_CFG_GNSS_SAT_SIG_CONST;
    cfg->gnssMinimumElevation = CBOR_DEFAULT_NVM_FLASH_CFG_GNSS_MINIMUM_ELEVATION;
    cfg->gnssCn0Minimum = CBOR_DEFAULT_NVM_FLASH_CFG_GNSS_CN0_MINIMUM;
    cfg->gnssRtkCn0DynMinOffset = CBOR_DEFAULT_NVM_FLASH_CFG_GNSS_RTK_CN0_DYN_MIN_OFFSET;
}

/**
 * @brief Checks the fixed limits of a nvm_flash_cfg_t that apply to every build.
 * @param cfg  the struct to check
 * @return 1 when every limited member is within its limits, else 0
 */
static inline int cbor_in_limits_nvm_flash_cfg(const nvm_flash_cfg_t* cfg)
{
    if (!((cfg->magInterferenceThreshold >= 2.0f))) return 0;
    if (!((cfg->magCalibrationQualityThreshold >= 2.0f))) return 0;
    if (!((cfg->magDeclination >= -6.2831855f) && (cfg->magDeclination <= 6.2831855f))) return 0;
    if (!((cfg->wheelConfig.transform.e_b2w_sigma[0] > 0.0f))) return 0;
    if (!((cfg->wheelConfig.transform.e_b2w_sigma[1] > 0.0f))) return 0;
    if (!((cfg->wheelConfig.transform.e_b2w_sigma[2] > 0.0f))) return 0;
    if (!((cfg->wheelConfig.transform.t_b2w_sigma[0] > 0.0f))) return 0;
    if (!((cfg->wheelConfig.transform.t_b2w_sigma[1] > 0.0f))) return 0;
    if (!((cfg->wheelConfig.transform.t_b2w_sigma[2] > 0.0f))) return 0;
    if (!((cfg->gnssTimeSyncPeriodMs >= 1))) return 0;
    if (!((cfg->gnssMinimumElevation >= 0.0f) && (cfg->gnssMinimumElevation <= 1.5707964f))) return 0;
    return 1;
}

/**
 * @brief Checks the fixed limits of a nvm_flash_cfg_t that apply to device builds.
 * @param cfg  the struct to check
 * @return 1 when every limited member is within its limits, else 0
 */
static inline int cbor_in_device_limits_nvm_flash_cfg(const nvm_flash_cfg_t* cfg)
{
    if (!((cfg->startupNavDtMs <= 500))) return 0;
    if (!((cfg->startupGnssDtMs >= 100) && (cfg->startupGnssDtMs <= 1000))) return 0;
    return 1;
}

#define CBOR_DEFAULT_CAN_CONFIG_CAN_SETTING (CBOR_FIELD_BITS(((uint32_t)(CAN_BAUDRATE_KBPS_MASK)), 100))

/**
 * @brief Sets every member of a can_config_t that has a registry default.
 * @param cfg  the struct to set, zeroed by the caller
 */
static inline void cbor_defaults_can_config(can_config_t* cfg)
{
    cfg->can_setting = CBOR_DEFAULT_CAN_CONFIG_CAN_SETTING;
}

#define CBOR_DEFAULT_GPX_FLASH_CFG_DEBUG 32
#define CBOR_DEFAULT_GPX_FLASH_CFG_SER0_BAUD_RATE 921600
#define CBOR_DEFAULT_GPX_FLASH_CFG_SER1_BAUD_RATE 921600
#define CBOR_DEFAULT_GPX_FLASH_CFG_SER2_BAUD_RATE 921600
#define CBOR_DEFAULT_GPX_FLASH_CFG_STARTUP_GNSS_DT_MS 200
#define CBOR_DEFAULT_GPX_FLASH_CFG_GNSS_TIME_SYNC_PERIOD_MS 1000
#define CBOR_DEFAULT_GPX_FLASH_CFG_GNSS_SAT_SIG_CONST 5119
#define CBOR_DEFAULT_GPX_FLASH_CFG_GNSS_MINIMUM_ELEVATION 0.17453292f
#define CBOR_DEFAULT_GPX_FLASH_CFG_GNSS_CN0_MINIMUM 30
#define CBOR_DEFAULT_GPX_FLASH_CFG_GNSS_RTK_CN0_DYN_MIN_OFFSET 20
#define CBOR_DEFAULT_GPX_FLASH_CFG_DYNAMIC_MODEL 8

/**
 * @brief Sets every member of a gpx_flash_cfg_t that has a registry default.
 * @param cfg  the struct to set, zeroed by the caller
 */
static inline void cbor_defaults_gpx_flash_cfg(gpx_flash_cfg_t* cfg)
{
    cfg->debug = CBOR_DEFAULT_GPX_FLASH_CFG_DEBUG;
    cfg->ser0BaudRate = CBOR_DEFAULT_GPX_FLASH_CFG_SER0_BAUD_RATE;
    cfg->ser1BaudRate = CBOR_DEFAULT_GPX_FLASH_CFG_SER1_BAUD_RATE;
    cfg->ser2BaudRate = CBOR_DEFAULT_GPX_FLASH_CFG_SER2_BAUD_RATE;
    cfg->startupGnssDtMs = CBOR_DEFAULT_GPX_FLASH_CFG_STARTUP_GNSS_DT_MS;
    cfg->gnssTimeSyncPeriodMs = CBOR_DEFAULT_GPX_FLASH_CFG_GNSS_TIME_SYNC_PERIOD_MS;
    cfg->gnssSatSigConst = CBOR_DEFAULT_GPX_FLASH_CFG_GNSS_SAT_SIG_CONST;
    cfg->gnssMinimumElevation = CBOR_DEFAULT_GPX_FLASH_CFG_GNSS_MINIMUM_ELEVATION;
    cfg->gnssCn0Minimum = CBOR_DEFAULT_GPX_FLASH_CFG_GNSS_CN0_MINIMUM;
    cfg->gnssRtkCn0DynMinOffset = CBOR_DEFAULT_GPX_FLASH_CFG_GNSS_RTK_CN0_DYN_MIN_OFFSET;
    cfg->dynamicModel = CBOR_DEFAULT_GPX_FLASH_CFG_DYNAMIC_MODEL;
}

/**
 * @brief Checks the fixed limits of a gpx_flash_cfg_t that apply to every build.
 * @param cfg  the struct to check
 * @return 1 when every limited member is within its limits, else 0
 */
static inline int cbor_in_limits_gpx_flash_cfg(const gpx_flash_cfg_t* cfg)
{
    if (!((cfg->gnssTimeSyncPeriodMs >= 1))) return 0;
    if (!((cfg->gnssMinimumElevation >= 0.0f) && (cfg->gnssMinimumElevation <= 1.5707964f))) return 0;
    return 1;
}

/**
 * @brief Checks the fixed limits of a gpx_flash_cfg_t that apply to device builds.
 * @param cfg  the struct to check
 * @return 1 when every limited member is within its limits, else 0
 */
static inline int cbor_in_device_limits_gpx_flash_cfg(const gpx_flash_cfg_t* cfg)
{
    if (!((cfg->startupGnssDtMs >= 100) && (cfg->startupGnssDtMs <= 1000))) return 0;
    return 1;
}

#endif /* CBOR_REGISTRY_DEFAULTS_H */
