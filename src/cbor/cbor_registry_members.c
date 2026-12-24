/**
 * @file cbor_registry_members.c
 * @brief The keys held in each member of the configuration structs that binary data sets carry, so that a data set is
 *        presented as its keys are. Host only: firmware does not build it. It goes with those structs.
 *
 * Generated from the CBOR key registry by is-common scripts/cbor_registry.py -- do not edit.
 *
 * @copyright Copyright (c) 2026 Inertial Sense, Inc.
 */

#include <stddef.h>
#include "cbor/cbor_registry_members.h"

/** The offset and size of a struct member, as the first two values of its entry. */
#define MEMBER(st, member) (uint32_t)offsetof(st, member), (uint32_t)sizeof(((st*)0)->member)

static const cbor_member_key_t imx_flash_cfg_keys_0[] = { { CBOR_DOMAIN_CONFIG_SYSTEM, 0 } };
static const cbor_member_key_t imx_flash_cfg_keys_1[] = { { CBOR_DOMAIN_CONFIG_SYSTEM, 1 } };
static const cbor_field_meta_t imx_flash_cfg_text_2 = { "AutobaudOff [0x1=Ser0, 0x2=Ser1], 0x4=AutoMagRecal, 0x8=DisableMagDecEst, 0x10=DisableLeds, 0x100=1AxisMagRecal, FusionOff [0x1000=Mag, 0x2000=Baro, 0x4000=GNSS], 0x10000=enZeroVel, 0x100000=enNavStrobeOutput", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_field_meta_t imx_flash_cfg_text_3 = { "Hardware platform (IMX carrier board, i.e. RUG, EVB, IG) configuration bits (see ePlatformConfig)", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_flash_cfg_keys_4[] = { { CBOR_DOMAIN_CONFIG_SYSTEM, 9 } };
static const cbor_member_key_t imx_flash_cfg_keys_5[] = { { CBOR_DOMAIN_CONFIG_INS, 0 } };
static const cbor_member_key_t imx_flash_cfg_keys_6[] = { { CBOR_DOMAIN_CONFIG_INS, 1 } };
static const cbor_member_key_t imx_flash_cfg_keys_7[] = { { CBOR_DOMAIN_CONFIG_INS, 2 } };
static const cbor_member_key_t imx_flash_cfg_keys_8[] = { { CBOR_DOMAIN_CONFIG_INS, 3 } };
static const cbor_member_key_t imx_flash_cfg_keys_9[] = { { CBOR_DOMAIN_CONFIG_INS, 5 } };
static const cbor_member_key_t imx_flash_cfg_keys_10[] = { { CBOR_DOMAIN_CONFIG_INS, 6 } };
static const cbor_member_key_t imx_flash_cfg_keys_11[] = { { CBOR_DOMAIN_CONFIG_INS, 14 } };
static const cbor_member_key_t imx_flash_cfg_keys_12[] = { { CBOR_DOMAIN_CONFIG_INS, 15 } };
static const cbor_field_meta_t imx_flash_cfg_text_13 = { "IMU shock rejection options (see eImuShockOptions).", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_flash_cfg_keys_14[] = { { CBOR_DOMAIN_CONFIG_INS, 21 } };
static const cbor_member_key_t imx_flash_cfg_keys_15[] = { { CBOR_DOMAIN_CONFIG_INS, 22 } };
static const cbor_member_key_t imx_flash_cfg_keys_16[] = { { CBOR_DOMAIN_CONFIG_INS, 23 } };
static const cbor_member_key_t imx_flash_cfg_keys_17[] = { { CBOR_DOMAIN_CONFIG_INS, 24 } };
static const cbor_member_key_t imx_flash_cfg_keys_18[] = { { CBOR_DOMAIN_CONFIG_INS, 25 } };
static const cbor_member_key_t imx_flash_cfg_keys_19[] = { { CBOR_DOMAIN_CONFIG_INS, 26 } };
static const cbor_field_meta_t imx_flash_cfg_text_20 = { "Gyr FS (deg/s) 0x7:[0=250, 1=500, 2=1000, 3=2000, 4=4000], Acc FS 0x30:[0=2g, 1=4g, 2=8g, 3=16g], Gyr DLPF (Hz) 0x0F00:[0=250, 1=184, 2=92, 3=41, 4=20, 5=10, 6=5], Acc DLPF (Hz) 0xF000:[0=218, 1=218, 2=99, 3=45, 4=21, 5=10, 6=5], ", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_flash_cfg_keys_21[] = { { CBOR_DOMAIN_CONFIG_INS, 30 } };
static const cbor_member_key_t imx_flash_cfg_keys_22[] = { { CBOR_DOMAIN_CONFIG_INS, 31 } };
static const cbor_member_key_t imx_flash_cfg_keys_23[] = { { CBOR_DOMAIN_CONFIG_MAG, 3 } };
static const cbor_member_key_t imx_flash_cfg_keys_24[] = { { CBOR_DOMAIN_CONFIG_MAG, 4 } };
static const cbor_member_key_t imx_flash_cfg_keys_25[] = { { CBOR_DOMAIN_CONFIG_MAG, 6 } };
static const cbor_member_key_t imx_flash_cfg_keys_26[] = { { CBOR_DOMAIN_CONFIG_GROUND_VEHICLE, 1 } };
static const cbor_member_key_t imx_flash_cfg_keys_27[] = { { CBOR_DOMAIN_CONFIG_GROUND_VEHICLE, 2 } };
static const cbor_member_key_t imx_flash_cfg_keys_28[] = { { CBOR_DOMAIN_CONFIG_GROUND_VEHICLE, 3 } };
static const cbor_member_key_t imx_flash_cfg_keys_29[] = { { CBOR_DOMAIN_CONFIG_GROUND_VEHICLE, 4 } };
static const cbor_member_key_t imx_flash_cfg_keys_30[] = { { CBOR_DOMAIN_CONFIG_GROUND_VEHICLE, 5 } };
static const cbor_member_key_t imx_flash_cfg_keys_31[] = { { CBOR_DOMAIN_CONFIG_GROUND_VEHICLE, 6 } };
static const cbor_field_meta_t imx_flash_cfg_text_32 = { "Wheel encoder config bits: 0x1 enable encoders, 0x2 kinematic constraints", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_flash_cfg_keys_33[] = { { CBOR_DOMAIN_CONFIG_PORTS, 5 } };
static const cbor_field_meta_t imx_flash_cfg_text_33 = { "Serial port 0 baud rate", "bps", NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_flash_cfg_keys_34[] = { { CBOR_DOMAIN_CONFIG_PORTS, 8 } };
static const cbor_field_meta_t imx_flash_cfg_text_34 = { "Serial port 1 baud rate", "bps", NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_flash_cfg_keys_35[] = { { CBOR_DOMAIN_CONFIG_PORTS, 11 } };
static const cbor_field_meta_t imx_flash_cfg_text_35 = { "Serial port 2 baud rate", "bps", NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_field_meta_t imx_flash_cfg_text_36 = { "High-g accel FS 0x7:[0=disabled, 1=32g, 2=64g, 3=128g, 4=256g, 7=max], IMU 1-5 disable 0x1F00 (see enum eSensorConfig2)", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_field_meta_t imx_flash_cfg_text_37 = { "(see enum eIoConfig)", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_field_meta_t imx_flash_cfg_text_38 = { "GNSS2 PPS/Strobe configuration. (see enum eIoConfig2)", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_flash_cfg_keys_39[] = { { CBOR_DOMAIN_CONFIG_GNSS, 0 } };
static const cbor_member_key_t imx_flash_cfg_keys_40[] = { { CBOR_DOMAIN_CONFIG_GNSS, 3 } };
static const cbor_member_key_t imx_flash_cfg_keys_41[] = { { CBOR_DOMAIN_CONFIG_GNSS, 4 } };
static const cbor_member_key_t imx_flash_cfg_keys_42[] = { { CBOR_DOMAIN_CONFIG_GNSS, 14 } };
static const cbor_member_key_t imx_flash_cfg_keys_43[] = { { CBOR_DOMAIN_CONFIG_GNSS, 15 } };
static const cbor_member_key_t imx_flash_cfg_keys_44[] = { { CBOR_DOMAIN_CONFIG_GNSS, 16 } };
static const cbor_member_key_t imx_flash_cfg_keys_45[] = { { CBOR_DOMAIN_CONFIG_GNSS, 17 } };
static const cbor_member_key_t imx_flash_cfg_keys_46[] = { { CBOR_DOMAIN_CONFIG_GNSS, 50 } };
static const char *const imx_flash_cfg_text_46_element_prefix[] = { "X", "Y", "Z" };
static const cbor_meta_elements_t imx_flash_cfg_text_46_elements = { NULL, 0, NULL, 0, imx_flash_cfg_text_46_element_prefix, 3, NULL, 0 };
static const cbor_field_meta_t imx_flash_cfg_text_46 = { "offset from Sensor Frame origin to GNSS1 antenna.", "m", NULL, NULL, 0, &imx_flash_cfg_text_46_elements, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_flash_cfg_keys_47[] = { { CBOR_DOMAIN_CONFIG_GNSS, 55 } };
static const char *const imx_flash_cfg_text_47_element_prefix[] = { "X", "Y", "Z" };
static const cbor_meta_elements_t imx_flash_cfg_text_47_elements = { NULL, 0, NULL, 0, imx_flash_cfg_text_47_element_prefix, 3, NULL, 0 };
static const cbor_field_meta_t imx_flash_cfg_text_47 = { "offset from Sensor Frame origin to GNSS2 antenna.", "m", NULL, NULL, 0, &imx_flash_cfg_text_47_elements, NULL, -1, 0.0, 0.0 };
static const cbor_field_meta_t imx_flash_cfg_text_48 = { "(see eRTKConfigBits) [0xedcba](a=[POS=0x2,COMP=0x4], baseOut{G1(b=Ubx,c=Rtcm)/G2(d=Ubx,e=Rtcm)=[S0=0x1,S1=0x2,S2=0x4,USB=0x8]})", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_flash_cfg_keys_49[] = { { CBOR_DOMAIN_STATE, 1 } };
static const cbor_member_key_t imx_flash_cfg_keys_50[] = { { CBOR_DOMAIN_STATE, 2 } };
static const cbor_member_key_t imx_flash_cfg_keys_51[] = { { CBOR_DOMAIN_STATE, 3 } };

static const cbor_member_t imx_flash_cfg_members[] = {
    { MEMBER(nvm_flash_cfg_t, startupNavDtMs), imx_flash_cfg_keys_0, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, startupImuOdr), imx_flash_cfg_keys_1, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, sysCfgBits), NULL, &imx_flash_cfg_text_2, 0 },
    { MEMBER(nvm_flash_cfg_t, platformConfig), NULL, &imx_flash_cfg_text_3, 0 },
    { MEMBER(nvm_flash_cfg_t, debug), imx_flash_cfg_keys_4, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, insRotation), imx_flash_cfg_keys_5, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, insOffset), imx_flash_cfg_keys_6, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, refLla), imx_flash_cfg_keys_7, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, dynamicModel), imx_flash_cfg_keys_8, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, deadReckoningTimeout), imx_flash_cfg_keys_9, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, lastLlaUpdateDistance), imx_flash_cfg_keys_10, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, zeroVelRotation), imx_flash_cfg_keys_11, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, zeroVelOffset), imx_flash_cfg_keys_12, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, imuShockOptions), NULL, &imx_flash_cfg_text_13, 0 },
    { MEMBER(nvm_flash_cfg_t, imuShockDetectLatencyMs), imx_flash_cfg_keys_14, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, imuShockRejectLatchMs), imx_flash_cfg_keys_15, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, imuShockDeltaAccHighThreshold), imx_flash_cfg_keys_16, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, imuShockDeltaAccLowThreshold), imx_flash_cfg_keys_17, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, imuShockDeltaGyroHighThreshold), imx_flash_cfg_keys_18, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, imuShockDeltaGyroLowThreshold), imx_flash_cfg_keys_19, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, sensorConfig), NULL, &imx_flash_cfg_text_20, 0 },
    { MEMBER(nvm_flash_cfg_t, imuRejectThreshGyroLow), imx_flash_cfg_keys_21, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, imuRejectThreshGyroHigh), imx_flash_cfg_keys_22, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, magInterferenceThreshold), imx_flash_cfg_keys_23, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, magCalibrationQualityThreshold), imx_flash_cfg_keys_24, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, magDeclination), imx_flash_cfg_keys_25, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, wheelConfig.transform.e_b2w), imx_flash_cfg_keys_26, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, wheelConfig.transform.e_b2w_sigma), imx_flash_cfg_keys_27, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, wheelConfig.transform.t_b2w), imx_flash_cfg_keys_28, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, wheelConfig.transform.t_b2w_sigma), imx_flash_cfg_keys_29, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, wheelConfig.track_width), imx_flash_cfg_keys_30, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, wheelConfig.radius), imx_flash_cfg_keys_31, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, wheelConfig.bits), NULL, &imx_flash_cfg_text_32, 0 },
    { MEMBER(nvm_flash_cfg_t, ser0BaudRate), imx_flash_cfg_keys_33, &imx_flash_cfg_text_33, 1 },
    { MEMBER(nvm_flash_cfg_t, ser1BaudRate), imx_flash_cfg_keys_34, &imx_flash_cfg_text_34, 1 },
    { MEMBER(nvm_flash_cfg_t, ser2BaudRate), imx_flash_cfg_keys_35, &imx_flash_cfg_text_35, 1 },
    { MEMBER(nvm_flash_cfg_t, sensorConfig2), NULL, &imx_flash_cfg_text_36, 0 },
    { MEMBER(nvm_flash_cfg_t, ioConfig), NULL, &imx_flash_cfg_text_37, 0 },
    { MEMBER(nvm_flash_cfg_t, ioConfig2), NULL, &imx_flash_cfg_text_38, 0 },
    { MEMBER(nvm_flash_cfg_t, startupGnssDtMs), imx_flash_cfg_keys_39, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, gnssTimeSyncPeriodMs), imx_flash_cfg_keys_40, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, gnssTimeUserDelay), imx_flash_cfg_keys_41, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, gnssSatSigConst), imx_flash_cfg_keys_42, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, gnssMinimumElevation), imx_flash_cfg_keys_43, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, gnssCn0Minimum), imx_flash_cfg_keys_44, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, gnssRtkCn0DynMinOffset), imx_flash_cfg_keys_45, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, gnss1AntOffset), imx_flash_cfg_keys_46, &imx_flash_cfg_text_46, 1 },
    { MEMBER(nvm_flash_cfg_t, gnss2AntOffset), imx_flash_cfg_keys_47, &imx_flash_cfg_text_47, 1 },
    { MEMBER(nvm_flash_cfg_t, RTKCfgBits), NULL, &imx_flash_cfg_text_48, 0 },
    { MEMBER(nvm_flash_cfg_t, lastLla), imx_flash_cfg_keys_49, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, lastLlaTimeOfWeekMs), imx_flash_cfg_keys_50, NULL, 1 },
    { MEMBER(nvm_flash_cfg_t, lastLlaWeek), imx_flash_cfg_keys_51, NULL, 1 },
};

static const cbor_field_meta_t imx_can_text_0 = { "CAN baud rate and mode (displayed/entered as hex). Bits 14:0 = baud rate in kbps (e.g. 0x01F4 = 500 kbps, see can_baudrate_t). Bit 15 (0x8000) = CAN-FD enable on capable hardware (IMX-6, GPX-1); e.g. 0x81F4 = 500 kbps with FD enabled.", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_1[] = { { CBOR_DOMAIN_CONFIG_CAN, 2 } };
static const cbor_member_key_t imx_can_keys_2[] = { { CBOR_DOMAIN_CONFIG_CAN, 5 } };
static const cbor_field_meta_t imx_can_text_2 = { "Period multiplier for INS time", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_3[] = { { CBOR_DOMAIN_CONFIG_CAN, 8 } };
static const cbor_field_meta_t imx_can_text_3 = { "Perid multiplier for INS status", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_4[] = { { CBOR_DOMAIN_CONFIG_CAN, 11 } };
static const cbor_field_meta_t imx_can_text_4 = { "Period multiplier for INS Euler angles", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_5[] = { { CBOR_DOMAIN_CONFIG_CAN, 14 } };
static const cbor_field_meta_t imx_can_text_5 = { "Period multiplier for INS quaternion", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_6[] = { { CBOR_DOMAIN_CONFIG_CAN, 17 } };
static const cbor_field_meta_t imx_can_text_6 = { "Period multiplier for INS quaternion", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_7[] = { { CBOR_DOMAIN_CONFIG_CAN, 20 } };
static const cbor_field_meta_t imx_can_text_7 = { "Period multiplier for INS velocity", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_8[] = { { CBOR_DOMAIN_CONFIG_CAN, 23 } };
static const cbor_field_meta_t imx_can_text_8 = { "Period multiplier for INS velocity", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_9[] = { { CBOR_DOMAIN_CONFIG_CAN, 26 } };
static const cbor_field_meta_t imx_can_text_9 = { "Period multiplier for INS latitude", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_10[] = { { CBOR_DOMAIN_CONFIG_CAN, 29 } };
static const cbor_field_meta_t imx_can_text_10 = { "Period multiplier for INS longitude", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_11[] = { { CBOR_DOMAIN_CONFIG_CAN, 32 } };
static const cbor_field_meta_t imx_can_text_11 = { "Period multiplier for INS altitude", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_12[] = { { CBOR_DOMAIN_CONFIG_CAN, 35 } };
static const cbor_field_meta_t imx_can_text_12 = { "Period multiplier for INS north east", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_13[] = { { CBOR_DOMAIN_CONFIG_CAN, 38 } };
static const cbor_field_meta_t imx_can_text_13 = { "Period multiplier for INS down", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_14[] = { { CBOR_DOMAIN_CONFIG_CAN, 41 } };
static const cbor_field_meta_t imx_can_text_14 = { "Period multiplier for INS ECEF X", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_15[] = { { CBOR_DOMAIN_CONFIG_CAN, 44 } };
static const cbor_field_meta_t imx_can_text_15 = { "Period multiplier for INS ECEF Y", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_16[] = { { CBOR_DOMAIN_CONFIG_CAN, 47 } };
static const cbor_field_meta_t imx_can_text_16 = { "Period multiplier for INS ECEF Z", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_17[] = { { CBOR_DOMAIN_CONFIG_CAN, 50 } };
static const cbor_field_meta_t imx_can_text_17 = { "Period multiplier for INS MSL", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_18[] = { { CBOR_DOMAIN_CONFIG_CAN, 53 } };
static const cbor_field_meta_t imx_can_text_18 = { "Period multiplier for INS preintegrated PX", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_19[] = { { CBOR_DOMAIN_CONFIG_CAN, 56 } };
static const cbor_field_meta_t imx_can_text_19 = { "Period multiplier for INS preintegrated QY", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_20[] = { { CBOR_DOMAIN_CONFIG_CAN, 59 } };
static const cbor_field_meta_t imx_can_text_20 = { "Period multiplier for INS preintegrated RZ", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_21[] = { { CBOR_DOMAIN_CONFIG_CAN, 62 } };
static const cbor_field_meta_t imx_can_text_21 = { "Period multiplier for INS dual PX", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_22[] = { { CBOR_DOMAIN_CONFIG_CAN, 65 } };
static const cbor_field_meta_t imx_can_text_22 = { "Period multiplier for INS dual QY", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_23[] = { { CBOR_DOMAIN_CONFIG_CAN, 68 } };
static const cbor_field_meta_t imx_can_text_23 = { "Period multiplier for INS dual RZ", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_24[] = { { CBOR_DOMAIN_CONFIG_CAN, 71 } };
static const cbor_field_meta_t imx_can_text_24 = { "Period multiplier for GNSS1 position", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_25[] = { { CBOR_DOMAIN_CONFIG_CAN, 74 } };
static const cbor_field_meta_t imx_can_text_25 = { "Period multiplier for GNSS2 position", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_26[] = { { CBOR_DOMAIN_CONFIG_CAN, 77 } };
static const cbor_field_meta_t imx_can_text_26 = { "Period multiplier for GNSS1 RTK position relative", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_27[] = { { CBOR_DOMAIN_CONFIG_CAN, 80 } };
static const cbor_field_meta_t imx_can_text_27 = { "Period multiplier for GNSS2 RTK compass relative", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_28[] = { { CBOR_DOMAIN_CONFIG_CAN, 83 } };
static const cbor_field_meta_t imx_can_text_28 = { "Period multiplier for roll rate", NULL, NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_29[] = { { CBOR_DOMAIN_CONFIG_CAN, 6 } };
static const cbor_field_meta_t imx_can_text_29 = { "Address for INS time", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_30[] = { { CBOR_DOMAIN_CONFIG_CAN, 9 } };
static const cbor_field_meta_t imx_can_text_30 = { "Address for INS Status", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_31[] = { { CBOR_DOMAIN_CONFIG_CAN, 12 } };
static const cbor_field_meta_t imx_can_text_31 = { "Address for INS Euler Angles", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_32[] = { { CBOR_DOMAIN_CONFIG_CAN, 15 } };
static const cbor_field_meta_t imx_can_text_32 = { "Address for INS Quaternion", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_33[] = { { CBOR_DOMAIN_CONFIG_CAN, 18 } };
static const cbor_field_meta_t imx_can_text_33 = { "Address for INS Quaternion", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_34[] = { { CBOR_DOMAIN_CONFIG_CAN, 21 } };
static const cbor_field_meta_t imx_can_text_34 = { "Address for INS Velocity", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_35[] = { { CBOR_DOMAIN_CONFIG_CAN, 24 } };
static const cbor_field_meta_t imx_can_text_35 = { "Address for INS Velocity", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_36[] = { { CBOR_DOMAIN_CONFIG_CAN, 27 } };
static const cbor_field_meta_t imx_can_text_36 = { "Address for INS Latitude", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_37[] = { { CBOR_DOMAIN_CONFIG_CAN, 30 } };
static const cbor_field_meta_t imx_can_text_37 = { "Address for INS Longitude", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_38[] = { { CBOR_DOMAIN_CONFIG_CAN, 33 } };
static const cbor_field_meta_t imx_can_text_38 = { "Address for INS Altitude", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_39[] = { { CBOR_DOMAIN_CONFIG_CAN, 36 } };
static const cbor_field_meta_t imx_can_text_39 = { "Address for INS North/East", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_40[] = { { CBOR_DOMAIN_CONFIG_CAN, 39 } };
static const cbor_field_meta_t imx_can_text_40 = { "Addres for INS Down", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_41[] = { { CBOR_DOMAIN_CONFIG_CAN, 42 } };
static const cbor_field_meta_t imx_can_text_41 = { "Address for ECEF X", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_42[] = { { CBOR_DOMAIN_CONFIG_CAN, 45 } };
static const cbor_field_meta_t imx_can_text_42 = { "Address for ECEF Y", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_43[] = { { CBOR_DOMAIN_CONFIG_CAN, 48 } };
static const cbor_field_meta_t imx_can_text_43 = { "Address for ECEF Z", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_44[] = { { CBOR_DOMAIN_CONFIG_CAN, 51 } };
static const cbor_field_meta_t imx_can_text_44 = { "Address for Mean Sea Level", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_45[] = { { CBOR_DOMAIN_CONFIG_CAN, 54 } };
static const cbor_field_meta_t imx_can_text_45 = { "Address for INS preintegrated IMU PX", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_46[] = { { CBOR_DOMAIN_CONFIG_CAN, 57 } };
static const cbor_field_meta_t imx_can_text_46 = { "Address for INS preintegrated IMU QY", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_47[] = { { CBOR_DOMAIN_CONFIG_CAN, 60 } };
static const cbor_field_meta_t imx_can_text_47 = { "Address for INS preintegrated IMU RZ", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_48[] = { { CBOR_DOMAIN_CONFIG_CAN, 63 } };
static const cbor_field_meta_t imx_can_text_48 = { "Address for dual IMU PX", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_49[] = { { CBOR_DOMAIN_CONFIG_CAN, 66 } };
static const cbor_field_meta_t imx_can_text_49 = { "Address for INS dual IMU QY", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_50[] = { { CBOR_DOMAIN_CONFIG_CAN, 69 } };
static const cbor_field_meta_t imx_can_text_50 = { "Address for INS dual IMU RZ", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_51[] = { { CBOR_DOMAIN_CONFIG_CAN, 72 } };
static const cbor_field_meta_t imx_can_text_51 = { "Address for GNSS1_POS", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_52[] = { { CBOR_DOMAIN_CONFIG_CAN, 75 } };
static const cbor_field_meta_t imx_can_text_52 = { "Address for GNSS2 POS", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_53[] = { { CBOR_DOMAIN_CONFIG_CAN, 78 } };
static const cbor_field_meta_t imx_can_text_53 = { "Adress for GNSS1 RTK POS REL", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_54[] = { { CBOR_DOMAIN_CONFIG_CAN, 81 } };
static const cbor_field_meta_t imx_can_text_54 = { "Address for GNSS2 RTK CMP REL", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t imx_can_keys_55[] = { { CBOR_DOMAIN_CONFIG_CAN, 84 } };
static const cbor_field_meta_t imx_can_text_55 = { "Address for Roll Rate", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };

static const cbor_member_t imx_can_members[] = {
    { MEMBER(can_config_t, can_setting), NULL, &imx_can_text_0, 0 },
    { MEMBER(can_config_t, can_receive_address), imx_can_keys_1, NULL, 1 },
    { MEMBER(can_config_t, can_period_mult[0]), imx_can_keys_2, &imx_can_text_2, 1 },
    { MEMBER(can_config_t, can_period_mult[1]), imx_can_keys_3, &imx_can_text_3, 1 },
    { MEMBER(can_config_t, can_period_mult[2]), imx_can_keys_4, &imx_can_text_4, 1 },
    { MEMBER(can_config_t, can_period_mult[3]), imx_can_keys_5, &imx_can_text_5, 1 },
    { MEMBER(can_config_t, can_period_mult[4]), imx_can_keys_6, &imx_can_text_6, 1 },
    { MEMBER(can_config_t, can_period_mult[5]), imx_can_keys_7, &imx_can_text_7, 1 },
    { MEMBER(can_config_t, can_period_mult[6]), imx_can_keys_8, &imx_can_text_8, 1 },
    { MEMBER(can_config_t, can_period_mult[7]), imx_can_keys_9, &imx_can_text_9, 1 },
    { MEMBER(can_config_t, can_period_mult[8]), imx_can_keys_10, &imx_can_text_10, 1 },
    { MEMBER(can_config_t, can_period_mult[9]), imx_can_keys_11, &imx_can_text_11, 1 },
    { MEMBER(can_config_t, can_period_mult[10]), imx_can_keys_12, &imx_can_text_12, 1 },
    { MEMBER(can_config_t, can_period_mult[11]), imx_can_keys_13, &imx_can_text_13, 1 },
    { MEMBER(can_config_t, can_period_mult[12]), imx_can_keys_14, &imx_can_text_14, 1 },
    { MEMBER(can_config_t, can_period_mult[13]), imx_can_keys_15, &imx_can_text_15, 1 },
    { MEMBER(can_config_t, can_period_mult[14]), imx_can_keys_16, &imx_can_text_16, 1 },
    { MEMBER(can_config_t, can_period_mult[15]), imx_can_keys_17, &imx_can_text_17, 1 },
    { MEMBER(can_config_t, can_period_mult[16]), imx_can_keys_18, &imx_can_text_18, 1 },
    { MEMBER(can_config_t, can_period_mult[17]), imx_can_keys_19, &imx_can_text_19, 1 },
    { MEMBER(can_config_t, can_period_mult[18]), imx_can_keys_20, &imx_can_text_20, 1 },
    { MEMBER(can_config_t, can_period_mult[19]), imx_can_keys_21, &imx_can_text_21, 1 },
    { MEMBER(can_config_t, can_period_mult[20]), imx_can_keys_22, &imx_can_text_22, 1 },
    { MEMBER(can_config_t, can_period_mult[21]), imx_can_keys_23, &imx_can_text_23, 1 },
    { MEMBER(can_config_t, can_period_mult[22]), imx_can_keys_24, &imx_can_text_24, 1 },
    { MEMBER(can_config_t, can_period_mult[23]), imx_can_keys_25, &imx_can_text_25, 1 },
    { MEMBER(can_config_t, can_period_mult[24]), imx_can_keys_26, &imx_can_text_26, 1 },
    { MEMBER(can_config_t, can_period_mult[25]), imx_can_keys_27, &imx_can_text_27, 1 },
    { MEMBER(can_config_t, can_period_mult[26]), imx_can_keys_28, &imx_can_text_28, 1 },
    { MEMBER(can_config_t, can_transmit_address[0]), imx_can_keys_29, &imx_can_text_29, 1 },
    { MEMBER(can_config_t, can_transmit_address[1]), imx_can_keys_30, &imx_can_text_30, 1 },
    { MEMBER(can_config_t, can_transmit_address[2]), imx_can_keys_31, &imx_can_text_31, 1 },
    { MEMBER(can_config_t, can_transmit_address[3]), imx_can_keys_32, &imx_can_text_32, 1 },
    { MEMBER(can_config_t, can_transmit_address[4]), imx_can_keys_33, &imx_can_text_33, 1 },
    { MEMBER(can_config_t, can_transmit_address[5]), imx_can_keys_34, &imx_can_text_34, 1 },
    { MEMBER(can_config_t, can_transmit_address[6]), imx_can_keys_35, &imx_can_text_35, 1 },
    { MEMBER(can_config_t, can_transmit_address[7]), imx_can_keys_36, &imx_can_text_36, 1 },
    { MEMBER(can_config_t, can_transmit_address[8]), imx_can_keys_37, &imx_can_text_37, 1 },
    { MEMBER(can_config_t, can_transmit_address[9]), imx_can_keys_38, &imx_can_text_38, 1 },
    { MEMBER(can_config_t, can_transmit_address[10]), imx_can_keys_39, &imx_can_text_39, 1 },
    { MEMBER(can_config_t, can_transmit_address[11]), imx_can_keys_40, &imx_can_text_40, 1 },
    { MEMBER(can_config_t, can_transmit_address[12]), imx_can_keys_41, &imx_can_text_41, 1 },
    { MEMBER(can_config_t, can_transmit_address[13]), imx_can_keys_42, &imx_can_text_42, 1 },
    { MEMBER(can_config_t, can_transmit_address[14]), imx_can_keys_43, &imx_can_text_43, 1 },
    { MEMBER(can_config_t, can_transmit_address[15]), imx_can_keys_44, &imx_can_text_44, 1 },
    { MEMBER(can_config_t, can_transmit_address[16]), imx_can_keys_45, &imx_can_text_45, 1 },
    { MEMBER(can_config_t, can_transmit_address[17]), imx_can_keys_46, &imx_can_text_46, 1 },
    { MEMBER(can_config_t, can_transmit_address[18]), imx_can_keys_47, &imx_can_text_47, 1 },
    { MEMBER(can_config_t, can_transmit_address[19]), imx_can_keys_48, &imx_can_text_48, 1 },
    { MEMBER(can_config_t, can_transmit_address[20]), imx_can_keys_49, &imx_can_text_49, 1 },
    { MEMBER(can_config_t, can_transmit_address[21]), imx_can_keys_50, &imx_can_text_50, 1 },
    { MEMBER(can_config_t, can_transmit_address[22]), imx_can_keys_51, &imx_can_text_51, 1 },
    { MEMBER(can_config_t, can_transmit_address[23]), imx_can_keys_52, &imx_can_text_52, 1 },
    { MEMBER(can_config_t, can_transmit_address[24]), imx_can_keys_53, &imx_can_text_53, 1 },
    { MEMBER(can_config_t, can_transmit_address[25]), imx_can_keys_54, &imx_can_text_54, 1 },
    { MEMBER(can_config_t, can_transmit_address[26]), imx_can_keys_55, &imx_can_text_55, 1 },
};

static const cbor_field_meta_t gpx_flash_cfg_text_0 = { "System configuration bits (see eGpxSysConfigBits): 0x1=disable VCC_RF, 0x2=ext aiding latency timing, brownout reset threshold", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t gpx_flash_cfg_keys_1[] = { { CBOR_DOMAIN_CONFIG_SYSTEM, 9 } };
static const cbor_field_meta_t gpx_flash_cfg_text_1 = { "Reserved", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t gpx_flash_cfg_keys_2[] = { { CBOR_DOMAIN_CONFIG_PORTS, 5 } };
static const cbor_field_meta_t gpx_flash_cfg_text_2 = { "Serial port 0 baud rate", "bps", NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t gpx_flash_cfg_keys_3[] = { { CBOR_DOMAIN_CONFIG_PORTS, 8 } };
static const cbor_field_meta_t gpx_flash_cfg_text_3 = { "Serial port 1 baud rate", "bps", NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t gpx_flash_cfg_keys_4[] = { { CBOR_DOMAIN_CONFIG_PORTS, 11 } };
static const cbor_field_meta_t gpx_flash_cfg_text_4 = { "Serial port 2 baud rate", "bps", NULL, NULL, 0, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t gpx_flash_cfg_keys_5[] = { { CBOR_DOMAIN_CONFIG_GNSS, 0 } };
static const cbor_member_key_t gpx_flash_cfg_keys_6[] = { { CBOR_DOMAIN_CONFIG_GNSS, 3 } };
static const cbor_member_key_t gpx_flash_cfg_keys_7[] = { { CBOR_DOMAIN_CONFIG_GNSS, 4 } };
static const cbor_member_key_t gpx_flash_cfg_keys_8[] = { { CBOR_DOMAIN_CONFIG_GNSS, 14 } };
static const cbor_member_key_t gpx_flash_cfg_keys_9[] = { { CBOR_DOMAIN_CONFIG_GNSS, 15 } };
static const cbor_member_key_t gpx_flash_cfg_keys_10[] = { { CBOR_DOMAIN_CONFIG_GNSS, 16 } };
static const cbor_member_key_t gpx_flash_cfg_keys_11[] = { { CBOR_DOMAIN_CONFIG_GNSS, 17 } };
static const cbor_member_key_t gpx_flash_cfg_keys_12[] = { { CBOR_DOMAIN_CONFIG_GNSS, 18 } };
static const cbor_member_key_t gpx_flash_cfg_keys_13[] = { { CBOR_DOMAIN_CONFIG_GNSS, 50 } };
static const char *const gpx_flash_cfg_text_13_element_prefix[] = { "X", "Y", "Z" };
static const cbor_meta_elements_t gpx_flash_cfg_text_13_elements = { NULL, 0, NULL, 0, gpx_flash_cfg_text_13_element_prefix, 3, NULL, 0 };
static const cbor_field_meta_t gpx_flash_cfg_text_13 = { "offset from Sensor Frame origin to GNSS1 antenna.", "m", NULL, NULL, 0, &gpx_flash_cfg_text_13_elements, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t gpx_flash_cfg_keys_14[] = { { CBOR_DOMAIN_CONFIG_GNSS, 55 } };
static const char *const gpx_flash_cfg_text_14_element_prefix[] = { "X", "Y", "Z" };
static const cbor_meta_elements_t gpx_flash_cfg_text_14_elements = { NULL, 0, NULL, 0, gpx_flash_cfg_text_14_element_prefix, 3, NULL, 0 };
static const cbor_field_meta_t gpx_flash_cfg_text_14 = { "offset from Sensor Frame origin to GNSS2 antenna.", "m", NULL, NULL, 0, &gpx_flash_cfg_text_14_elements, NULL, -1, 0.0, 0.0 };
static const cbor_field_meta_t gpx_flash_cfg_text_15 = { "(see eRTKConfigBits) [0xedcba](a=[POS=0x2,COMP=0x4], baseOut{G1(b=Ubx,c=Rtcm)/G2(d=Ubx,e=Rtcm)=[S0=0x1,S1=0x2,S2=0x4,USB=0x8]})", NULL, NULL, NULL, CBOR_FIELD_HEX, NULL, NULL, -1, 0.0, 0.0 };
static const cbor_member_key_t gpx_flash_cfg_keys_16[] = { { CBOR_DOMAIN_CONFIG_GNSS, 60 } };
static const char *const gpx_flash_cfg_text_16_units[] = { "deg", "deg", "m" };
static const char *const gpx_flash_cfg_text_16_element_suffix[] = { "latitude", "longitude", "ellipsoid altitude" };
static const cbor_meta_elements_t gpx_flash_cfg_text_16_elements = { NULL, 0, gpx_flash_cfg_text_16_units, 3, NULL, 0, gpx_flash_cfg_text_16_element_suffix, 3 };
static const cbor_field_meta_t gpx_flash_cfg_text_16 = { "Reference for north east down (NED) calculations", "deg", NULL, NULL, CBOR_FIELD_LOCK_UNITS, &gpx_flash_cfg_text_16_elements, NULL, 8, 0.0, 0.0 };

static const cbor_member_t gpx_flash_cfg_members[] = {
    { MEMBER(gpx_flash_cfg_t, sysCfgBits), NULL, &gpx_flash_cfg_text_0, 0 },
    { MEMBER(gpx_flash_cfg_t, debug), gpx_flash_cfg_keys_1, &gpx_flash_cfg_text_1, 1 },
    { MEMBER(gpx_flash_cfg_t, ser0BaudRate), gpx_flash_cfg_keys_2, &gpx_flash_cfg_text_2, 1 },
    { MEMBER(gpx_flash_cfg_t, ser1BaudRate), gpx_flash_cfg_keys_3, &gpx_flash_cfg_text_3, 1 },
    { MEMBER(gpx_flash_cfg_t, ser2BaudRate), gpx_flash_cfg_keys_4, &gpx_flash_cfg_text_4, 1 },
    { MEMBER(gpx_flash_cfg_t, startupGnssDtMs), gpx_flash_cfg_keys_5, NULL, 1 },
    { MEMBER(gpx_flash_cfg_t, gnssTimeSyncPeriodMs), gpx_flash_cfg_keys_6, NULL, 1 },
    { MEMBER(gpx_flash_cfg_t, gnssTimeUserDelay), gpx_flash_cfg_keys_7, NULL, 1 },
    { MEMBER(gpx_flash_cfg_t, gnssSatSigConst), gpx_flash_cfg_keys_8, NULL, 1 },
    { MEMBER(gpx_flash_cfg_t, gnssMinimumElevation), gpx_flash_cfg_keys_9, NULL, 1 },
    { MEMBER(gpx_flash_cfg_t, gnssCn0Minimum), gpx_flash_cfg_keys_10, NULL, 1 },
    { MEMBER(gpx_flash_cfg_t, gnssRtkCn0DynMinOffset), gpx_flash_cfg_keys_11, NULL, 1 },
    { MEMBER(gpx_flash_cfg_t, dynamicModel), gpx_flash_cfg_keys_12, NULL, 1 },
    { MEMBER(gpx_flash_cfg_t, gnss1AntOffset), gpx_flash_cfg_keys_13, &gpx_flash_cfg_text_13, 1 },
    { MEMBER(gpx_flash_cfg_t, gnss2AntOffset), gpx_flash_cfg_keys_14, &gpx_flash_cfg_text_14, 1 },
    { MEMBER(gpx_flash_cfg_t, RTKCfgBits), NULL, &gpx_flash_cfg_text_15, 0 },
    { MEMBER(gpx_flash_cfg_t, refLla), gpx_flash_cfg_keys_16, &gpx_flash_cfg_text_16, 1 },
};

/**
 * @brief The members of the struct a data set carries that hold CBOR keys.
 * @param did    data set ID
 * @param count  receives the number of entries
 * @return the entries, or NULL for a data set whose struct holds no key
 */
const cbor_member_t* cbor_registry_members(uint32_t did, size_t* count)
{
    switch (did)
    {
        case DID_FLASH_CONFIG:
            *count = sizeof(imx_flash_cfg_members) / sizeof(imx_flash_cfg_members[0]);
            return imx_flash_cfg_members;
        case DID_CAN_CONFIG:
            *count = sizeof(imx_can_members) / sizeof(imx_can_members[0]);
            return imx_can_members;
        case DID_GPX_FLASH_CFG:
            *count = sizeof(gpx_flash_cfg_members) / sizeof(gpx_flash_cfg_members[0]);
            return gpx_flash_cfg_members;
        default:
            *count = 0;
            return NULL;
    }
}
