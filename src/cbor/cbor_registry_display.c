/**
 * @file cbor_registry_display.c
 * @brief The description of each struct member that holds CBOR keys, and the lookup by data set.
 *
 * Generated from the CBOR key registry by is-common scripts/cbor_registry.py -- do not edit.
 *
 * @copyright Copyright (c) 2026 Inertial Sense, Inc.
 */

#include "cbor/cbor_registry_display.h"

static const char* const imx_flash_cfg_docs_0[] = {"Nav filter (system output data) update period set on startup. 1ms min (1KHz max)."};
static const char* const imx_flash_cfg_units_0[] = {"ms"};
static const char* const imx_flash_cfg_docs_1[] = {"IMU output data rate set on startup (see eImuOdr): 1=2kHz, 2=1kHz, 3=500Hz, 4=250Hz, 5=125Hz, 6=62.5Hz, 7=31.25Hz, 8=15.625Hz, 9=4kHz, 10=8kHz. 0 disables sensor/IMU sampling."};
static const char* const imx_flash_cfg_docs_2[] = {"AutobaudOff [0x1=Ser0, 0x2=Ser1], 0x4=AutoMagRecal, 0x8=DisableMagDecEst, 0x10=DisableLeds, 0x100=1AxisMagRecal, FusionOff [0x1000=Mag, 0x2000=Baro, 0x4000=GNSS], 0x10000=enZeroVel, 0x100000=enNavStrobeOutput"};
static const char* const imx_flash_cfg_docs_3[] = {"Hardware platform (IMX carrier board, i.e. RUG, EVB, IG) configuration bits (see ePlatformConfig)"};
static const char* const imx_flash_cfg_docs_4[] = {"Internal diagnostics settings."};
static const char* const imx_flash_cfg_docs_5[] = {"Roll rotation from INS Sensor Frame to Intermediate Output Frame.  Order applied: yaw, pitch, roll.", "Pitch rotation from INS Sensor Frame to Intermediate Output Frame.  Order applied: yaw, pitch, roll.", "Yaw rotation from INS Sensor Frame to Intermediate Output Frame.  Order applied: yaw, pitch, roll."};
static const char* const imx_flash_cfg_units_5[] = {"rad"};
static const char* const imx_flash_cfg_docs_6[] = {"X offset from Intermediate Output Frame to INS Output Frame.  INS rotation is applied before this.", "Y offset from Intermediate Output Frame to INS Output Frame.  INS rotation is applied before this.", "Z offset from Intermediate Output Frame to INS Output Frame.  INS rotation is applied before this."};
static const char* const imx_flash_cfg_units_6[] = {"m"};
static const char* const imx_flash_cfg_docs_7[] = {"Reference for north east down (NED) calculations latitude", "Reference for north east down (NED) calculations longitude", "Reference for north east down (NED) calculations ellipsoid altitude"};
static const char* const imx_flash_cfg_units_7[] = {"deg", "deg", "m"};
static const char* const imx_flash_cfg_docs_8[] = {"0:port, 2:stationary, 3:walk, 4:ground vehicle, 5:sea, 6:air<1g, 7:air<2g, 8:air<4g, 9:wrist"};
static const char* const imx_flash_cfg_docs_9[] = {"Time without any position, velocity, or wheel/kinematic aiding after which the INS drops from NAV to AHRS mode.  0 = never time out."};
static const char* const imx_flash_cfg_units_9[] = {"s"};
static const char* const imx_flash_cfg_docs_10[] = {"Distance between current and last LLA that triggers an update of lastLLA)"};
static const char* const imx_flash_cfg_units_10[] = {"m"};
static const char* const imx_flash_cfg_docs_11[] = {"Roll, pitch, yaw rotation from INS Sensor Frame to Intermediate Output Frame.  Order applied: heading, pitch, roll."};
static const char* const imx_flash_cfg_units_11[] = {"rad"};
static const char* const imx_flash_cfg_docs_12[] = {"X,Y,Z offset from Intermediate Output Frame to INS Output Frame.  INS rotation is applied before this."};
static const char* const imx_flash_cfg_units_12[] = {"m"};
static const char* const imx_flash_cfg_docs_13[] = {"IMU shock rejection options (see eImuShockOptions)."};
static const char* const imx_flash_cfg_docs_14[] = {"IMU shock detection latency.  Time used for EKF rewind to prevent shock from influencing EKF estimates."};
static const char* const imx_flash_cfg_units_14[] = {"ms"};
static const char* const imx_flash_cfg_docs_15[] = {"IMU shock rejection latch time.  Time required following detected end of shock to disable shock rejection."};
static const char* const imx_flash_cfg_units_15[] = {"ms"};
static const char* const imx_flash_cfg_docs_16[] = {"IMU shock detection. Min acceleration difference between the 3 IMUs to detect start of a shock."};
static const char* const imx_flash_cfg_units_16[] = {"m/s^2"};
static const char* const imx_flash_cfg_docs_17[] = {"IMU shock detection. Max acceleration difference between the 3 IMUs within the latch time to detect end of a shock."};
static const char* const imx_flash_cfg_units_17[] = {"m/s^2"};
static const char* const imx_flash_cfg_docs_18[] = {"IMU shock detection. Min angular rate difference between the 3 IMUs to detect start of a shock."};
static const char* const imx_flash_cfg_units_18[] = {"deg/s"};
static const char* const imx_flash_cfg_docs_19[] = {"IMU shock detection. Max angular rate difference between the 3 IMUs within the latch time to detect end of a shock."};
static const char* const imx_flash_cfg_units_19[] = {"deg/s"};
static const char* const imx_flash_cfg_docs_20[] = {"Gyr FS (deg/s) 0x7:[0=250, 1=500, 2=1000, 3=2000, 4=4000], Acc FS 0x30:[0=2g, 1=4g, 2=8g, 3=16g], Gyr DLPF (Hz) 0x0F00:[0=250, 1=184, 2=92, 3=41, 4=20, 5=10, 6=5], Acc DLPF (Hz) 0xF000:[0=218, 1=218, 2=99, 3=45, 4=21, 5=10, 6=5], "};
static const char* const imx_flash_cfg_docs_21[] = {"IMU gyro rejection threshold."};
static const char* const imx_flash_cfg_docs_22[] = {"IMU gyro rejection threshold."};
static const char* const imx_flash_cfg_docs_23[] = {"Magnetometer interference sensitivity threshold. Typical range is 2-10 (3 default) and 1000 to disable mag interference detection."};
static const char* const imx_flash_cfg_docs_24[] = {"Magnetometer calibration quality sensitivity threshold. Typical range is 10-20 (10 default) and 1000 to disable mag calibration quality check, forcing it to be always good."};
static const char* const imx_flash_cfg_docs_25[] = {"Magnetic north declination (heading offset from true north)"};
static const char* const imx_flash_cfg_units_25[] = {"rad"};
static const char* const imx_flash_cfg_docs_26[] = {"Euler angles describing the rotation from imu (body) to the wheel frame (center of the non-steering axle)"};
static const char* const imx_flash_cfg_units_26[] = {"rad"};
static const char* const imx_flash_cfg_docs_27[] = {"Standard deviation of Euler angles describing the rotation from imu (body) to the wheel frame (center of the non-steering axle)"};
static const char* const imx_flash_cfg_units_27[] = {"rad"};
static const char* const imx_flash_cfg_docs_28[] = {"Translation from the imu (body) to the wheel frame origin (center of the non-steering axle), expressed in the imu (body) frame"};
static const char* const imx_flash_cfg_units_28[] = {"m"};
static const char* const imx_flash_cfg_docs_29[] = {"Standard deviation of translation from the imu (body) to the wheel frame origin (center of the non-steering axle), expressed in the imu (body) frame"};
static const char* const imx_flash_cfg_units_29[] = {"m"};
static const char* const imx_flash_cfg_docs_30[] = {"Distance between the left and right wheels"};
static const char* const imx_flash_cfg_units_30[] = {"m"};
static const char* const imx_flash_cfg_docs_31[] = {"Wheel radius"};
static const char* const imx_flash_cfg_units_31[] = {"m"};
static const char* const imx_flash_cfg_docs_32[] = {"Wheel encoder config bits: 0x1 enable encoders, 0x2 kinematic constraints"};
static const char* const imx_flash_cfg_docs_33[] = {"Serial port 0 baud rate"};
static const char* const imx_flash_cfg_units_33[] = {"bps"};
static const char* const imx_flash_cfg_docs_34[] = {"Serial port 1 baud rate"};
static const char* const imx_flash_cfg_units_34[] = {"bps"};
static const char* const imx_flash_cfg_docs_35[] = {"Serial port 2 baud rate"};
static const char* const imx_flash_cfg_units_35[] = {"bps"};
static const char* const imx_flash_cfg_docs_36[] = {"High-g accel FS 0x7:[0=disabled, 1=32g, 2=64g, 3=128g, 4=256g, 7=max], IMU 1-5 disable 0x1F00 (see enum eSensorConfig2)"};
static const char* const imx_flash_cfg_docs_37[] = {"(see enum eIoConfig)"};
static const char* const imx_flash_cfg_docs_38[] = {"GNSS2 PPS/Strobe configuration. (see enum eIoConfig2)"};
static const char* const imx_flash_cfg_docs_39[] = {"GNSS measurement (system input data) update period in milliseconds set on startup. 200ms minimum (5Hz max)."};
static const char* const imx_flash_cfg_units_39[] = {"ms"};
static const char* const imx_flash_cfg_docs_40[] = {"GNSS time synchronization pulse period."};
static const char* const imx_flash_cfg_units_40[] = {"ms"};
static const char* const imx_flash_cfg_docs_41[] = {"User defined delay for GNSS time.  This parameter can be used to account for GNSS antenna cable delay."};
static const char* const imx_flash_cfg_units_41[] = {"s"};
static const char* const imx_flash_cfg_docs_42[] = {"GNSS constellations used. 0x0003=GPS, 0x000C=QZSS, 0x0030=Galileo, 0x00C0=Beidou, 0x0300=GLONASS, 0x1000=SBAS (see eGnssSatSigConst)"};
static const char* const imx_flash_cfg_docs_43[] = {"GNSS minimum elevation of a satellite above the horizon to be used in the solution."};
static const char* const imx_flash_cfg_units_43[] = {"rad"};
static const char* const imx_flash_cfg_docs_44[] = {"GNSS CN0 absolute minimum threshold for signals used in the RTK solution and in the GNSS receivers' own position solutions (not NovAtel). 0 leaves the receivers' own limits."};
static const char* const imx_flash_cfg_units_44[] = {"dBHz"};
static const char* const imx_flash_cfg_docs_45[] = {"GNSS CN0 dynamic minimum threshold offset below max CN0 across all satellites. Used to filter signals used in the RTK solution only. To disable, set gnssRtkCn0DynMinOffset to zero and increase gnssCn0Minimum."};
static const char* const imx_flash_cfg_units_45[] = {"dBHz"};
static const char* const imx_flash_cfg_docs_46[] = {"X offset from Sensor Frame origin to GNSS1 antenna.", "Y offset from Sensor Frame origin to GNSS1 antenna.", "Z offset from Sensor Frame origin to GNSS1 antenna."};
static const char* const imx_flash_cfg_units_46[] = {"m"};
static const char* const imx_flash_cfg_docs_47[] = {"X offset from Sensor Frame origin to GNSS2 antenna.", "Y offset from Sensor Frame origin to GNSS2 antenna.", "Z offset from Sensor Frame origin to GNSS2 antenna."};
static const char* const imx_flash_cfg_units_47[] = {"m"};
static const char* const imx_flash_cfg_docs_48[] = {"(see eRTKConfigBits) [0xedcba](a=[POS=0x2,COMP=0x4], baseOut{G1(b=Ubx,c=Rtcm)/G2(d=Ubx,e=Rtcm)=[S0=0x1,S1=0x2,S2=0x4,USB=0x8]})"};
static const char* const imx_flash_cfg_docs_49[] = {"Last known position (Aids GNSS startup) latitude", "Last known position (Aids GNSS startup) longitude", "Last known position (Aids GNSS startup) ellipsoid altitude"};
static const char* const imx_flash_cfg_units_49[] = {"deg", "deg", "m"};
static const char* const imx_flash_cfg_docs_50[] = {"Last LLA update time since Sunday morning"};
static const char* const imx_flash_cfg_units_50[] = {"ms"};
static const char* const imx_flash_cfg_docs_51[] = {"Last LLA update Weeks since Jan 6, 1980"};
static const char* const imx_flash_cfg_units_51[] = {"week"};

static const cbor_display_field_t imx_flash_cfg_fields[] =
{
    {(uint32_t)offsetof(nvm_flash_cfg_t, startupNavDtMs), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->startupNavDtMs), imx_flash_cfg_docs_0, imx_flash_cfg_units_0, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, startupImuOdr), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->startupImuOdr), imx_flash_cfg_docs_1, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, sysCfgBits), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->sysCfgBits), imx_flash_cfg_docs_2, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, platformConfig), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->platformConfig), imx_flash_cfg_docs_3, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, debug), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->debug), imx_flash_cfg_docs_4, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, insRotation), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->insRotation), imx_flash_cfg_docs_5, imx_flash_cfg_units_5, NULL, 3, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, insOffset), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->insOffset), imx_flash_cfg_docs_6, imx_flash_cfg_units_6, NULL, 3, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, refLla), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->refLla), imx_flash_cfg_docs_7, imx_flash_cfg_units_7, NULL, 3, 3, CBOR_DISPLAY_LOCK_UNITS, 8},
    {(uint32_t)offsetof(nvm_flash_cfg_t, dynamicModel), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->dynamicModel), imx_flash_cfg_docs_8, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, deadReckoningTimeout), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->deadReckoningTimeout), imx_flash_cfg_docs_9, imx_flash_cfg_units_9, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, lastLlaUpdateDistance), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->lastLlaUpdateDistance), imx_flash_cfg_docs_10, imx_flash_cfg_units_10, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, zeroVelRotation), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->zeroVelRotation), imx_flash_cfg_docs_11, imx_flash_cfg_units_11, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, zeroVelOffset), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->zeroVelOffset), imx_flash_cfg_docs_12, imx_flash_cfg_units_12, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, imuShockOptions), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->imuShockOptions), imx_flash_cfg_docs_13, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, imuShockDetectLatencyMs), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->imuShockDetectLatencyMs), imx_flash_cfg_docs_14, imx_flash_cfg_units_14, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, imuShockRejectLatchMs), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->imuShockRejectLatchMs), imx_flash_cfg_docs_15, imx_flash_cfg_units_15, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, imuShockDeltaAccHighThreshold), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->imuShockDeltaAccHighThreshold), imx_flash_cfg_docs_16, imx_flash_cfg_units_16, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, imuShockDeltaAccLowThreshold), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->imuShockDeltaAccLowThreshold), imx_flash_cfg_docs_17, imx_flash_cfg_units_17, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, imuShockDeltaGyroHighThreshold), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->imuShockDeltaGyroHighThreshold), imx_flash_cfg_docs_18, imx_flash_cfg_units_18, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, imuShockDeltaGyroLowThreshold), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->imuShockDeltaGyroLowThreshold), imx_flash_cfg_docs_19, imx_flash_cfg_units_19, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, sensorConfig), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->sensorConfig), imx_flash_cfg_docs_20, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, imuRejectThreshGyroLow), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->imuRejectThreshGyroLow), imx_flash_cfg_docs_21, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, imuRejectThreshGyroHigh), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->imuRejectThreshGyroHigh), imx_flash_cfg_docs_22, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, magInterferenceThreshold), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->magInterferenceThreshold), imx_flash_cfg_docs_23, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, magCalibrationQualityThreshold), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->magCalibrationQualityThreshold), imx_flash_cfg_docs_24, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, magDeclination), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->magDeclination), imx_flash_cfg_docs_25, imx_flash_cfg_units_25, NULL, 1, 1, 0, 2},
    {(uint32_t)offsetof(nvm_flash_cfg_t, wheelConfig.transform.e_b2w), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->wheelConfig.transform.e_b2w), imx_flash_cfg_docs_26, imx_flash_cfg_units_26, "rad", 1, 1, 0, 2},
    {(uint32_t)offsetof(nvm_flash_cfg_t, wheelConfig.transform.e_b2w_sigma), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->wheelConfig.transform.e_b2w_sigma), imx_flash_cfg_docs_27, imx_flash_cfg_units_27, "rad", 1, 1, 0, 2},
    {(uint32_t)offsetof(nvm_flash_cfg_t, wheelConfig.transform.t_b2w), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->wheelConfig.transform.t_b2w), imx_flash_cfg_docs_28, imx_flash_cfg_units_28, NULL, 1, 1, 0, 3},
    {(uint32_t)offsetof(nvm_flash_cfg_t, wheelConfig.transform.t_b2w_sigma), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->wheelConfig.transform.t_b2w_sigma), imx_flash_cfg_docs_29, imx_flash_cfg_units_29, NULL, 1, 1, 0, 3},
    {(uint32_t)offsetof(nvm_flash_cfg_t, wheelConfig.track_width), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->wheelConfig.track_width), imx_flash_cfg_docs_30, imx_flash_cfg_units_30, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, wheelConfig.radius), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->wheelConfig.radius), imx_flash_cfg_docs_31, imx_flash_cfg_units_31, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, wheelConfig.bits), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->wheelConfig.bits), imx_flash_cfg_docs_32, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, ser0BaudRate), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->ser0BaudRate), imx_flash_cfg_docs_33, imx_flash_cfg_units_33, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, ser1BaudRate), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->ser1BaudRate), imx_flash_cfg_docs_34, imx_flash_cfg_units_34, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, ser2BaudRate), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->ser2BaudRate), imx_flash_cfg_docs_35, imx_flash_cfg_units_35, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, sensorConfig2), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->sensorConfig2), imx_flash_cfg_docs_36, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, ioConfig), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->ioConfig), imx_flash_cfg_docs_37, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, ioConfig2), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->ioConfig2), imx_flash_cfg_docs_38, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, startupGnssDtMs), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->startupGnssDtMs), imx_flash_cfg_docs_39, imx_flash_cfg_units_39, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, gnssTimeSyncPeriodMs), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->gnssTimeSyncPeriodMs), imx_flash_cfg_docs_40, imx_flash_cfg_units_40, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, gnssTimeUserDelay), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->gnssTimeUserDelay), imx_flash_cfg_docs_41, imx_flash_cfg_units_41, NULL, 1, 1, 0, 3},
    {(uint32_t)offsetof(nvm_flash_cfg_t, gnssSatSigConst), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->gnssSatSigConst), imx_flash_cfg_docs_42, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, gnssMinimumElevation), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->gnssMinimumElevation), imx_flash_cfg_docs_43, imx_flash_cfg_units_43, NULL, 1, 1, 0, 1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, gnssCn0Minimum), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->gnssCn0Minimum), imx_flash_cfg_docs_44, imx_flash_cfg_units_44, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, gnssRtkCn0DynMinOffset), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->gnssRtkCn0DynMinOffset), imx_flash_cfg_docs_45, imx_flash_cfg_units_45, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, gnss1AntOffset), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->gnss1AntOffset), imx_flash_cfg_docs_46, imx_flash_cfg_units_46, NULL, 3, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, gnss2AntOffset), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->gnss2AntOffset), imx_flash_cfg_docs_47, imx_flash_cfg_units_47, NULL, 3, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, RTKCfgBits), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->RTKCfgBits), imx_flash_cfg_docs_48, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, lastLla), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->lastLla), imx_flash_cfg_docs_49, imx_flash_cfg_units_49, NULL, 3, 3, CBOR_DISPLAY_READ_ONLY | CBOR_DISPLAY_LOCK_UNITS, 8},
    {(uint32_t)offsetof(nvm_flash_cfg_t, lastLlaTimeOfWeekMs), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->lastLlaTimeOfWeekMs), imx_flash_cfg_docs_50, imx_flash_cfg_units_50, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(nvm_flash_cfg_t, lastLlaWeek), (uint32_t)sizeof(((nvm_flash_cfg_t*)0)->lastLlaWeek), imx_flash_cfg_docs_51, imx_flash_cfg_units_51, NULL, 1, 1, 0, -1},
};

static const char* const imx_can_docs_0[] = {"CAN baud rate and mode (displayed/entered as hex). Bits 14:0 = baud rate in kbps (e.g. 0x01F4 = 500 kbps, see can_baudrate_t). Bit 15 (0x8000) = CAN-FD enable on capable hardware (IMX-6, GPX-1); e.g. 0x81F4 = 500 kbps with FD enabled."};
static const char* const imx_can_docs_1[] = {"CAN Receive Address"};
static const char* const imx_can_docs_2[] = {"Period multiplier for INS time"};
static const char* const imx_can_docs_3[] = {"Perid multiplier for INS status"};
static const char* const imx_can_docs_4[] = {"Period multiplier for INS Euler angles"};
static const char* const imx_can_docs_5[] = {"Period multiplier for INS quaternion"};
static const char* const imx_can_docs_6[] = {"Period multiplier for INS quaternion"};
static const char* const imx_can_docs_7[] = {"Period multiplier for INS velocity"};
static const char* const imx_can_docs_8[] = {"Period multiplier for INS velocity"};
static const char* const imx_can_docs_9[] = {"Period multiplier for INS latitude"};
static const char* const imx_can_docs_10[] = {"Period multiplier for INS longitude"};
static const char* const imx_can_docs_11[] = {"Period multiplier for INS altitude"};
static const char* const imx_can_docs_12[] = {"Period multiplier for INS north east"};
static const char* const imx_can_docs_13[] = {"Period multiplier for INS down"};
static const char* const imx_can_docs_14[] = {"Period multiplier for INS ECEF X"};
static const char* const imx_can_docs_15[] = {"Period multiplier for INS ECEF Y"};
static const char* const imx_can_docs_16[] = {"Period multiplier for INS ECEF Z"};
static const char* const imx_can_docs_17[] = {"Period multiplier for INS MSL"};
static const char* const imx_can_docs_18[] = {"Period multiplier for INS preintegrated PX"};
static const char* const imx_can_docs_19[] = {"Period multiplier for INS preintegrated QY"};
static const char* const imx_can_docs_20[] = {"Period multiplier for INS preintegrated RZ"};
static const char* const imx_can_docs_21[] = {"Period multiplier for INS dual PX"};
static const char* const imx_can_docs_22[] = {"Period multiplier for INS dual QY"};
static const char* const imx_can_docs_23[] = {"Period multiplier for INS dual RZ"};
static const char* const imx_can_docs_24[] = {"Period multiplier for GNSS1 position"};
static const char* const imx_can_docs_25[] = {"Period multiplier for GNSS2 position"};
static const char* const imx_can_docs_26[] = {"Period multiplier for GNSS1 RTK position relative"};
static const char* const imx_can_docs_27[] = {"Period multiplier for GNSS2 RTK compass relative"};
static const char* const imx_can_docs_28[] = {"Period multiplier for roll rate"};
static const char* const imx_can_docs_29[] = {"Address for INS time"};
static const char* const imx_can_docs_30[] = {"Address for INS Status"};
static const char* const imx_can_docs_31[] = {"Address for INS Euler Angles"};
static const char* const imx_can_docs_32[] = {"Address for INS Quaternion"};
static const char* const imx_can_docs_33[] = {"Address for INS Quaternion"};
static const char* const imx_can_docs_34[] = {"Address for INS Velocity"};
static const char* const imx_can_docs_35[] = {"Address for INS Velocity"};
static const char* const imx_can_docs_36[] = {"Address for INS Latitude"};
static const char* const imx_can_docs_37[] = {"Address for INS Longitude"};
static const char* const imx_can_docs_38[] = {"Address for INS Altitude"};
static const char* const imx_can_docs_39[] = {"Address for INS North/East"};
static const char* const imx_can_docs_40[] = {"Addres for INS Down"};
static const char* const imx_can_docs_41[] = {"Address for ECEF X"};
static const char* const imx_can_docs_42[] = {"Address for ECEF Y"};
static const char* const imx_can_docs_43[] = {"Address for ECEF Z"};
static const char* const imx_can_docs_44[] = {"Address for Mean Sea Level"};
static const char* const imx_can_docs_45[] = {"Address for INS preintegrated IMU PX"};
static const char* const imx_can_docs_46[] = {"Address for INS preintegrated IMU QY"};
static const char* const imx_can_docs_47[] = {"Address for INS preintegrated IMU RZ"};
static const char* const imx_can_docs_48[] = {"Address for dual IMU PX"};
static const char* const imx_can_docs_49[] = {"Address for INS dual IMU QY"};
static const char* const imx_can_docs_50[] = {"Address for INS dual IMU RZ"};
static const char* const imx_can_docs_51[] = {"Address for GNSS1_POS"};
static const char* const imx_can_docs_52[] = {"Address for GNSS2 POS"};
static const char* const imx_can_docs_53[] = {"Adress for GNSS1 RTK POS REL"};
static const char* const imx_can_docs_54[] = {"Address for GNSS2 RTK CMP REL"};
static const char* const imx_can_docs_55[] = {"Address for Roll Rate"};

static const cbor_display_field_t imx_can_fields[] =
{
    {(uint32_t)offsetof(can_config_t, can_setting), (uint32_t)sizeof(((can_config_t*)0)->can_setting), imx_can_docs_0, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_receive_address), (uint32_t)sizeof(((can_config_t*)0)->can_receive_address), imx_can_docs_1, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[0]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[0]), imx_can_docs_2, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[1]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[1]), imx_can_docs_3, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[2]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[2]), imx_can_docs_4, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[3]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[3]), imx_can_docs_5, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[4]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[4]), imx_can_docs_6, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[5]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[5]), imx_can_docs_7, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[6]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[6]), imx_can_docs_8, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[7]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[7]), imx_can_docs_9, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[8]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[8]), imx_can_docs_10, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[9]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[9]), imx_can_docs_11, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[10]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[10]), imx_can_docs_12, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[11]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[11]), imx_can_docs_13, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[12]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[12]), imx_can_docs_14, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[13]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[13]), imx_can_docs_15, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[14]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[14]), imx_can_docs_16, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[15]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[15]), imx_can_docs_17, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[16]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[16]), imx_can_docs_18, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[17]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[17]), imx_can_docs_19, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[18]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[18]), imx_can_docs_20, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[19]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[19]), imx_can_docs_21, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[20]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[20]), imx_can_docs_22, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[21]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[21]), imx_can_docs_23, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[22]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[22]), imx_can_docs_24, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[23]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[23]), imx_can_docs_25, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[24]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[24]), imx_can_docs_26, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[25]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[25]), imx_can_docs_27, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_period_mult[26]), (uint32_t)sizeof(((can_config_t*)0)->can_period_mult[26]), imx_can_docs_28, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[0]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[0]), imx_can_docs_29, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[1]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[1]), imx_can_docs_30, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[2]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[2]), imx_can_docs_31, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[3]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[3]), imx_can_docs_32, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[4]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[4]), imx_can_docs_33, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[5]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[5]), imx_can_docs_34, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[6]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[6]), imx_can_docs_35, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[7]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[7]), imx_can_docs_36, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[8]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[8]), imx_can_docs_37, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[9]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[9]), imx_can_docs_38, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[10]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[10]), imx_can_docs_39, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[11]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[11]), imx_can_docs_40, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[12]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[12]), imx_can_docs_41, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[13]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[13]), imx_can_docs_42, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[14]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[14]), imx_can_docs_43, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[15]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[15]), imx_can_docs_44, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[16]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[16]), imx_can_docs_45, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[17]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[17]), imx_can_docs_46, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[18]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[18]), imx_can_docs_47, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[19]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[19]), imx_can_docs_48, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[20]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[20]), imx_can_docs_49, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[21]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[21]), imx_can_docs_50, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[22]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[22]), imx_can_docs_51, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[23]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[23]), imx_can_docs_52, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[24]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[24]), imx_can_docs_53, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[25]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[25]), imx_can_docs_54, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(can_config_t, can_transmit_address[26]), (uint32_t)sizeof(((can_config_t*)0)->can_transmit_address[26]), imx_can_docs_55, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
};

static const char* const gpx_flash_cfg_docs_0[] = {"System configuration bits (see eGpxSysConfigBits): 0x1=disable VCC_RF, 0x2=ext aiding latency timing, brownout reset threshold"};
static const char* const gpx_flash_cfg_docs_1[] = {"Reserved"};
static const char* const gpx_flash_cfg_docs_2[] = {"Serial port 0 baud rate"};
static const char* const gpx_flash_cfg_units_2[] = {"bps"};
static const char* const gpx_flash_cfg_docs_3[] = {"Serial port 1 baud rate"};
static const char* const gpx_flash_cfg_units_3[] = {"bps"};
static const char* const gpx_flash_cfg_docs_4[] = {"Serial port 2 baud rate"};
static const char* const gpx_flash_cfg_units_4[] = {"bps"};
static const char* const gpx_flash_cfg_docs_5[] = {"GNSS measurement (system input data) update period in milliseconds set on startup. 200ms minimum (5Hz max)."};
static const char* const gpx_flash_cfg_units_5[] = {"ms"};
static const char* const gpx_flash_cfg_docs_6[] = {"GNSS time synchronization pulse period."};
static const char* const gpx_flash_cfg_units_6[] = {"ms"};
static const char* const gpx_flash_cfg_docs_7[] = {"User defined delay for GNSS time.  This parameter can be used to account for GNSS antenna cable delay."};
static const char* const gpx_flash_cfg_units_7[] = {"s"};
static const char* const gpx_flash_cfg_docs_8[] = {"GNSS constellations used. 0x0003=GPS, 0x000C=QZSS, 0x0030=Galileo, 0x00C0=Beidou, 0x0300=GLONASS, 0x1000=SBAS (see eGnssSatSigConst)"};
static const char* const gpx_flash_cfg_docs_9[] = {"GNSS minimum elevation of a satellite above the horizon to be used in the solution."};
static const char* const gpx_flash_cfg_units_9[] = {"rad"};
static const char* const gpx_flash_cfg_docs_10[] = {"GNSS CN0 absolute minimum threshold for signals used in the RTK solution and in the GNSS receivers' own position solutions (not NovAtel). 0 leaves the receivers' own limits."};
static const char* const gpx_flash_cfg_units_10[] = {"dBHz"};
static const char* const gpx_flash_cfg_docs_11[] = {"GNSS CN0 dynamic minimum threshold offset below max CN0 across all satellites. Used to filter signals used in the RTK solution only. To disable, set gnssRtkCn0DynMinOffset to zero and increase gnssCn0Minimum."};
static const char* const gpx_flash_cfg_units_11[] = {"dBHz"};
static const char* const gpx_flash_cfg_docs_12[] = {"0:port, 2:stationary, 3:walk, 4:ground vehicle, 5:sea, 6:air<1g, 7:air<2g, 8:air<4g, 9:wrist"};
static const char* const gpx_flash_cfg_docs_13[] = {"X offset from Sensor Frame origin to GNSS1 antenna.", "Y offset from Sensor Frame origin to GNSS1 antenna.", "Z offset from Sensor Frame origin to GNSS1 antenna."};
static const char* const gpx_flash_cfg_units_13[] = {"m"};
static const char* const gpx_flash_cfg_docs_14[] = {"X offset from Sensor Frame origin to GNSS2 antenna.", "Y offset from Sensor Frame origin to GNSS2 antenna.", "Z offset from Sensor Frame origin to GNSS2 antenna."};
static const char* const gpx_flash_cfg_units_14[] = {"m"};
static const char* const gpx_flash_cfg_docs_15[] = {"(see eRTKConfigBits) [0xedcba](a=[POS=0x2,COMP=0x4], baseOut{G1(b=Ubx,c=Rtcm)/G2(d=Ubx,e=Rtcm)=[S0=0x1,S1=0x2,S2=0x4,USB=0x8]})"};
static const char* const gpx_flash_cfg_docs_16[] = {"Reference for north east down (NED) calculations latitude", "Reference for north east down (NED) calculations longitude", "Reference for north east down (NED) calculations ellipsoid altitude"};
static const char* const gpx_flash_cfg_units_16[] = {"deg", "deg", "m"};

static const cbor_display_field_t gpx_flash_cfg_fields[] =
{
    {(uint32_t)offsetof(gpx_flash_cfg_t, sysCfgBits), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->sysCfgBits), gpx_flash_cfg_docs_0, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, debug), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->debug), gpx_flash_cfg_docs_1, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, ser0BaudRate), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->ser0BaudRate), gpx_flash_cfg_docs_2, gpx_flash_cfg_units_2, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, ser1BaudRate), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->ser1BaudRate), gpx_flash_cfg_docs_3, gpx_flash_cfg_units_3, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, ser2BaudRate), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->ser2BaudRate), gpx_flash_cfg_docs_4, gpx_flash_cfg_units_4, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, startupGnssDtMs), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->startupGnssDtMs), gpx_flash_cfg_docs_5, gpx_flash_cfg_units_5, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, gnssTimeSyncPeriodMs), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->gnssTimeSyncPeriodMs), gpx_flash_cfg_docs_6, gpx_flash_cfg_units_6, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, gnssTimeUserDelay), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->gnssTimeUserDelay), gpx_flash_cfg_docs_7, gpx_flash_cfg_units_7, NULL, 1, 1, 0, 3},
    {(uint32_t)offsetof(gpx_flash_cfg_t, gnssSatSigConst), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->gnssSatSigConst), gpx_flash_cfg_docs_8, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, gnssMinimumElevation), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->gnssMinimumElevation), gpx_flash_cfg_docs_9, gpx_flash_cfg_units_9, NULL, 1, 1, 0, 1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, gnssCn0Minimum), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->gnssCn0Minimum), gpx_flash_cfg_docs_10, gpx_flash_cfg_units_10, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, gnssRtkCn0DynMinOffset), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->gnssRtkCn0DynMinOffset), gpx_flash_cfg_docs_11, gpx_flash_cfg_units_11, NULL, 1, 1, 0, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, dynamicModel), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->dynamicModel), gpx_flash_cfg_docs_12, NULL, NULL, 1, 0, 0, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, gnss1AntOffset), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->gnss1AntOffset), gpx_flash_cfg_docs_13, gpx_flash_cfg_units_13, NULL, 3, 1, 0, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, gnss2AntOffset), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->gnss2AntOffset), gpx_flash_cfg_docs_14, gpx_flash_cfg_units_14, NULL, 3, 1, 0, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, RTKCfgBits), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->RTKCfgBits), gpx_flash_cfg_docs_15, NULL, NULL, 1, 0, CBOR_DISPLAY_HEX, -1},
    {(uint32_t)offsetof(gpx_flash_cfg_t, refLla), (uint32_t)sizeof(((gpx_flash_cfg_t*)0)->refLla), gpx_flash_cfg_docs_16, gpx_flash_cfg_units_16, NULL, 3, 3, CBOR_DISPLAY_LOCK_UNITS, 8},
};

const cbor_display_field_t* cbor_display_fields(uint32_t did, size_t* count)
{
    switch (did)
    {
        case DID_FLASH_CONFIG:
            *count = sizeof(imx_flash_cfg_fields) / sizeof(imx_flash_cfg_fields[0]);
            return imx_flash_cfg_fields;
        case DID_CAN_CONFIG:
            *count = sizeof(imx_can_fields) / sizeof(imx_can_fields[0]);
            return imx_can_fields;
        case DID_GPX_FLASH_CFG:
            *count = sizeof(gpx_flash_cfg_fields) / sizeof(gpx_flash_cfg_fields[0]);
            return gpx_flash_cfg_fields;
        default:
            *count = 0;
            return NULL;
    }
}
