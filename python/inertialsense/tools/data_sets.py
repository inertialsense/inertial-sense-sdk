from enum import Enum, IntEnum

# Everything in this file comes from data_sets.h.
# This file needs to be kept in sync with data_sets.h

DID_NULL                        = 0
DID_DEV_INFO                    = 1
DID_SYS_FAULT                   = 2
DID_PIMU                        = 3
DID_INS_1                       = 4
DID_INS_2                       = 5
DID_GNSS1_RCVR_POS                = 6
DID_CONFIG                      = 7
DID_NMEA_BCAST_PERIOD           = 8
DID_RMC                         = 9
DID_SYS_PARAMS                  = 10
DID_SYS_SENSORS                 = 11
DID_FLASH_CONFIG                = 12
DID_GNSS1_POS                    = 13
DID_GNSS2_POS                    = 14
DID_GNSS1_SAT                    = 15
DID_GNSS2_SAT                    = 16
DID_GNSS1_VERSION                = 17
DID_GNSS2_VERSION                = 18
DID_MAG_CAL                     = 19
DID_IMUS                        = 20
DID_GNSS1_RTK_POS_REL            = 21
DID_GNSS1_RTK_POS_MISC           = 22
DID_FEATURE_BITS                = 23
DID_SENSORS_UCAL                = 24
DID_SENSORS_TCAL                = 25
DID_SENSORS_TC_BIAS             = 26
DID_UNUSED_27                   = 27
DID_SENSORS_ADC                 = 28
DID_SCOMP                       = 29
DID_GNSS1_VEL                    = 30
DID_GNSS2_VEL                    = 31
DID_HDW_PARAMS                  = 32
DID_NVR_MANAGE_USERPAGE         = 33
DID_NVR_USERPAGE_SN             = 34
DID_NVR_USERPAGE_G0             = 35
DID_NVR_USERPAGE_G1             = 36
DID_DEBUG_STRING                = 37
DID_RTOS_INFO                   = 38
DID_DEBUG_ARRAY                 = 39
DID_SENSORS_MCAL                = 40
DID_GNSS1_TIMESYNC              = 41
# DID_UNUSED                    = 42
# DID_UNUSED                    = 43
DID_CANFD_CONFIG                = 44
DID_SENSORS_ADC_SIGMA           = 46
DID_REFERENCE_MAGNETOMETER      = 47
DID_INL2_STATES                 = 48
DID_INL2_COVARIANCE_LD          = 49
DID_INL2_STATUS                 = 50
DID_INL2_MISC                   = 51
DID_MAGNETOMETER                = 52
DID_BAROMETER                   = 53
DID_GNSS1_RTK_POS                = 54
DID_UNUSED_55                   = 55
DID_COMMUNICATIONS_LOOPBACK     = 56
DID_IMUS_UNCAL                  = 57
DID_IMU                         = 58
DID_INL2_MAG_OBS_INFO           = 59
DID_GNSS_BASE_RAW                = 60
DID_GNSS_RTK_OPT                 = 61
DID_REFERENCE_PIMU              = 62
DID_MANUFACTURING_INFO          = 63
DID_BIT                         = 64
DID_INS_3                       = 65
DID_INS_4                       = 66
DID_INL2_VARIANCE               = 67
DID_STROBE_IN_TIME              = 68
DID_GNSS1_RAW                    = 69
DID_GNSS2_RAW                    = 70
DID_WHEEL_ENCODER               = 71
DID_DIAGNOSTIC_MESSAGE          = 72
DID_SURVEY_IN                   = 73
DID_EVB2                        = 74
DID_PORT_MONITOR                = 75
DID_RTK_STATE                   = 76
DID_RTK_PHASE_RESIDUAL          = 77
DID_RTK_CODE_RESIDUAL           = 78
DID_RTK_DEBUG                   = 79
DID_EVB_STATUS                  = 80
DID_EVB_CONFIG                  = 81
DID_EVB_DEBUG_ARRAY             = 82
DID_EVB_RTOS_INFO               = 83
# DID_UNUSED_84                 = 84
DID_IMU_MAG                     = 85
DID_PIMU_MAG                    = 86
DID_GROUND_VEHICLE              = 87
DID_POSITION_MEASUREMENT        = 88
DID_RTK_DEBUG_2                 = 89
DID_CAN_CONFIG                  = 90
DID_GNSS2_RTK_CMP_REL            = 91
DID_GNSS2_RTK_CMP_MISC           = 92
DID_EVB_DEV_INFO                = 93
DID_UNUSED_94                   = 94
DID_REFERENCE_IMU               = 95
DID_IMUS_RAW                    = 96
DID_IMU_RAW                     = 97

DID_MAG_CAL_COVERAGE            = 113
DID_EVB_LUNA_VELOCITY_CONTROL   = 114

DID_GPX_DEV_INFO                = 120
DID_GPX_FLASH_CFG               = 121
DID_GPX_RTOS_INFO               = 122
DID_GPX_STATUS                  = 123
DID_GPX_DEBUG_ARRAY             = 124
DID_GPX_BIT                     = 125
DID_GPX_RMC                     = 126
DID_GPX_PORT_MONITOR            = 127
DID_CBOR                        = 129
DID_GNSS1_STATUS                = 130
DID_GNSS2_STATUS                = 131

NUM_DIDS                        = 132


did_name_lookup = {
 DID_NULL : "null",
 DID_DEV_INFO : "devInfo",
 DID_SYS_FAULT : "sysFault",
 DID_IMUS : "imus",
 DID_INS_1 : "ins1",
 DID_INS_2 : "ins2",
 DID_GNSS1_RCVR_POS : "gnss1RcvrPos",
 DID_CONFIG : "config",
 DID_NMEA_BCAST_PERIOD : "nmeaBcastPeriod",
 DID_RMC : "rmc",
 DID_SYS_PARAMS : "sysParams",
 DID_SYS_SENSORS : "sysSensors",
 DID_FLASH_CONFIG : "flashCfg",
 DID_GNSS1_POS : "gnss1Pos",
 DID_GNSS2_POS : "gnss2Pos",
 DID_GNSS1_SAT : "gnss1Sat",
 DID_GNSS2_SAT : "gnss2Sat",
 DID_GNSS1_VERSION : "gnss1Version",
 DID_GNSS2_VERSION : "gnss2Version",
 DID_GNSS1_STATUS : "gnss1Status",
 DID_GNSS2_STATUS : "gnss2Status",
 DID_MAG_CAL : "magCal",
 DID_GNSS1_RTK_POS_REL : "gnss1RtkPosRel",
 DID_GNSS2_RTK_CMP_REL : "gnss2RtkCmpRel",
 DID_GNSS1_RTK_POS_MISC: "gnss1RtkPosMisc",
 DID_GNSS2_RTK_CMP_MISC: "gnss2RtkCmpMisc",
 DID_FEATURE_BITS : "featureBits",
 DID_SENSORS_UCAL : "sensorsUcal",
 DID_SENSORS_TCAL : "sensorsTcal",
 DID_SENSORS_MCAL : "sensorsMcal",
 DID_SENSORS_TC_BIAS : "sensorsTcBias",
 DID_SENSORS_ADC : "sensorsAdc",
 DID_SCOMP : "scomp",
 DID_GNSS1_VEL : "gnss1Vel",
 DID_GNSS2_VEL : "gnss2Vel",
 DID_HDW_PARAMS : "hdwParams",
 DID_NVR_MANAGE_USERPAGE : "nvrManageUserpage",
 DID_NVR_USERPAGE_SN : "nvrUserpageSn",
 DID_NVR_USERPAGE_G0 : "nvrUserpageG0",
 DID_NVR_USERPAGE_G1 : "nvrUserpageG1",
 DID_DEBUG_STRING : "debugString",
 DID_RTOS_INFO : "rtosInfo",
 DID_DEBUG_ARRAY : "debugArray",
 DID_SENSORS_ADC_SIGMA : "sensorsAdcSigma",
 DID_INL2_STATES : "inl2States",
 DID_INL2_COVARIANCE_LD : "inl2CovarianceLd",
 DID_INL2_STATUS : "inl2Status",
 DID_INL2_MISC : "inl2Misc",
 DID_MAGNETOMETER : "magnetometer",
 DID_BAROMETER : "barometer",
 DID_GNSS1_RTK_POS : "gnss1RtkPos",
 DID_COMMUNICATIONS_LOOPBACK : "communicationsLoopback",
 DID_IMUS_UNCAL : "imusUncal",
 DID_IMUS_RAW : "imusRaw",
 DID_IMU_RAW : "imuRaw",
 DID_PIMU : "pimu",
 DID_IMU : "imu",
 DID_INL2_MAG_OBS_INFO : "inl2MagObsInfo",
 DID_GNSS_BASE_RAW : "gnssBaseRaw",
 DID_GNSS_RTK_OPT : "gnssRtkOpt",
 DID_MANUFACTURING_INFO : "manufacturingInfo",
 DID_BIT : "bit",
 DID_INS_3 : "ins3",
 DID_INS_4 : "ins4",
 DID_INL2_VARIANCE : "inl2Variance",
 DID_STROBE_IN_TIME : "strobeInTime",
 DID_GNSS1_RAW : "gnss1Raw",
 DID_GNSS2_RAW : "gnss2Raw",
 DID_WHEEL_ENCODER : "wheelEncoder",
 DID_GROUND_VEHICLE : "groundVehicle",
 DID_DIAGNOSTIC_MESSAGE : "diagnosticMessage",
 DID_SURVEY_IN : "surveyIn",
 DID_EVB2 : "evb2",
 DID_PORT_MONITOR : "portMonitor",
 DID_RTK_STATE : "rtkState",
 DID_RTK_PHASE_RESIDUAL : "rtkPhaseResidual",
 DID_RTK_CODE_RESIDUAL : "rtkCodeResidual",
 DID_RTK_DEBUG : "rtkDebug",
 DID_EVB_STATUS : "evbStatus",
 DID_EVB_CONFIG : "evbConfig",
 DID_EVB_DEBUG_ARRAY : "evbDebugArray",
 DID_EVB_RTOS_INFO : "evbRtosInfo",
 DID_RTK_DEBUG_2 : "rtkDebug2",
 DID_CANFD_CONFIG : "canfdconfig",
 DID_CAN_CONFIG : "canconfig",
 DID_EVB_DEV_INFO : "evbDevInfo",
 DID_REFERENCE_IMU : "referenceImu",
 DID_REFERENCE_PIMU : "referencePImu",
 DID_REFERENCE_MAGNETOMETER : "referenceMagnetometer",
 DID_MAG_CAL_COVERAGE : "magCalCoverage",
 DID_EVB_LUNA_VELOCITY_CONTROL : "evbVelocityControl",
 # DID_GPX_DEBUG_ARRAY : "debugArray",

 DID_GPX_DEV_INFO : "gpxDevInfo",
 DID_GPX_FLASH_CFG : "gpxFlashCfg",
 DID_GPX_RTOS_INFO : "gpxRtosInfo",
 DID_GPX_STATUS : "gpxStatus",
 DID_GPX_DEBUG_ARRAY : "gpxDebugArray",
 DID_GPX_BIT : "gpxBit",
 DID_GPX_RMC : "gpxRmc",
 DID_GPX_PORT_MONITOR : "gpxPortMonitor",
 DID_CBOR : "cbor",
}

class eGnssNavFixStatus(Enum):
    """ Navigation Fix Type """
    NAV_FIX_STATUS_NONE                = 0x00000000
    NAV_FIX_STATUS_3D                  = 0x00000001
    NAV_FIX_STATUS_RTK_FLOAT           = 0x00000002
    NAV_FIX_STATUS_RTK_FIX             = 0x00000003


# This function is based on the INS_STATUS_NAV_FIX_STATUS macro in data_sets.h
    @staticmethod
    def from_ins_status(insStatus):
        INS_STATUS_NAV_FIX_STATUS_MASK   = 0x07000000
        INS_STATUS_NAV_FIX_STATUS_OFFSET = 24
        return eGnssNavFixStatus((insStatus&INS_STATUS_NAV_FIX_STATUS_MASK)>>INS_STATUS_NAV_FIX_STATUS_OFFSET)

    def __str__(self):
        return self.name


class eRtosTask(Enum):
    """
     RTOS task types
    """
    TASK_SAMPLE         = 0 # Sample task
    TASK_NAV            = 1 # Nav task
    TASK_COMMUNICATIONS = 2 # Communications task
    TASK_MAINTENANCE    = 3 # Maintenance task
    TASK_IDLE           = 4 # Idle task
    TASK_TIMER          = 5 # Timer task
    RTOS_NUM_TASKS      = 6 # Number of RTOS tasks - KEEP LAST

class eRawDataType(Enum):
    raw_data_type_observation = 1
    raw_data_type_ephemeris = 2
    raw_data_type_glonass_ephemeris = 3
    raw_data_type_sbas = 4
    raw_data_type_base_station_antenna_position = 5
    raw_data_type_ionosphere_model_utc_alm = 6


# This is part of eInsStatusFlags from data_sets.h
class eInsStatusRtkBase(Enum):
    """RTK base portion of INS status"""
    INS_STATUS_RTK_BASE_ERR_NO_OBSERV   = 0x08000000 # GPS base NO observations received (i.e. RTK differential corrections)
    INS_STATUS_RTK_BASE_ERR_NO_POSITION = 0x10000000 # GPS base NO position received
    INS_STATUS_RTK_BASE_POSITION_MOVING = 0x20000000 # GPS base position is moving

    @staticmethod
    def from_ins_status(insStatus):
        INS_STATUS_RTK_BASE_MASK = 0x38300000 # GPS base mask
        status = insStatus & INS_STATUS_RTK_BASE_MASK
        if status:
            return eInsStatusRtkBase
        return None


class SysFaultStatus(Enum):
    # Normal Resets
    HARDWARE_RESET                                   = 0x00000000
    USER_RESET                                       = 0x00000001
    ENABLE_BOOTLOADER                                = 0x00000002

    # General Errors
    SOFT_RESET                      = 0x00000010
    FLASH_MIGRATION_EVENT           = 0x00000020
    FLASH_MIGRATION_COMPLETED       = 0x00000040

    # Critical Errors
    HARD_FAULT                      = 0x00010000
    USAGE_FAULT                     = 0x00020000
    MEM_MANGE                       = 0x00040000
    BUS_FAULT                       = 0x00080000
    MALLOC_FAILED                   = 0x00100000
    STACK_OVERFLOW                  = 0x00200000
    INVALID_CODE_OPERATION          = 0x00400000
    FLASH_MIGRATION_MARKER_UPDATED  = 0x00800000

    def is_general_error(self):
        MASK_GENERAL_ERROR = 0xFFFFFFF0
        return self.value & MASK_GENERAL_ERROR

    def is_critical_error(self):
        MASK_CRITICAL_ERROR = 0xFFFF0000
        return self.value & MASK_CRITICAL_ERROR


class eConfigSystem(IntEnum):
    CFG_SYS_CMD_SAVE_PERSISTENT_MESSAGES            = 1
    CFG_SYS_CMD_ENABLE_BOOTLOADER_AND_RESET         = 2
    CFG_SYS_CMD_ENABLE_SENSOR_STATS                 = 3
    CFG_SYS_CMD_ENABLE_RTOS_STATS                   = 4
    CFG_SYS_CMD_ENABLE_GNSS_LOW_LEVEL_CONFIG         = 10
    CFG_SYS_CMD_CLEAR_GNSS_ASSIST_FROM_FLASH         = 97
    CFG_SYS_CMD_SAVE_GNSS_ASSIST_TO_FLASH_RESET      = 98
    CFG_SYS_CMD_SOFTWARE_RESET                      = 99


class eSysConfigBits(Enum):
    SYS_CFG_USE_REFERENCE_IMU_IN_EKF = 0x01000000


class eScompCalState(IntEnum):
    SC_RUNTIME                      = 0     # Calibration off
    SC_TCAL_MONITOR_TEMP            = 1
    SC_TCAL_INIT                    = 2
    SC_TCAL_STARTUP_MEAN_LSB        = 3
    SC_TCAL_STARTUP_DELAY           = 4
    SC_TCAL_READY_TO_RUN            = 5
    SC_TCAL_RUNNING                 = 6
    SC_TCAL_STOP                    = 7
    SC_TCAL_DONE                    = 8
    SC_ACCEL_ALIGN_CHECK            = 9
    SC_MCAL_SAMPLE_INIT             = 10
    SC_MCAL_SAMPLE_MEAN_UCAL        = 11    # Uncalibrated sensor
    SC_MCAL_SAMPLE_MEAN_TCAL        = 12    # Temperature compensated sensor 
    SC_MCAL_SAMPLE_STOP             = 13
    SC_LPF_SAMPLE                   = 14
    SC_LPF_SAMPLE_FAST              = 15
    SC_DONE                         = 16
    SC_LINEARITY_MEAN_TCAL          = 17    # Like SC_MCAL_SAMPLE_MEAN_TCAL, but goes back to SC_RUNTIME after some samples
