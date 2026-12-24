/**
 * @file imx_defaults.c
 * @brief Platform-config helpers that derive the IMX flash-configuration defaults from the carrier-board type.
 *
 * The carrier-board (platform) type in nvm_flash_cfg_t.platformConfig fixes how the IMX ports and pins are wired. These
 * functions validate a platform configuration, apply the RUG-3 and RUG-4 presets, and translate the platform type into the
 * GNSS receiver sources, receiver types and PPS pins in ioConfig and ioConfig2. Both the firmware and host tools use them,
 * so a device and the tool configuring it agree on what each platform type implies.
 *
 * @author Walt Johnson on 2024-07-11
 * @copyright Copyright (c) 2024-2026 Inertial Sense, Inc. All rights reserved.
 */

#include "imx_defaults.h"

// Return 0 if not valid.  Zero is not a valid platform type.
int imxPlatformConfigTypeValid(uint32_t platformConfig)
{
    uint32_t platformType = platformConfig&PLATFORM_CFG_TYPE_MASK;
    return (platformType > 0) && (platformType < PLATFORM_CFG_TYPE_COUNT);
}

void imxPlatformConfigErrorCheck(uint32_t *platformConfig)
{
    uint32_t type = *platformConfig & PLATFORM_CFG_TYPE_MASK;
    uint32_t preset = (*platformConfig & PLATFORM_CFG_PRESET_MASK) >> PLATFORM_CFG_PRESET_OFFSET;

    // Error check type and rugged preset
    if (type > PLATFORM_CFG_TYPE_COUNT)
    {
        type = PLATFORM_CFG_TYPE_NONE;
    }
    else if (type == PLATFORM_CFG_TYPE_RUGn_G0 && preset > PLATFORM_CFG_RUG3_PRESET__COUNT)
    {
        preset = PLATFORM_CFG_RUG3_PRESET__G0_DEFAULT;
    }
    else if ((type == PLATFORM_CFG_TYPE_RUG3_G1 || type == PLATFORM_CFG_TYPE_RUG3_G2) &&
            (preset > PLATFORM_CFG_RUG3_PRESET__COUNT))
    {
        preset = PLATFORM_CFG_RUG3_PRESET__G2_DEFAULT;
    }
    else if ((type == PLATFORM_CFG_TYPE_RUG4_X20 || type == PLATFORM_CFG_TYPE_RUG4_SG5 || type == PLATFORM_CFG_TYPE_RUG4_GPX) &&
            (preset > PLATFORM_CFG_RUG4_PRESET__COUNT))
    {
        preset = PLATFORM_CFG_RUG4_PRESET_DEFAULT;
    }
    

    *platformConfig &= (PLATFORM_CFG_TYPE_MASK | PLATFORM_CFG_PRESET_MASK);
    *platformConfig |= type | preset << PLATFORM_CFG_PRESET_OFFSET;
}

void imxPlatformConfigToRug3FlashCfgIoConfig(uint32_t *ioConfig, uint32_t platformConfig);
void imxPlatformConfigToRug4FlashCfgIoConfig(uint32_t *ioConfig, uint32_t platformConfig);

void imxPlatformConfigToRug3FlashCfgIoConfig(uint32_t *ioConfig, uint32_t platformConfig)
{
    uint32_t type = platformConfig&PLATFORM_CFG_TYPE_MASK;
    uint32_t preset = (platformConfig&PLATFORM_CFG_PRESET_MASK)>>PLATFORM_CFG_PRESET_OFFSET;

    // is platform R3?
    if (type != PLATFORM_CFG_TYPE_RUGn_G0 &&
        type != PLATFORM_CFG_TYPE_RUG3_G1 &&
        type != PLATFORM_CFG_TYPE_RUG3_G2)  { return; }

     // GNSS1 and GNSS2 Ports
    switch (preset)
    {
        case PLATFORM_CFG_RUG3_PRESET__1__S0_RS232_7_9___CAN_11_12______S1_GNSS1:
        case PLATFORM_CFG_RUG3_PRESET__2__S0_TTL_7_9_____CAN_11_12______S1_GNSS1:
        case PLATFORM_CFG_RUG3_PRESET__3__S0_TTL_7_9_____S2_TTL_8_10____S1_GNSS1:
            SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER1);
            SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
            break;
        case PLATFORM_CFG_RUG3_PRESET__4__S0_RS232_7_9___S1_RS232_8_10__S2_GNSS1:
            SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER2);
            SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
            break;
        case PLATFORM_CFG_RUG3_PRESET__5__S1_RS485_7_8_9_10_____________S2_GNSS1__S0_GNSS2:
        case PLATFORM_CFG_RUG3_PRESET__6__SPI_7_8_9_10__________________S2_GNSS1__S0_GNSS2:
        case PLATFORM_CFG_RUG3_PRESET__7__S1_RS232_8_10_________________S2_GNSS1__S0_GNSS2:
            SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER2);
            SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER0);
            break;
        case PLATFORM_CFG_RUG3_PRESET__8_________________CAN_11_12______S1_GNSS1__S0_GNSS2:
        case PLATFORM_CFG_RUG3_PRESET__9__S2_TTL_8_10___________________S1_GNSS1__S0_GNSS2:
            SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER1);
            SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER0);
            break;
    }

    // ioConfig - P8,P10 (G1,G2)
    *ioConfig &= ~IO_CONFIG_G1G2_MASK;
    switch (preset)
    {   // CAN
    case PLATFORM_CFG_RUG3_PRESET__1__S0_RS232_7_9___CAN_11_12______S1_GNSS1:
    case PLATFORM_CFG_RUG3_PRESET__2__S0_TTL_7_9_____CAN_11_12______S1_GNSS1:
    case PLATFORM_CFG_RUG3_PRESET__8_________________CAN_11_12______S1_GNSS1__S0_GNSS2:
        *ioConfig |= IO_CONFIG_G1G2_CAN_BUS;
        break;
        // Ser 2
    case PLATFORM_CFG_RUG3_PRESET__3__S0_TTL_7_9_____S2_TTL_8_10____S1_GNSS1:
    case PLATFORM_CFG_RUG3_PRESET__9__S2_TTL_8_10___________________S1_GNSS1__S0_GNSS2:
        *ioConfig |= IO_CONFIG_G1G2_COM2;
        break;
    }

    // ioConfig - P7-P10 (G3,G4,G5,G8)
    *ioConfig &= ~IO_CONFIG_G5G8_MASK;
    switch (preset)
    {   // RUG P7P9 (G3,G4) - SPI
    case PLATFORM_CFG_RUG3_PRESET__6__SPI_7_8_9_10__________________S2_GNSS1__S0_GNSS2:
        *ioConfig |= IO_CONFIG_G5G8_G6G7_SPI_ENABLE;
        break;
        // RUG P7P9 (G3,G4) - No strobe available
    default:
        *ioConfig |= IO_CONFIG_G5G8_DEFAULT;
        break;
    }

    switch (type)
    {
        case PLATFORM_CFG_TYPE_RUGn_G0:
            SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
            SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
            SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_NONE);
            SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_NONE);
            break;
        case PLATFORM_CFG_TYPE_RUG3_G1:
            SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
            SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_NONE);
            break ;
        default:    // RUG3_G2
            SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
            SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
            break;
    }
}

void imxPlatformConfigToRug4FlashCfgIoConfig(uint32_t *ioConfig, uint32_t platformConfig)
{
    uint32_t type = platformConfig&PLATFORM_CFG_TYPE_MASK;
    uint32_t preset = (platformConfig&PLATFORM_CFG_PRESET_MASK)>>PLATFORM_CFG_PRESET_OFFSET;

    // is platform R4?
    if (type != PLATFORM_CFG_TYPE_RUGn_G0 &&
        type != PLATFORM_CFG_TYPE_RUG4_X20 &&
        type != PLATFORM_CFG_TYPE_RUG4_SG5 &&
        type != PLATFORM_CFG_TYPE_RUG4_GPX)  { return; }

    switch (preset)
    {
        case PLATFORM_CFG_RUG4_PRESET__1__S0_RS232_7_9___CAN_11_12______S1_GNSS:
        case PLATFORM_CFG_RUG4_PRESET__2__S0_TTL_7_9_____CAN_11_12______S1_GNSS:
        case PLATFORM_CFG_RUG4_PRESET__3__S0_TTL_7_9_____S2_TTL_8_10____S1_GNSS:
        case PLATFORM_CFG_RUG4_PRESET__8_________________CAN_11_12______S1_GNSS:
        case PLATFORM_CFG_RUG4_PRESET__9__S2_TTL_8_10___________________S1_GNSS:
            SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER1);
            SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER1);
            break;
        case PLATFORM_CFG_RUG4_PRESET__4__S0_RS232_7_9___S1_RS232_8_10__S2_GNSS:
        case PLATFORM_CFG_RUG4_PRESET__5__S1_RS485_7_8_9_10_____________S2_GNSS:
        case PLATFORM_CFG_RUG4_PRESET__6__SPI_7_8_9_10__________________S2_GNSS:
        case PLATFORM_CFG_RUG4_PRESET__7__S1_RS232_8_10_________________S2_GNSS:
            SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER2);
            SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER2);
            break;
        default:
            SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
            SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
            break;
    }

    // ioConfig - P8,P10 (G1,G2)
    *ioConfig &= ~IO_CONFIG_G1G2_MASK;
    switch (preset)
    {   // CAN
        case PLATFORM_CFG_RUG4_PRESET__1__S0_RS232_7_9___CAN_11_12______S1_GNSS:
        case PLATFORM_CFG_RUG4_PRESET__2__S0_TTL_7_9_____CAN_11_12______S1_GNSS:
        case PLATFORM_CFG_RUG4_PRESET__8_________________CAN_11_12______S1_GNSS:
            *ioConfig |= IO_CONFIG_G1G2_CAN_BUS;
            break;
            // Ser 2
        case PLATFORM_CFG_RUG4_PRESET__3__S0_TTL_7_9_____S2_TTL_8_10____S1_GNSS:
        case PLATFORM_CFG_RUG4_PRESET__9__S2_TTL_8_10___________________S1_GNSS:
            *ioConfig |= IO_CONFIG_G1G2_COM2;
            break;
        }

        // ioConfig - P7-P10 (G3,G4,G5,G8)
        *ioConfig &= ~IO_CONFIG_G5G8_MASK;
        switch (preset)
        {   // RUG P7P9 (G3,G4) - SPI
        case PLATFORM_CFG_RUG4_PRESET__6__SPI_7_8_9_10__________________S2_GNSS:
            *ioConfig |= IO_CONFIG_G5G8_G6G7_SPI_ENABLE;
            break;
            // RUG P7P9 (G3,G4) - No strobe available
        default:
            *ioConfig |= IO_CONFIG_G5G8_DEFAULT;
            break;
    }
    
    switch (type)
    {
        case PLATFORM_CFG_TYPE_RUG4_SG5:
            SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_SEPTENTRIO);
            SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_SEPTENTRIO);
            break;
        case PLATFORM_CFG_TYPE_RUG4_GPX:
            // Wired for an external GPX-1 module
            SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_GPX);
            SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_GPX);
            break;
        case PLATFORM_CFG_TYPE_RUGn_G0:
            SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
            SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
            SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_NONE);
            SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_NONE);
            break;
        default:    // RUGn_G0 (RUG3_G0, RUG4_G0), RUG3_G1, RUG3_G2, RUG4_X20: onboard u-blox receiver (ZED-F9P / X20)
            SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
            SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
            break;
    }
}

void imxPlatformConfigToFlashCfgIoConfig(uint32_t *ioConfig, uint8_t *ioConfig2, uint32_t platformConfig)
{
    uint32_t type = platformConfig&PLATFORM_CFG_TYPE_MASK;

    switch (type)
    {
    default:    // No GPS 
    case PLATFORM_CFG_TYPE_NONE:
    case PLATFORM_CFG_TYPE_BRIDGE_BOARD:    // Ser0 receives the reference IMU and Ser1 sends its output, so no port is left for GNSS
        SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
        SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
        SET_IO_CFG_GNSS1_TYPE(  *ioConfig, IO_CONFIG_GNSS_TYPE_NONE);
        SET_IO_CFG_GNSS2_TYPE(  *ioConfig, IO_CONFIG_GNSS_TYPE_NONE);
        break;
    case PLATFORM_CFG_TYPE_EVB2_G2:
        SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER1);
        SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER2);
        SET_IO_CFG_GNSS1_TYPE(  *ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        SET_IO_CFG_GNSS2_TYPE(  *ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        break;
    case PLATFORM_CFG_TYPE_RUGn_G0:
        // Shared value between RUG-3 (IMX-5) and RUG-4 (IMX-6) "no GPS" variants; dispatch based on which platform this firmware is built for
#if defined(IMX_5)
        imxPlatformConfigToRug3FlashCfgIoConfig(ioConfig, platformConfig);
#else   // IMX_6
        imxPlatformConfigToRug4FlashCfgIoConfig(ioConfig, platformConfig);
#endif
        break;

    case PLATFORM_CFG_TYPE_RUG3_G1:
    case PLATFORM_CFG_TYPE_RUG3_G2:
        imxPlatformConfigToRug3FlashCfgIoConfig(ioConfig, platformConfig);
        break;

    case PLATFORM_CFG_TYPE_RUG4_X20:
    case PLATFORM_CFG_TYPE_RUG4_SG5:
    case PLATFORM_CFG_TYPE_RUG4_GPX:
        imxPlatformConfigToRug4FlashCfgIoConfig(ioConfig, platformConfig);
        break;

    case PLATFORM_CFG_TYPE_IG1_G1:
        SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER0);
        SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
        SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        break;

    case PLATFORM_CFG_TYPE_IG1_0_G2:
    case PLATFORM_CFG_TYPE_IG1_G2:
        SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER0);
        SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER2);
        SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        break;

    case PLATFORM_CFG_TYPE_IG2:
    case PLATFORM_CFG_TYPE_IG2_1:
    case PLATFORM_CFG_TYPE_BRK_GPX:
    case PLATFORM_CFG_TYPE_TBED3:
        SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER0);
        SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER0);
        SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_GPX);
        SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_GPX);
        break;

    case PLATFORM_CFG_TYPE_BRK_2_X20:
        // Same port setup as BRK-1, with the onboard u-blox X20 GNSS receiver
        SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER0);
        SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER0);
        SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        break;

    case PLATFORM_CFG_TYPE_BRK_2_SG5:
        // Same port setup as BRK-1, with the onboard Septentrio GNSS receiver
        SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER0);
        SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER0);
        SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_SEPTENTRIO);
        SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_SEPTENTRIO);
        break;

    case PLATFORM_CFG_TYPE_BRK_2_OEM7:
        // OEM7 BRK (NovAtel OEM7720): GNSS1 on Ser0 (receiver COM2) carries the solution, commands and incoming
        // corrections. GNSS2 on Ser2 (receiver COM3) is the same receiver's RTCM3 base output port, not a second receiver.
        SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER0);
        SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER2);
        SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_NOVATEL);
        SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_NOVATEL);
        break;

    case PLATFORM_CFG_TYPE_LAMBDA_G1:
        SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER1);
        SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
        SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        break;

    case PLATFORM_CFG_TYPE_LAMBDA_G2:
        SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER1);
        SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER2);
        SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        break;

    case PLATFORM_CFG_TYPE_TBED2_G1_W_LAMBDA:
    case PLATFORM_CFG_TYPE_TBED2_G2_W_LAMBDA:
        SET_IO_CFG_GNSS1_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_SER2);
        SET_IO_CFG_GNSS2_SOURCE(*ioConfig, IO_CONFIG_GNSS_SOURCE_DISABLE);
        SET_IO_CFG_GNSS1_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        SET_IO_CFG_GNSS2_TYPE(*ioConfig, IO_CONFIG_GNSS_TYPE_UBLOX);
        *ioConfig |= IO_CONFIG_GNSS1_NO_INIT;
        *ioConfig |= IO_CONFIG_GNSS2_NO_INIT;
        break;
    }

    // GNSS1 PPS timepulse source
    *ioConfig &= ~IO_CFG_GNSS1_PPS_SOURCE_BITMASK;
    switch (type)
    {
        // Disabled
    case PLATFORM_CFG_TYPE_RUGn_G0:               
    case PLATFORM_CFG_TYPE_NONE:
    case PLATFORM_CFG_TYPE_BRIDGE_BOARD:
        break;
        // G5
    case PLATFORM_CFG_TYPE_TBED3:
        *ioConfig |= IO_CFG_GNSS1_PPS_SOURCE_G5<<IO_CFG_GNSS1_PPS_SOURCE_OFFSET;
        break;
        // G12
    // case PLATFORM_CFG_TYPE_EVB2_G2:
    //     *ioConfig |= IO_CFG_GNSS1_PPS_SOURCE_G12<<IO_CFG_GNSS1_PPS_SOURCE_OFFSET;
    //     break;
        // G15
    default:
        *ioConfig |= IO_CFG_GNSS1_PPS_SOURCE_G15<<IO_CFG_GNSS1_PPS_SOURCE_OFFSET;
        break;
    }

    // GNSS2 PPS timepulse source
    *ioConfig2 = 0;
    switch (type)
    {
        // G8
    case PLATFORM_CFG_TYPE_TBED3:
        *ioConfig2 |= IO_CFG2_GNSS2_PPS_SOURCE_G8<<IO_CFG2_GNSS2_PPS_SOURCE_OFFSET;
        break;
        // G11
    case PLATFORM_CFG_TYPE_RUG4_SG5:
    case PLATFORM_CFG_TYPE_RUG4_GPX:
        *ioConfig2 |= IO_CFG2_GNSS2_PPS_SOURCE_G11<<IO_CFG2_GNSS2_PPS_SOURCE_OFFSET;
        break;
        // G13
    case PLATFORM_CFG_TYPE_IG2_1:
    case PLATFORM_CFG_TYPE_BRK_GPX:
    case PLATFORM_CFG_TYPE_BRK_2_SG5:
        *ioConfig2 |= IO_CFG2_GNSS2_PPS_SOURCE_G13<<IO_CFG2_GNSS2_PPS_SOURCE_OFFSET;
        break;
    }

}

void imxPlatformConfigTypeToFlashCfgIoConfig(uint32_t *ioConfig, uint8_t* ioConfig2, uint32_t platformType)
{
    imxPlatformConfigToFlashCfgIoConfig(ioConfig, ioConfig2, imxPlatformConfigTypeToDefaultPlatformConfig(platformType));
}

// Return default platformConfig based on platformType
uint32_t imxPlatformConfigTypeToDefaultPlatformConfig(uint32_t platformType)
{
    return platformType | (imxPlatformConfigTypeToDefaultPlatformPreset(platformType) << PLATFORM_CFG_PRESET_OFFSET);
}

// Return default platform preset based on platformType
uint32_t imxPlatformConfigTypeToDefaultPlatformPreset(uint32_t platformType)
{
    if (platformType == PLATFORM_CFG_TYPE_RUGn_G0)
        return PLATFORM_CFG_RUG3_PRESET__G0_DEFAULT;
    else if (platformType == PLATFORM_CFG_TYPE_RUG3_G1 ||
             platformType == PLATFORM_CFG_TYPE_RUG3_G2)
        return PLATFORM_CFG_RUG3_PRESET__G2_DEFAULT;
    else if (platformType == PLATFORM_CFG_TYPE_RUG4_X20 ||
             platformType == PLATFORM_CFG_TYPE_RUG4_SG5 ||
             platformType == PLATFORM_CFG_TYPE_RUG4_GPX)
        return PLATFORM_CFG_RUG4_PRESET_DEFAULT;
    else
        return 0;
}

uint32_t imxMinNavOutputMs(nvm_flash_cfg_t *cfg)
{
    if (cfg->sysCfgBits & SYS_CFG_BITS_DISABLE_INS_EKF)
    {
        return tNAV_MIN_OUTPUT_PERIOD_MS_VRS_MODE;
    }
    else if (!(cfg->sysCfgBits & SYS_CFG_BITS_DISABLE_GNSS1_FUSION) ||
             !(cfg->sysCfgBits & SYS_CFG_BITS_DISABLE_GNSS2_FUSION))
    {   // Nav: GPS enabled
        return tNAV_MIN_OUTPUT_PERIOD_MS_NAV_MODE;
    }
    else if (!(cfg->sysCfgBits & SYS_CFG_BITS_DISABLE_MAGNETOMETER_FUSION) ||
             !(cfg->sysCfgBits & SYS_CFG_BITS_DISABLE_AUTO_ZERO_ANGULAR_RATE_UPDATES))
    {   // AHRS: no GPS, magnetometer enabled
        return tNAV_MIN_OUTPUT_PERIOD_MS_AHRS_MODE;
    }
    else
    {   // VRS: no GPS or magnetometer
        return tNAV_MIN_OUTPUT_PERIOD_MS_VRS_MODE;
    }
}



