/**
 * @file rmc_stored.c
 * @brief RMC_STORED: field names.
 *
 * Generated from the CBOR key registry by is-common scripts/cbor_registry.py -- do not edit.
 *
 * @copyright Copyright (c) 2026 Inertial Sense, Inc.
 */

#include <stddef.h>
#include "cbor/cbor_registry.h"


const cbor_registry_name_t g_cborNames_RMC_STORED[CBOR_RMC_STORED_NAME_COUNT] = {
    { 0x8000, "RMC_SAVE_PORTS" },
    { 0x8001, "RMC_PRESET" },
    { 0x8002, "NMEA_SPEED_FILTER" },
    { 0x8003, "RMC_PRESET_MODE" },
};

const uint16_t g_cborNameParents_RMC_STORED[CBOR_RMC_STORED_NAME_COUNT] = {
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
};
