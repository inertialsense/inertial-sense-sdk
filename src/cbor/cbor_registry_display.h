/**
 * @file cbor_registry_display.h
 * @brief Description, wire units and display attributes of the members of the configuration structs that CBOR keys are
 *        held in. Host applications present fields with it; firmware does not build it, so it holds no display text.
 *
 * Generated from the CBOR key registry by is-common scripts/cbor_registry.py -- do not edit.
 *
 * @copyright Copyright (c) 2026 Inertial Sense, Inc.
 */

#ifndef CBOR_REGISTRY_DISPLAY_H
#define CBOR_REGISTRY_DISPLAY_H

#include <stddef.h>
#include <stdint.h>
#include "data_sets.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CBOR_DISPLAY_HEX                             0x01     //!< Show the value in hexadecimal
#define CBOR_DISPLAY_READ_ONLY                       0x02     //!< The device writes the value; a host does not
#define CBOR_DISPLAY_LOCK_UNITS                      0x04     //!< A user unit preference does not apply

/** One struct member, or one element of an array member that is presented as a field of its own. */
typedef struct
{
    uint32_t offset;               //!< Offset of the member in its struct
    uint32_t size;                 //!< Size of the member in bytes
    const char* const* docs;       //!< Descriptions: one, or one per array element
    const char* const* units;      //!< Units of the stored value: none, one, or one per array element
    const char* displayUnits;      //!< Units to show the value in, or NULL for the default of its units
    uint8_t docCount;              //!< Number of entries in docs
    uint8_t unitCount;             //!< Number of entries in units
    uint8_t flags;                 //!< CBOR_DISPLAY_* bits
    int8_t decimals;               //!< Fixed decimal places to show, or -1 for none
} cbor_display_field_t;

/**
 * @brief The described members of the struct a data set carries.
 * @param did    data set ID
 * @param count  receives the number of entries
 * @return the entries, or NULL when the registry describes no member of the data set
 */
const cbor_display_field_t* cbor_display_fields(uint32_t did, size_t* count);

#ifdef __cplusplus
}
#endif

#endif /* CBOR_REGISTRY_DISPLAY_H */
