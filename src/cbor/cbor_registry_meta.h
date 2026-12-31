/**
 * @file cbor_registry_meta.h
 * @brief What a host tool shows beside each CBOR domain key: description, units, display format, limits, value names
 *        and flags, with each domain's schemas and recorded defaults, looked up by domain.
 *
 * The tables are generated from the CBOR key registry into cbor_registry_meta.c. They are for host software only, and
 * no firmware image builds them.
 *
 * @author Kyle Mallory on 2026-12-22
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#ifndef CBOR_REGISTRY_META_H
#define CBOR_REGISTRY_META_H

#include <stdbool.h>

#include "cbor/cbor_registry.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define CBOR_FIELD_FIXED_DEFAULT    0x01    //!< The registry records the key's default; otherwise the firmware computes it
#define CBOR_FIELD_RESTRICTED       0x02    //!< An end user does not normally edit the key (or domain)
#define CBOR_FIELD_IMX_CONTROLS_GPX 0x04    //!< An IMX keeps this key of its GPX at the IMX's own value
#define CBOR_FIELD_HEX              0x08    //!< Show the value in hexadecimal
#define CBOR_FIELD_READ_ONLY        0x10    //!< The device writes the value; a host does not
#define CBOR_FIELD_LOCK_UNITS       0x20    //!< A user unit preference does not apply
#define CBOR_FIELD_HAS_MIN          0x40    //!< min is a limit of the value
#define CBOR_FIELD_HAS_MAX          0x80    //!< max is a limit of the value
#define CBOR_FIELD_MIN_EXCLUSIVE    0x100   //!< The value is greater than min, not equal to it

/** A value and its name */
typedef struct
{
    int32_t value;       //!< The value, or the bit group of a bit set
    const char *name;    //!< Its name
} cbor_meta_value_t;

/** The named values a key takes */
typedef struct
{
    const char *name;                   //!< Name of the value set
    const cbor_meta_value_t *values;    //!< The named values
    uint16_t count;                     //!< Entries in values
    bool bits;                          //!< The key holds independent bit groups, each named, rather than one value
} cbor_meta_values_t;

/** The text of an array value whose elements are described separately; an empty list has a count of zero */
typedef struct
{
    const char *const *docs;        //!< A description per element
    uint8_t docCount;               //!< Entries in docs
    const char *const *units;       //!< Units per element
    uint8_t unitCount;              //!< Entries in units
    const char *const *prefixes;    //!< A label to put before each element's description
    uint8_t prefixCount;            //!< Entries in prefixes
    const char *const *suffixes;    //!< A label to put after each element's description
    uint8_t suffixCount;            //!< Entries in suffixes
} cbor_meta_elements_t;

/** One key, parallel to the domain's name table (cbor_registry_field_index() gives the index) */
typedef struct
{
    const char *doc;                        //!< Description, without the units; NULL if none
    const char *units;                      //!< Units of the stored value, or NULL
    const cbor_meta_values_t *values;       //!< Value names, or NULL
    const char *controlledBy;               //!< With CBOR_FIELD_IMX_CONTROLS_GPX, the IMX key path that sets it; else NULL
    uint16_t flags;                         //!< CBOR_FIELD_* bits
    const cbor_meta_elements_t *elements;   //!< Per-element text, or NULL
    const char *displayUnits;               //!< Units to show the value in, or NULL for the default of its units
    int8_t decimals;                        //!< Fixed decimal places to show, or -1 for none
    double min;                             //!< Lowest value, in units, with CBOR_FIELD_HAS_MIN
    double max;                             //!< Highest value, in units, with CBOR_FIELD_HAS_MAX
} cbor_field_meta_t;

/** One domain */
typedef struct
{
    uint16_t domain;                    //!< Root key
    uint8_t flags;                      //!< CBOR_FIELD_RESTRICTED or 0
    uint32_t viewSize;                  //!< Bytes of the domain's view struct
    const cbor_schema_t *schema;        //!< Every key, over the view struct
    const cbor_schema_t *schemaImx;     //!< The keys an IMX stores, or NULL
    const cbor_schema_t *schemaGpx;     //!< The keys a GPX stores, or NULL
    const void *defaults;               //!< Recorded defaults as a view; keys without a fixed default are zero
    const cbor_field_meta_t *fields;    //!< Per name-table entry
    uint16_t fieldCount;                //!< Entries in fields
} cbor_domain_meta_t;

const cbor_domain_meta_t *cbor_registry_domain_meta(uint16_t domain);

#ifdef __cplusplus
}
#endif

#endif /* CBOR_REGISTRY_META_H */
