/**
 * @file cbor_registry_meta.h
 * @brief What a host tool shows beside each CBOR domain key: description, units, value names and flags, with each
 *        domain's schemas and recorded defaults, looked up by domain.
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
extern "C" {
#endif

#define CBOR_FIELD_FIXED_DEFAULT        0x01    //!< The registry records the key's default; otherwise the firmware computes it
#define CBOR_FIELD_RESTRICTED           0x02    //!< An end user does not normally edit the key (or domain)
#define CBOR_FIELD_IMX_CONTROLS_GPX     0x04    //!< An IMX keeps this key of its GPX at the IMX's own value

/** A value and its name */
typedef struct
{
    int32_t     value;      //!< The value, or the bit group of a bit set
    const char *name;       //!< Its name
} cbor_meta_value_t;

/** The named values a key takes */
typedef struct
{
    const char              *name;      //!< Name of the value set
    const cbor_meta_value_t *values;    //!< The named values
    uint16_t                 count;     //!< Entries in values
    bool                     bits;      //!< The key holds independent bit groups, each named, rather than one value
} cbor_meta_values_t;

/** One key, parallel to the domain's name table (cbor_registry_field_index() gives the index) */
typedef struct
{
    const char               *doc;          //!< Description, without the units; NULL if none
    const char               *units;        //!< Units, or NULL
    const cbor_meta_values_t *values;       //!< Value names, or NULL
    const char               *controlledBy; //!< With CBOR_FIELD_IMX_CONTROLS_GPX, the IMX key path that sets it; else NULL
    uint8_t                   flags;        //!< CBOR_FIELD_* bits
} cbor_field_meta_t;

/** One domain */
typedef struct
{
    uint16_t                 domain;        //!< Root key
    uint8_t                  flags;         //!< CBOR_FIELD_RESTRICTED or 0
    uint32_t                 viewSize;      //!< Bytes of the domain's view struct
    const cbor_schema_t     *schema;        //!< Every key, over the view struct
    const cbor_schema_t     *schemaImx;     //!< The keys an IMX stores, or NULL
    const cbor_schema_t     *schemaGpx;     //!< The keys a GPX stores, or NULL
    const void              *defaults;      //!< Recorded defaults as a view; keys without a fixed default are zero
    const cbor_field_meta_t *fields;        //!< Per name-table entry
    uint16_t                 fieldCount;    //!< Entries in fields
} cbor_domain_meta_t;

/**
 * @brief Looks up a domain's metadata (cbor_registry_meta.c).
 * @param domain  root domain key
 * @return the metadata, or NULL for a key that is not a domain with a schema
 */
const cbor_domain_meta_t *cbor_registry_domain_meta(uint16_t domain);

#ifdef __cplusplus
}
#endif

#endif /* CBOR_REGISTRY_META_H */
