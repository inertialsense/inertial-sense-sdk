/**
 * @file cbor_registry_members.h
 * @brief Which CBOR keys each member of a legacy configuration struct holds, so that a binary data set is presented as
 *        its keys are.
 *
 * The keys are the description of the configuration (cbor_registry_meta.h). These tables only lead from a struct member
 * to them, and hold the text of a member that no single key describes, such as a packed bit field. They are generated
 * from the CBOR key registry into cbor_registry_members.c, are for host software only, and go with the structs.
 *
 * @author Kyle Mallory on 2026-12-24
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#ifndef CBOR_REGISTRY_MEMBERS_H
#define CBOR_REGISTRY_MEMBERS_H

#include <stddef.h>

#include "cbor/cbor_registry_meta.h"
#include "data_sets.h"

#ifdef __cplusplus
extern "C"
{
#endif

/** One key a struct member holds */
typedef struct
{
    uint16_t domain;    //!< Root key
    uint16_t field;     //!< Index in the domain's name table, and so in its metadata
} cbor_member_key_t;

/** One struct member that holds keys */
typedef struct
{
    uint32_t offset;                  //!< Offset of the member in its struct
    uint32_t size;                    //!< Size of the member in bytes
    const cbor_member_key_t *keys;    //!< The key it holds, or one per array element; NULL if no single key is it
    const cbor_field_meta_t *text;    //!< The member's own presentation, used in place of its key's; or NULL
    uint8_t keyCount;                 //!< Entries in keys
} cbor_member_t;

const cbor_member_t *cbor_registry_members(uint32_t did, size_t *count);

#ifdef __cplusplus
}
#endif

#endif /* CBOR_REGISTRY_MEMBERS_H */
