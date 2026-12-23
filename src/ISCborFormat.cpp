/**
 * @file ISCborFormat.cpp
 * @brief CBOR messages as text: YAML requests and replies, and diagnostic notation. See ISCborFormat.h.
 *
 * @author Kyle Mallory on 2026-10-23
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>

#include "ISCborFormat.h"
#include "ISComm.h"
#include "ISDataMappings.h"

namespace {

int didKeyedDepth(int did, bool path = false);
int indexedDepth(int did);

/** Scope::parent of a map the registry's name tables cannot place, whose keys fall back to the DID-wide lookups */
constexpr int SCOPE_PARENT_UNKNOWN = -2;

/**
 * Where a key sits: at the root, or inside a DID's entry at some map depth. Field keys are scoped to their map, so the
 * scope also tracks which registry field the current map is (its name-table index), so each key is named within it.
 */
struct Scope
{
    int     did = -1;       //!< root DID key of the entry, or -1 at the root
    int     depth = 0;      //!< map depth inside the entry (1 = the DID's own map)
    bool    path = false;   //!< the scope of a GET key path, where an array's index is a level of its own
    int     parent = CBOR_REGISTRY_NO_PARENT;   //!< name-table index of the current map, NO_PARENT at a field-set root

    /**
     * The scope of the value at key in this map.
     *
     * A rule or port index, or a DID used as a key, starts a new field set, so the fields below it are roots again.
     * A key the registry does not know leaves the scope unplaced, and the keys below it are named DID-wide.
     *
     * @param key  the key in this map
     * @return the scope of its value
     */
    Scope child(int key) const
    {
        Scope s = *this;
        if (did < 0)
        {
            if (key >= 0 && key < 0x8000)
            {
                s.did = key;
                s.depth = 1;
                s.parent = CBOR_REGISTRY_NO_PARENT;
            }
            return s;
        }
        s.depth++;
        if (key < 0 || key >= 0x8000 || parent == SCOPE_PARENT_UNKNOWN)
            s.parent = SCOPE_PARENT_UNKNOWN;
        else if (depth == indexedDepth(did) || depth == didKeyedDepth(did, path))
            s.parent = CBOR_REGISTRY_NO_PARENT;
        else
        {
            int index = cbor_registry_field_index((uint16_t)did, parent, (uint16_t)key);
            s.parent = index >= 0 ? index : SCOPE_PARENT_UNKNOWN;
        }
        return s;
    }
};

/**
 * Gives the depth at which a DID's keys are themselves DIDs.
 *
 * CAPABILITIES lists each DID the device owns, and RMC / RMC_STORED hold an array of groups, each a map whose keys below
 * 0x8000 are the subscribed DIDs. In a message an array does not add a level, so the keys of a group are at the depth
 * of the DID's own value. In a GET key path the index of the group is a level of its own, so a DID follows it one level
 * deeper.
 *
 * @param did   the root key of the domain
 * @param path  true for the scope of a GET key path, false for a message
 * @return the depth of a domain whose keys are DIDs, 0 for any other domain
 */
int didKeyedDepth(int did, bool path)
{
    switch (did)
    {
    case CBOR_DOMAIN_CAPABILITIES: return 1;
    case CBOR_DOMAIN_RMC:
    case CBOR_DOMAIN_RMC_STORED:   return path ? 2 : 1;
    default:                    return 0;
    }
}

/**
 * Gives the depth at which a DID's keys below 0x8000 are indices, as the rules of ROUTE_FILTER are.
 *
 * @param did  the root key of the domain
 * @return the depth, or 0 for a domain with no indexed keys
 */
int indexedDepth(int did)
{
    switch (did)
    {
    case CBOR_DOMAIN_ROUTE_FILTER: return 1;
    default:                    return 0;
    }
}

/**
 * Names a DID used as a key inside a domain (an RMC subscription).
 *
 * @param did  the DID
 * @return the registry's name (an NMEA pseudo-DID), else the legacy DID's, else NULL
 */
const char* didName(int did)
{
    const char* n = cbor_registry_did_name((uint16_t)did);
    if (!n && did > (int)DID_NULL && did < (int)DID_COUNT)
        n = cISDataMappings::DataName((uint32_t)did);
    return n;
}

/**
 * Names a key in the scope it sits in: a message key or domain at the root, a field inside a domain, or a DID where
 * DIDs are keys.
 *
 * @param sc   the scope: the domain, depth and enclosing map
 * @param key  the key
 * @return the registry name, or NULL for a key it has no name for (an index, or an unknown key)
 */
const char* keyName(const Scope& sc, int key)
{
    if (sc.did < 0)
        return key >= 0x8000 ? cbor_registry_msg_key_name((uint16_t)key) : cbor_registry_did_name((uint16_t)key);
    if (key >= 0x9000)
        return cbor_registry_msg_key_name((uint16_t)key);
    if (key < 0x8000 && sc.depth == indexedDepth(sc.did))
        return nullptr;     // a rule or port index
    const char* n = nullptr;
    if (sc.parent == SCOPE_PARENT_UNKNOWN)
        n = cbor_registry_field_name((uint16_t)sc.did, (uint16_t)key);
    else if (const cbor_registry_name_t* e = cbor_registry_field_at((uint16_t)sc.did,
                 cbor_registry_field_index((uint16_t)sc.did, sc.parent, (uint16_t)key)))
        n = e->name;
    if (!n && key < 0x8000 && sc.depth == didKeyedDepth(sc.did, sc.path))
        n = didName(key);
    return n;
}

/** Parses a whole string as an unsigned or signed integer (decimal, or 0x hex) */
bool parseInt(const std::string& s, int64_t& v, bool& isUnsigned, uint64_t& u)
{
    if (s.empty())
        return false;
    const char* p = s.c_str();
    char* end = nullptr;
    errno = 0;
    if (*p == '-')
    {
        v = strtoll(p, &end, 0);
        u = 0;
        isUnsigned = false;
    }
    else
    {
        u = strtoull(p, &end, 0);
        v = (int64_t)u;
        isUnsigned = true;
    }
    return errno == 0 && end && *end == '\0';
}

/** Parses a whole string as a number */
bool parseDouble(const std::string& s, double& d)
{
    if (s.empty())
        return false;
    char* end = nullptr;
    d = strtod(s.c_str(), &end);
    return end && *end == '\0';
}

/**
 * Resolves a key written as text in the scope it sits in.
 *
 * @param sc  the scope: the domain, depth and enclosing map
 * @param s   the text: a number, a message key, a domain at the root, a field name, or a DID where DIDs are keys
 * @return the key, or -1 if s names nothing in scope
 */
int keyFromString(const Scope& sc, const std::string& s)
{
    int64_t v;
    uint64_t u;
    bool isUnsigned;
    if (parseInt(s, v, isUnsigned, u))
        return (isUnsigned && u <= 0xFFFF) ? (int)u : -1;
    int k = cbor_registry_msg_key(s.c_str());
    if (k >= 0)
        return k;
    if (sc.did < 0)
        return cborDomainFromString(s);
    if (sc.parent == SCOPE_PARENT_UNKNOWN)
        k = cbor_registry_field_key((uint16_t)sc.did, s.c_str());
    else if (const cbor_registry_name_t* e = cbor_registry_field_at((uint16_t)sc.did,
                 cbor_registry_field_index_by_name((uint16_t)sc.did, sc.parent, s.c_str())))
        k = e->key;
    else
        k = -1;
    if (k < 0 && sc.depth == didKeyedDepth(sc.did, sc.path))
        k = cborDidFromString(s);
    return k;
}

/**
 * Splits "name[i]" into name and index; index is -1 without one.
 * @return false if the brackets hold anything but a decimal index, e.g. "name[abc]", "name[1x]" or "name[-1]"
 */
bool splitIndex(const std::string& s, std::string& name, int& index)
{
    name = s;
    index = -1;
    size_t open = s.find('[');
    if (open == std::string::npos)
        return true;
    std::string digits = s.substr(open + 1, s.size() - open - 2);
    if (s.back() != ']' || digits.empty() || digits.size() > 5 ||
        digits.find_first_not_of("0123456789") != std::string::npos)
        return false;
    name = s.substr(0, open);
    index = atoi(digits.c_str());
    return true;
}

/** True for keys whose value is a device ID or device filter; sc is the scope of the value */
bool isDevIdKey(const Scope& sc, int key)
{
    if (key == CBOR_MSG_SRC_DEV_ID || key == CBOR_MSG_DST_DEV_FILTER)
        return true;
    return sc.did == CBOR_DOMAIN_ROUTE_FILTER && sc.depth == 3 && key == CBOR_ROUTE_FILTER__MATCH_DEV;   // in a rule's map
}

/** The enum key's value takes in scope, or NULL */
const cbor_registry_enum_t* keyEnum(const Scope& sc, int key)
{
    if (key < 0)
        return nullptr;
    return cbor_registry_key_enum(sc.did < 0 ? 0 : (uint16_t)sc.did, (uint16_t)key);
}

/** The name of an enum value, or NULL */
const char* enumName(const cbor_registry_enum_t* e, uint64_t v)
{
    for (uint16_t i = 0; e && i < e->count; i++)
        if (e->values[i].key == v)
            return e->values[i].name;
    return nullptr;
}

/** MSG_TYPE as flags and operation, e.g. "REPLY|GET" */
std::string msgTypeName(uint64_t v)
{
    std::string s;
    if (v & CBOR_MSG_TYPE_FLAG_REPLY)
        s = "REPLY|";
    const char* op = enumName(cbor_registry_key_enum(0, CBOR_MSG_TYPE), v & CBOR_MSG_TYPE_OP_MASK);
    return s + (op ? op : std::to_string(v & CBOR_MSG_TYPE_OP_MASK));
}

/** A readable form of an unsigned value of key, or empty if the number is the best form */
std::string uintText(const Scope& sc, int key, uint64_t v)
{
    if (key == CBOR_MSG_TYPE && (sc.did < 0 || key >= 0x9000))
        return msgTypeName(v);
    if (isDevIdKey(sc, key))
        return cborDevFilterToString(v);
    const char* n = enumName(keyEnum(sc, key), v);
    return n ? n : "";
}

/** True if the float item at it is encoded narrower than a double (half or single precision) */
bool isNarrowFloat(const nanocbor_value_t* it)
{
    return it->cur < it->end && (*it->cur == 0xF9 || *it->cur == 0xFA);
}

/** Shortest text that reads back as the same value, at single precision when narrow */
std::string doubleText(double d, bool diag, bool narrow)
{
    if (std::isnan(d))
        return diag ? "NaN" : ".nan";
    if (std::isinf(d))
        return diag ? (d > 0 ? "Infinity" : "-Infinity") : (d > 0 ? ".inf" : "-.inf");
    char buf[40];
    for (int prec = 6; prec <= 17; prec++)
    {
        snprintf(buf, sizeof(buf), "%.*g", prec, d);
        double back = strtod(buf, nullptr);
        if (narrow ? ((float)back == (float)d) : (back == d))
            break;
    }
    std::string s = buf;
    if (diag && s.find_first_of(".en") == std::string::npos)
        s += ".0";
    return s;
}

/*============================================================================================== CBOR -> text */

/** True if every item of container c was read: a definite-length container cut short also reads as at its end */
bool emptied(const nanocbor_value_t& c)
{
    return nanocbor_container_indefinite(&c) || nanocbor_container_remaining(&c) == 0;
}

bool diagItem(nanocbor_value_t* it, std::string& out, const Scope& sc, int key, bool names, int listDid);

/** Appends a map key, named when it has a name */
void diagKey(std::string& out, const Scope& sc, int key, bool names)
{
    const char* n = names ? keyName(sc, key) : nullptr;
    char num[16];
    snprintf(num, sizeof(num), (n && key >= 0x8000) ? "0x%04X" : "%d", key);
    out += n ? std::string(n) + "(" + num + ")" : std::string(num);
}

/**
 * Appends a key path from a field-key list in diagnostic notation, naming each key within the map that holds it.
 *
 * A path is an array of keys, the first at the root of the DID's field set and each later one within the map the
 * previous key names, so each component is looked up under its parent rather than DID-wide. A component the registry
 * does not know, and every component after it, is written as a number.
 *
 * @param it     decoder positioned at the path array; advanced past it
 * @param out    text to append to
 * @param sc     scope of the list holding the path, used to write any component that is not a key
 * @param names  true to name the components; false writes numbers only
 * @param did    the DID whose field keys the path addresses
 * @return true if the path was well-formed CBOR
 */
bool diagPath(nanocbor_value_t* it, std::string& out, const Scope& sc, bool names, int did)
{
    nanocbor_value_t c;
    if (nanocbor_enter_array(it, &c) < 0)
        return false;
    out += "[";
    int parent = names ? CBOR_REGISTRY_NO_PARENT : -2;     // -2: stop naming
    for (bool first = true; !nanocbor_at_end(&c); first = false)
    {
        if (!first)
            out += ", ";
        uint64_t u;
        if (nanocbor_get_type(&c) != NANOCBOR_TYPE_UINT)
        {
            if (!diagItem(&c, out, sc, -1, false, -1))
                return false;
            parent = -2;
            continue;
        }
        if (nanocbor_get_uint64(&c, &u) < 0)
            return false;
        int index = (parent != -2 && u <= 0xFFFF) ? cbor_registry_field_index((uint16_t)did, parent, (uint16_t)u) : -1;
        const cbor_registry_name_t* f = cbor_registry_field_at((uint16_t)did, index);
        out += f ? std::string(f->name) + "(" + std::to_string(u) + ")" : std::to_string(u);
        parent = f ? index : -2;
    }
    if (!emptied(c))
        return false;
    out += "]";
    return nanocbor_leave_container(it, &c) >= 0;
}

/**
 * Appends a map or an array in diagnostic notation, with its items.
 *
 * Map keys are named in the map's scope, and each value is written in the scope of its key. A list of field keys
 * (MSG_FIELDS, MSG_ERR_KEYS, or a DID's entry in CAPABILITIES) is passed down as listDid, so its keys are named as
 * fields of that DID: a bare key at the root of the field set, an array element as a path (diagPath()).
 *
 * @param it       decoder positioned at the container; advanced past it
 * @param out      text to append to
 * @param sc       scope of the container
 * @param key      the map key the container is the value of, or -1 if none
 * @param names    true to name keys and values; false writes numbers only
 * @param isMap    true for a map, false for an array
 * @param listDid  the DID whose field keys an array lists, or -1 if it is not such a list
 * @return true if the container was well-formed CBOR
 */
bool diagContainer(nanocbor_value_t* it, std::string& out, const Scope& sc, int key, bool names, bool isMap,
                   int listDid)
{
    nanocbor_value_t c;
    if ((isMap ? nanocbor_enter_map(it, &c) : nanocbor_enter_array(it, &c)) < 0)
        return false;
    out += isMap ? "{" : "[";
    bool first = true;
    while (!nanocbor_at_end(&c))
    {
        if (!first)
            out += ", ";
        first = false;
        if (isMap)
        {
            int k = -1;
            if (nanocbor_get_type(&c) == NANOCBOR_TYPE_UINT)
            {
                uint64_t u;
                if (nanocbor_get_uint64(&c, &u) < 0)
                    return false;
                if (u <= 0xFFFF)
                {
                    k = (int)u;
                    diagKey(out, sc, k, names);
                }
                else
                    out += std::to_string(u);
            }
            else if (!diagItem(&c, out, sc, -1, false, -1))
                return false;
            out += ": ";
            Scope cs = (k >= 0) ? sc.child(k) : sc;
            int childList = -1;     // the DID whose field keys the value lists, to name them
            if (k == CBOR_MSG_ERR_KEYS || k == CBOR_MSG_FIELDS)
                childList = sc.did;
            else if (sc.did == CBOR_DOMAIN_CAPABILITIES && sc.depth == 1)
                childList = k;     // a DID's served field keys
            if (childList >= 0 && !cbor_registry_did_schema((uint16_t)childList))
                childList = -1;    // keys of a DID without a flat schema are indices (rules, ports), not field names
            if (!diagItem(&c, out, cs, k, names, childList))
                return false;
        }
        else if (listDid >= 0 && nanocbor_get_type(&c) == NANOCBOR_TYPE_ARR)
        {
            if (!diagPath(&c, out, sc, names, listDid))
                return false;
        }
        else if (!diagItem(&c, out, sc, key, names, listDid))
            return false;
    }
    if (!emptied(c))
        return false;
    out += isMap ? "}" : "]";
    return nanocbor_leave_container(it, &c) >= 0;
}

/**
 * Appends one data item in diagnostic notation.
 *
 * Integers are named by the enum or meaning of the key they are the value of; inside a list of field keys (listDid)
 * an integer is a key at the root of that DID's field set and is named as one. Containers recurse through
 * diagContainer().
 *
 * @param it       decoder positioned at the item; advanced past it
 * @param out      text to append to
 * @param sc       scope the item is in
 * @param key      the map key the item is the value of, or -1 if none
 * @param names    true to name keys and values; false writes numbers only
 * @param listDid  the DID whose field keys the enclosing list holds, or -1 if the item is not in such a list
 * @return true if the item was well-formed CBOR
 */
bool diagItem(nanocbor_value_t* it, std::string& out, const Scope& sc, int key, bool names, int listDid)
{
    char buf[64];
    switch (nanocbor_get_type(it))
    {
    case NANOCBOR_TYPE_UINT:
    {
        uint64_t u;
        if (nanocbor_get_uint64(it, &u) < 0)
            return false;
        const cbor_registry_name_t* field = (names && listDid >= 0 && u <= 0x7FFF) ?
            cbor_registry_field_at((uint16_t)listDid,
                                   cbor_registry_field_index((uint16_t)listDid, CBOR_REGISTRY_NO_PARENT, (uint16_t)u)) :
            nullptr;
        if (field)
        {
            out += std::string(field->name) + "(" + std::to_string(u) + ")";
            return true;
        }
        std::string t = names ? uintText(sc, key, u) : "";
        if (names && sc.did < 0 && key == CBOR_MSG_TIME_GPS_NS)
        {
            uint32_t week;
            double tow;
            cborGpsNsToWeekTow(u, week, tow);
            snprintf(buf, sizeof(buf), "week %u tow %.6f", week, tow);
            t = buf;
        }
        else if (names && sc.did < 0 && key == CBOR_MSG_UPTIME_NS)
        {
            snprintf(buf, sizeof(buf), "uptime %.6f s", (double)u * 1e-9);
            t = buf;
        }
        out += t.empty() ? std::to_string(u) : t;
        return true;
    }
    case NANOCBOR_TYPE_NINT:
    {
        int64_t v;
        if (nanocbor_get_int64(it, &v) < 0)
            return false;
        out += std::to_string(v);
        return true;
    }
    case NANOCBOR_TYPE_BSTR:
    {
        const uint8_t* p;
        size_t n;
        if (nanocbor_get_bstr(it, &p, &n) < 0)
            return false;
        out += "h'";
        for (size_t i = 0; i < n; i++)
        {
            snprintf(buf, sizeof(buf), "%02x", p[i]);
            out += buf;
        }
        out += "'";
        return true;
    }
    case NANOCBOR_TYPE_TSTR:
    {
        const uint8_t* p;
        size_t n;
        if (nanocbor_get_tstr(it, &p, &n) < 0)
            return false;
        out += '"';
        for (size_t i = 0; i < n; i++)
        {
            char ch = (char)p[i];
            if (ch == '"' || ch == '\\')
                out += '\\';
            out += ch;
        }
        out += '"';
        return true;
    }
    case NANOCBOR_TYPE_ARR:
        return diagContainer(it, out, sc, key, names, false, listDid);
    case NANOCBOR_TYPE_MAP:
        return diagContainer(it, out, sc, key, names, true, listDid);
    case NANOCBOR_TYPE_TAG:
    {
        uint64_t tag;
        if (nanocbor_get_tag64(it, &tag) < 0)
            return false;
        out += std::to_string(tag) + "(";
        if (!diagItem(it, out, sc, key, names, listDid))
            return false;
        out += ")";
        return true;
    }
    case NANOCBOR_TYPE_FLOAT:
    {
        bool b;
        uint8_t simple;
        double d;
        bool narrow = isNarrowFloat(it);
        if (nanocbor_get_bool(it, &b) >= 0)
            out += b ? "true" : "false";
        else if (nanocbor_get_null(it) >= 0)
            out += "null";
        else if (nanocbor_get_undefined(it) >= 0)
            out += "undefined";
        else if (nanocbor_get_double(it, &d) >= 0)
            out += doubleText(d, true, narrow);
        else if (nanocbor_get_simple(it, &simple) >= 0)
            out += "simple(" + std::to_string(simple) + ")";
        else
            return false;
        return true;
    }
    default:
        return false;
    }
}

/** Converts one data item to YAML; key is the map key the item is the value of (-1 if none) */
bool yamlItem(nanocbor_value_t* it, YAML::Node& node, const Scope& sc, int key)
{
    switch (nanocbor_get_type(it))
    {
    case NANOCBOR_TYPE_UINT:
    {
        uint64_t u;
        if (nanocbor_get_uint64(it, &u) < 0)
            return false;
        std::string t = uintText(sc, key, u);
        node = t.empty() ? YAML::Node(u) : YAML::Node(t);
        return true;
    }
    case NANOCBOR_TYPE_NINT:
    {
        int64_t v;
        if (nanocbor_get_int64(it, &v) < 0)
            return false;
        node = v;
        return true;
    }
    case NANOCBOR_TYPE_BSTR:
    case NANOCBOR_TYPE_TAG:
    {
        std::string d;
        if (!diagItem(it, d, sc, key, false, -1))
            return false;
        node = d;
        return true;
    }
    case NANOCBOR_TYPE_TSTR:
    {
        const uint8_t* p;
        size_t n;
        if (nanocbor_get_tstr(it, &p, &n) < 0)
            return false;
        node = std::string((const char*)p, n);
        return true;
    }
    case NANOCBOR_TYPE_ARR:
    {
        nanocbor_value_t c;
        if (nanocbor_enter_array(it, &c) < 0)
            return false;
        node = YAML::Node(YAML::NodeType::Sequence);
        while (!nanocbor_at_end(&c))
        {
            YAML::Node e;
            if (!yamlItem(&c, e, sc, key))
                return false;
            node.push_back(e);
        }
        return emptied(c) && nanocbor_leave_container(it, &c) >= 0;
    }
    case NANOCBOR_TYPE_MAP:
    {
        nanocbor_value_t c;
        if (nanocbor_enter_map(it, &c) < 0)
            return false;
        node = YAML::Node(YAML::NodeType::Map);
        while (!nanocbor_at_end(&c))
        {
            uint64_t u;
            if (nanocbor_get_type(&c) != NANOCBOR_TYPE_UINT || nanocbor_get_uint64(&c, &u) < 0 || u > 0xFFFF)
                return false;
            int k = (int)u;
            YAML::Node v;
            if (!yamlItem(&c, v, sc.child(k), k))
                return false;
            const char* n = keyName(sc, k);
            node[n ? std::string(n) : std::to_string(k)] = v;
        }
        return emptied(c) && nanocbor_leave_container(it, &c) >= 0;
    }
    case NANOCBOR_TYPE_FLOAT:
    {
        bool b;
        double d;
        bool narrow = isNarrowFloat(it);
        if (nanocbor_get_bool(it, &b) >= 0)
            node = b;
        else if (nanocbor_get_null(it) >= 0 || nanocbor_get_undefined(it) >= 0)
            node = YAML::Node(YAML::NodeType::Null);
        else if (nanocbor_get_double(it, &d) >= 0)
            node = YAML::Load(doubleText(d, false, narrow));   // as written, so a float32 prints at its own precision
        else
            return false;
        return true;
    }
    default:
        return false;
    }
}

/*============================================================================================== YAML -> CBOR */

/** Encodes CBOR into a growing buffer */
class Writer
{
public:
    Writer() : buf_(ISB_MAX_DATASET_SIZE) { nanocbor_encoder_init(&enc, buf_.data(), buf_.size()); }
    nanocbor_encoder_t enc;
    /** @return false if what was encoded did not fit (nanocbor counts the bytes it could not write) */
    bool ok() const { return enc.len <= buf_.size(); }
    std::vector<uint8_t> bytes() const { return std::vector<uint8_t>(buf_.data(), (const uint8_t*)enc.cur); }
private:
    std::vector<uint8_t> buf_;
};

/** The text of a YAML scalar */
std::string scalar(const YAML::Node& n)
{
    return n.IsScalar() ? n.Scalar() : std::string();
}

/** Encodes a scalar given without a field type: enum name, device filter, bool, integer, number or text */
bool encodeGenericScalar(nanocbor_encoder_t* enc, const Scope& sc, int key, const std::string& s, std::string& error)
{
    const cbor_registry_enum_t* e = keyEnum(sc, key);
    for (uint16_t i = 0; e && i < e->count; i++)
        if (s == e->values[i].name)
            return nanocbor_fmt_uint(enc, e->values[i].key) >= 0;
    int64_t v;
    uint64_t u;
    bool isUnsigned;
    double d;
    if (parseInt(s, v, isUnsigned, u))
        return (isUnsigned ? nanocbor_fmt_uint(enc, u) : nanocbor_fmt_int(enc, v)) >= 0;
    if (isDevIdKey(sc, key))
    {
        uint64_t filter;
        if (!cborDevFilterFromString(s, filter))
        {
            error = "not a device filter: " + s;
            return false;
        }
        return nanocbor_fmt_uint(enc, filter) >= 0;
    }
    if (s == "true" || s == "false")
        return nanocbor_fmt_bool(enc, s == "true") >= 0;
    if (s == "null" || s == "~")
        return nanocbor_fmt_null(enc) >= 0;
    if (parseDouble(s, d))
        return ((double)(float)d == d ? nanocbor_fmt_float(enc, (float)d) : nanocbor_fmt_double(enc, d)) >= 0;
    if (e)
    {
        error = "unknown " + std::string(e->name) + " value: " + s;
        return false;
    }
    return nanocbor_put_tstr(enc, s.c_str()) >= 0;
}

bool encodeGeneric(nanocbor_encoder_t* enc, const Scope& sc, int key, const YAML::Node& n, std::string& error);

/** Encodes a YAML map without a schema: keys resolved in scope */
bool encodeGenericMap(nanocbor_encoder_t* enc, const Scope& sc, const YAML::Node& n, std::string& error)
{
    if (nanocbor_fmt_map(enc, n.size()) < 0)
        return false;
    for (auto kv : n)
    {
        std::string ks = kv.first.as<std::string>();
        int k = keyFromString(sc, ks);
        if (k < 0)
        {
            error = "unknown key: " + ks;
            return false;
        }
        if (nanocbor_fmt_uint(enc, (uint64_t)k) < 0 || !encodeGeneric(enc, sc.child(k), k, kv.second, error))
            return false;
    }
    return true;
}

bool encodeGeneric(nanocbor_encoder_t* enc, const Scope& sc, int key, const YAML::Node& n, std::string& error)
{
    if (!n || n.IsNull())
        return nanocbor_fmt_null(enc) >= 0;
    if (n.IsScalar())
        return encodeGenericScalar(enc, sc, key, n.Scalar(), error);
    if (n.IsSequence())
    {
        if (nanocbor_fmt_array(enc, n.size()) < 0)
            return false;
        for (auto e : n)
            if (!encodeGeneric(enc, sc, key, e, error))
                return false;
        return true;
    }
    return encodeGenericMap(enc, sc, n, error);
}

/** Encodes one scalar of a schema field from text */
bool encodeFieldScalar(nanocbor_encoder_t* enc, const cbor_field_t* f, const Scope& sc, const std::string& s,
                       std::string& error)
{
    const cbor_registry_enum_t* e = keyEnum(sc, f->key);
    for (uint16_t i = 0; e && i < e->count; i++)
        if (s == e->values[i].name)
            return nanocbor_fmt_uint(enc, e->values[i].key) >= 0;

    int64_t v;
    uint64_t u;
    bool isUnsigned;
    double d;
    switch (f->type)
    {
    case CBOR_T_UINT:
        if (!parseInt(s, v, isUnsigned, u) || !isUnsigned || (f->size < 8 && u >> (f->size * 8)))
            break;
        return nanocbor_fmt_uint(enc, u) >= 0;
    case CBOR_T_INT:
    {
        if (!parseInt(s, v, isUnsigned, u) || (isUnsigned && u > (uint64_t)INT64_MAX))
            break;
        int64_t lim = (f->size < 8) ? ((int64_t)1 << (f->size * 8 - 1)) : 0;
        if (f->size < 8 && (v >= lim || v < -lim))
            break;
        return nanocbor_fmt_int(enc, v) >= 0;
    }
    case CBOR_T_FLOAT:
        if (!parseDouble(s, d) || !std::isfinite(f->size == 4 ? (double)(float)d : d))
            break;      // NaN, infinity, or out of the field's range
        return (f->size == 4 ? nanocbor_fmt_float(enc, (float)d) : nanocbor_fmt_double(enc, d)) >= 0;
    case CBOR_T_BOOL:
        if (s == "true" || s == "1")
            return nanocbor_fmt_bool(enc, true) >= 0;
        if (s == "false" || s == "0")
            return nanocbor_fmt_bool(enc, false) >= 0;
        break;
    case CBOR_T_TEXT:
        if (s.size() >= f->count)
            break;
        return nanocbor_put_tstr(enc, s.c_str()) >= 0;
    case CBOR_T_BYTES:
    {
        if (s.size() != (size_t)f->count * 2)
            break;
        std::vector<uint8_t> b(f->count);
        for (size_t i = 0; i < b.size(); i++)
            b[i] = (uint8_t)strtoul(s.substr(i * 2, 2).c_str(), nullptr, 16);
        return nanocbor_put_bstr(enc, b.data(), b.size()) >= 0;
    }
    default:
        break;
    }
    const char* n = keyName(sc, f->key);
    error = "invalid value for " + std::string(n ? n : std::to_string(f->key)) + ": " + s;
    return false;
}

/** True if f is an array of numbers or bools (not text or bytes, which are one value) */
bool isArrayField(const cbor_field_t* f)
{
    return f->count > 0 && f->type != CBOR_T_TEXT && f->type != CBOR_T_BYTES && f->type != CBOR_T_MAP;
}

bool encodeSchemaMap(nanocbor_encoder_t* enc, const cbor_schema_t* schema, const Scope& sc, const YAML::Node& n,
                     const uint8_t* current, std::string& error);

/** Encodes a schema field's value. elements: values set by index (name[i]), which need current. */
bool encodeField(nanocbor_encoder_t* enc, const cbor_field_t* f, const Scope& sc, const YAML::Node* whole,
                 const std::map<int, YAML::Node>& elements, const uint8_t* current, std::string& error)
{
    if (f->type == CBOR_T_MAP)
    {
        if (!whole || !whole->IsMap())
        {
            error = "a map is needed for " + std::string(keyName(sc, f->key) ? keyName(sc, f->key) : "field");
            return false;
        }
        return encodeSchemaMap(enc, f->sub, sc.child(f->key), *whole, current ? current + f->offset : nullptr, error);
    }
    if (!isArrayField(f))
    {
        if (!whole || !whole->IsScalar())
        {
            error = "a single value is needed for " + std::string(keyName(sc, f->key) ? keyName(sc, f->key) : "field");
            return false;
        }
        return encodeFieldScalar(enc, f, sc, whole->Scalar(), error);
    }

    cbor_field_t elem = *f;
    elem.count = 0;
    elem.offset = 0;
    if (whole)
    {
        std::vector<std::string> vals;
        if (whole->IsSequence())
            for (auto e : *whole)
                vals.push_back(scalar(e));
        else
            vals.push_back(scalar(*whole));
        if (vals.size() > f->count)
        {
            error = std::string(keyName(sc, f->key) ? keyName(sc, f->key) : "field") + " has only " +
                    std::to_string(f->count) + " elements";
            return false;
        }
        if (nanocbor_fmt_array(enc, vals.size()) < 0)
            return false;
        for (const std::string& v : vals)
            if (!encodeFieldScalar(enc, &elem, sc, v, error))
                return false;
        return true;
    }

    // Elements set by index: the array is sent whole, the other elements taken from the current values
    if (!current)
    {
        error = "current values are needed to set one element of " +
                std::string(keyName(sc, f->key) ? keyName(sc, f->key) : "field");
        return false;
    }
    if (nanocbor_fmt_array(enc, f->count) < 0)
        return false;
    for (int i = 0; i < f->count; i++)
    {
        auto it = elements.find(i);
        if (it != elements.end())
        {
            if (!encodeFieldScalar(enc, &elem, sc, scalar(it->second), error))
                return false;
        }
        else if (cbor_codec_encode_value(enc, &elem, current + f->offset + (size_t)i * f->size) < 0)
            return false;
    }
    for (auto& e : elements)
        if (e.first < 0 || e.first >= f->count)
        {
            error = "index " + std::to_string(e.first) + " is outside " +
                    std::string(keyName(sc, f->key) ? keyName(sc, f->key) : "field");
            return false;
        }
    return true;
}

/** Encodes a YAML map onto a schema: names resolved to fields, name[i] grouped into one array per field */
bool encodeSchemaMap(nanocbor_encoder_t* enc, const cbor_schema_t* schema, const Scope& sc, const YAML::Node& n,
                     const uint8_t* current, std::string& error)
{
    struct Entry
    {
        const cbor_field_t*         field = nullptr;
        const YAML::Node*           whole = nullptr;
        std::map<int, YAML::Node>   elements;
        YAML::Node                  raw;        //!< value of a key the schema does not know, sent as given
        bool                        isRaw = false;
    };
    std::vector<std::pair<int, Entry>> entries;
    std::vector<YAML::Node> values;     // keeps each value alive for Entry::whole
    values.reserve(n.size());
    for (auto kv : n)
    {
        std::string ks = kv.first.as<std::string>();
        int index;
        std::string name;
        if (!splitIndex(ks, name, index))
        {
            error = "invalid index: " + ks;
            return false;
        }
        int k = keyFromString(sc, name);
        if (k < 0)
        {
            error = "unknown field: " + ks;
            return false;
        }
        Entry* e = nullptr;
        for (auto& p : entries)
            if (p.first == k)
                e = &p.second;
        if (!e)
        {
            entries.push_back({ k, Entry() });
            e = &entries.back().second;
        }
        e->field = cbor_codec_find_field(schema, (uint16_t)k);
        if (!e->field)
        {
            e->isRaw = true;
            e->raw = kv.second;
        }
        else if ((index >= 0 && e->whole) || (index < 0 && !e->elements.empty()))
        {
            error = name + " is given both whole and by element";
            return false;
        }
        else if (index >= 0)
            e->elements[index] = kv.second;
        else
        {
            values.push_back(kv.second);
            e->whole = &values.back();
        }
    }
    if (nanocbor_fmt_map(enc, entries.size()) < 0)
        return false;
    for (auto& p : entries)
    {
        if (nanocbor_fmt_uint(enc, (uint64_t)p.first) < 0)
            return false;
        bool ok = p.second.isRaw ? encodeGeneric(enc, sc.child(p.first), p.first, p.second.raw, error) :
                  encodeField(enc, p.second.field, sc, p.second.whole, p.second.elements, current, error);
        if (!ok)
            return false;
    }
    return true;
}

/** Collects GET key paths from a YAML value under prefix */
bool collectPaths(const YAML::Node& n, const Scope& sc, cbor_path_t prefix, std::vector<cbor_path_t>& paths,
                  std::string& error)
{
    auto add = [&](const std::string& ks, const YAML::Node* sub) -> bool
    {
        int index;
        std::string name;
        if (!splitIndex(ks, name, index))
        {
            error = "invalid index: " + ks;
            return false;
        }
        int k = keyFromString(sc, name);
        if (k < 0)
        {
            error = "unknown field: " + ks;
            return false;
        }
        if (prefix.depth >= CBOR_PATH_MAX_DEPTH)
        {
            error = "key path deeper than " + std::to_string(CBOR_PATH_MAX_DEPTH);
            return false;
        }
        cbor_path_t p = prefix;
        p.key[p.depth++] = (uint16_t)k;
        if (sub && !sub->IsNull())
            return collectPaths(*sub, sc.child(k), p, paths, error);
        paths.push_back(p);
        return true;
    };
    if (!n || n.IsNull())
        return true;
    if (n.IsScalar())
        return add(n.Scalar(), nullptr);
    if (n.IsSequence())
    {
        for (auto e : n)
            if (!(e.IsScalar() ? add(e.Scalar(), nullptr) : collectPaths(e, sc, prefix, paths, error)))
                return false;
        return true;
    }
    for (auto kv : n)
    {
        YAML::Node v = kv.second;
        if (!add(kv.first.as<std::string>(), &v))
            return false;
    }
    return true;
}

/** Applies a root message key to the request's options, or encodes it to send as given */
bool applyEnvelopeKey(CborRequest& req, int key, const YAML::Node& v, std::vector<std::pair<uint16_t,
                      std::vector<uint8_t>>>& raw, std::string& error)
{
    std::string s = scalar(v);
    Scope root;
    switch (key)
    {
    case CBOR_MSG_TYPE:
    {
        const cbor_registry_enum_t* e = cbor_registry_key_enum(0, CBOR_MSG_TYPE);
        for (uint16_t i = 0; e && i < e->count; i++)
            if (s == e->values[i].name)
            {
                req.type = (uint8_t)e->values[i].key;
                return true;
            }
        req.type = (uint8_t)strtoul(s.c_str(), nullptr, 0);
        return true;
    }
    case CBOR_MSG_DST_DEV_FILTER:
    {
        uint64_t filter;
        if (!cborDevFilterFromString(s, filter))
        {
            error = "not a device filter: " + s;
            return false;
        }
        req.to(filter);
        return true;
    }
    case CBOR_MSG_ACK_TYPE:
    {
        const cbor_registry_enum_t* e = cbor_registry_key_enum(0, CBOR_MSG_ACK_TYPE);
        for (uint16_t i = 0; e && i < e->count; i++)
            if (s == e->values[i].name)
            {
                req.ack((uint8_t)e->values[i].key);
                return true;
            }
        req.ack((uint8_t)strtoul(s.c_str(), nullptr, 0));
        return true;
    }
    case CBOR_MSG_OPTION_NO_TIME:
        req.omitTime = (s == "true" || s == "1");
        return true;
    case CBOR_MSG_REQ_ID:
        error = "MSG_REQ_ID is assigned when the request is sent";
        return false;
    default:
    {
        Writer w;
        if (!encodeGeneric(&w.enc, root, key, v, error) || !w.ok())
        {
            if (error.empty())
                error = "values do not fit one message";
            return false;
        }
        raw.emplace_back((uint16_t)key, w.bytes());
        return true;
    }
    }
}

}   // namespace

/**
 * Resolves a domain written as its registry name or a number (decimal or 0x hex): a message's root key.
 *
 * A legacy DID name is not a domain: its struct's fields are keys of the domains it maps to.
 *
 * @param s  the text
 * @return the root key, or -1 if s names no domain
 */
int cborDomainFromString(const std::string& s)
{
    int64_t v;
    uint64_t u;
    bool isUnsigned;
    if (parseInt(s, v, isUnsigned, u))
        return (isUnsigned && u < 0x8000) ? (int)u : -1;
    return cbor_registry_did_key(s.c_str());
}

/**
 * Resolves a DID used as a key inside a domain (an RMC subscription).
 *
 * @param s  the text: the DID's legacy name (DID_INS_2), the registry name of an NMEA pseudo-DID, or a number (decimal
 *           or 0x hex)
 * @return the DID, or -1 if s names none
 */
int cborDidFromString(const std::string& s)
{
    int64_t v;
    uint64_t u;
    bool isUnsigned;
    if (parseInt(s, v, isUnsigned, u))
        return (isUnsigned && u < 0x8000) ? (int)u : -1;
    int k = cbor_registry_did_key(s.c_str());
    if (k >= 0)
        return k;
    uint32_t did = cISDataMappings::NameToDid(s);
    return (did > DID_NULL && did < DID_COUNT) ? (int)did : -1;   // NameToDid() returns 0 when the name is unknown
}

/**
 * Builds a CBOR request from its YAML text form.
 *
 * The root keys are domains, named or numbered; RMC and RMC_STORED take an array of subscription groups, and the other
 * domains a map of field values (written as sent for a write, or as a selection of fields for a read). A field written
 * as an element of an array (name[i]) is merged into the current values of its siblings.
 *
 * @param node     the parsed YAML
 * @param op       the message operation (eCborMsgType): GET or DATA
 * @param req      [out] the request, built on success
 * @param error    [out] the reason, on failure
 * @param current  the device's current values, for the partial writes of array elements
 * @return true if the request was built
 */
bool cborRequestFromYaml(const YAML::Node& node, uint8_t op, CborRequest& req, std::string& error,
                         const CborCurrentValues& current)
{
    if (!node.IsMap())
    {
        error = "expected a map, e.g. {CONFIG_SYSTEM: {navPeriodMs}}";
        return false;
    }
    Scope root;
    std::vector<std::pair<uint16_t, std::vector<uint8_t>>> raw;
    for (auto kv : node)
    {   // envelope keys first: MSG_TYPE may change how the DIDs are read
        std::string ks = kv.first.as<std::string>();
        int k = keyFromString(root, ks);
        if (k < 0)
        {
            error = "unknown DID or message key: " + ks;
            return false;
        }
        if (k >= 0x8000 && !applyEnvelopeKey(req, k, kv.second, raw, error))
            return false;
    }
    if (req.type == 0)
        req.type = op;
    uint8_t reqOp = cbor_msg_op(req.type);

    std::vector<std::pair<uint16_t, std::vector<uint8_t>>> dids;
    for (auto kv : node)
    {
        int did = keyFromString(root, kv.first.as<std::string>());
        if (did >= 0x8000)
            continue;
        Scope sc = root.child(did);
        if (reqOp == CBOR_MSG_TYPE_GET || reqOp == CBOR_MSG_TYPE_GET_DEFAULTS)
        {
            sc.path = true;
            std::vector<cbor_path_t> paths;
            cbor_path_t none = {};
            if (!collectPaths(kv.second, sc, none, paths, error))
                return false;
            CborRequest tmp;
            tmp.get((uint16_t)did, paths);
            dids.push_back(tmp.entries.front());
            continue;
        }
        Writer w;
        const cbor_schema_t* schema = cbor_registry_did_schema((uint16_t)did);
        bool ok;
        // A domain without a schema may hold an array (RMC and RMC_STORED: an array of groups)
        if (!kv.second.IsMap() && !(kv.second.IsSequence() && !schema))
        {
            error = "a map of field values is needed for " + kv.first.as<std::string>();
            return false;
        }
        if (schema)
            ok = encodeSchemaMap(&w.enc, schema, sc, kv.second,
                                 current ? (const uint8_t*)current((uint16_t)did) : nullptr, error);
        else if (kv.second.IsSequence())
            ok = encodeGeneric(&w.enc, sc, did, kv.second, error);
        else
            ok = encodeGenericMap(&w.enc, sc, kv.second, error);
        if (!ok || !w.ok())
        {
            if (error.empty())
                error = "values do not fit one message";
            return false;
        }
        dids.emplace_back((uint16_t)did, w.bytes());
    }
    req.entries.insert(req.entries.end(), raw.begin(), raw.end());
    req.entries.insert(req.entries.end(), dids.begin(), dids.end());
    return true;
}

YAML::Node cborToYaml(const uint8_t* msg, size_t len, bool includeEnvelope)
{
    nanocbor_value_t it, map;
    nanocbor_decoder_init(&it, msg, len);
    if (nanocbor_enter_map(&it, &map) < 0)
        return YAML::Node();
    YAML::Node out(YAML::NodeType::Map);
    Scope root;
    while (!nanocbor_at_end(&map))
    {
        uint64_t u;
        if (nanocbor_get_type(&map) != NANOCBOR_TYPE_UINT || nanocbor_get_uint64(&map, &u) < 0 || u > 0xFFFF)
            return YAML::Node();
        int k = (int)u;
        if (k >= 0x8000 && !includeEnvelope)
        {
            if (nanocbor_skip(&map) < 0)
                return YAML::Node();
            continue;
        }
        YAML::Node v;
        if (!yamlItem(&map, v, root.child(k), k))
            return YAML::Node();
        const char* n = keyName(root, k);
        out[n ? std::string(n) : std::to_string(k)] = v;
    }
    return emptied(map) ? out : YAML::Node();
}

std::string cborToDiag(const uint8_t* cbor, size_t len, bool names)
{
    nanocbor_value_t it;
    nanocbor_decoder_init(&it, cbor, len);
    std::string out;
    Scope root;
    if (!diagItem(&it, out, root, -1, names, -1))
        out += "<malformed>";
    return out;
}
