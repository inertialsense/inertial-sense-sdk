/**
 * @file ISDataMappings.cpp
 * @brief Name, type, unit and description of every field of every data set (DID), used by hosts to read,
 *        display, log and set data sets by field name.
 *
 * @author Jeff Johnson on 2017-02-10
 * @copyright Copyright (c) 2014-2026 Inertial Sense, Inc. All rights reserved. See the MIT license text below.
 */

/*
MIT LICENSE

Copyright (c) 2014-2026 Inertial Sense, Inc. - http://inertialsense.com

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files(the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions :

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

/**
 * @file ISDataMappings.cpp
 * @brief Builds the field-level description of every DID (name, offset, size, type, units, description) and implements the lookups and string conversions on top of it.
 *
 * Each Populate function maps one DID's structure from data_sets.h into the table that cISDataMappings serves, so a host can name a field, read it from a
 * raw buffer, and turn it into text (or back) without knowing the structure at compile time. A new DID needs its name in the name table, a Populate
 * function, a call to it from the cISDataMappings constructor, and its default output period.
 *
 * @author Jeff Johnson on 2017-02-10
 * @copyright Copyright (c) 2014-2026 Inertial Sense, Inc. All rights reserved.
 */

#include <map>
#include <vector>
#include <set>
#include <algorithm>
#include <cstdlib>
#include <cstddef>
#include <cinttypes>
#include <cstdio>
#include <cassert>
#include <cstring>
#include <iostream>
#include <sstream>

#include "ISDataMappings.h"
#include "ISStatusDecode.h"
#include "DataJSON.h"
#include "ISUtilities.h"
#include "ISConstants.h"
#include "ISDevice.h"
#include "IS_calibration.h"
#include "data_sets.h"
#include "cbor/cbor_registry_members.h"
#include "util/util.h"

using namespace std;

#define SYM_DEG             "°"
#define SYM_DEG_C           "°C"
#define SYM_DEG_DEG_M       "°,°,m"
#define SYM_DEG_PER_S       "°/s"
#define SYM_M_PER_S         "m/s"
#define SYM_M_PER_S_2       "m/s²"
#define SYM_DEG_C_PER_S     "°C/s"

const char s_insStatusDescription[] = "INS Status flags [0,0,MagStatus,SolStatus,     NavMode,GnssMagUsed,Variance,VarianceCoarse]";
const char s_hdwStatusDescription[] = "Hdw Status flags [Fault,BIT,RxErrCount,ComErr, SenSatHist,SensorSat,GnssSatRx,Motion]";
const char s_imuStatusDescription[] = "IMU Status flags [Sensor valid]";

// Stringify the macro value
#define STRINGIFY(x) #x
#define TOSTRING(x) STRINGIFY(x)

const unsigned char g_asciiToLowerMap[256] =
{
    0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,
    41,42,43,44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63,64,'a','b','c','d','e','f','g','h','i','j','k','l','m','n','o','p','q',
    'r','s','t','u','v','w','x','y','z',91,92,93,94,95,96,97,98,99,100,101,102,103,104,105,106,107,108,109,110,111,112,113,114,115,116,117,118,
    119,120,121,122,123,124,125,126,127,128,129,130,131,132,133,134,135,136,137,138,139,140,141,142,143,144,145,146,147,148,149,150,151,152,153,
    154,155,156,157,158,159,160,161,162,163,164,165,166,167,168,169,170,171,172,173,174,175,176,177,178,179,180,181,182,183,184,185,186,187,188,
    189,190,191,192,193,194,195,196,197,198,199,200,201,202,203,204,205,206,207,208,209,210,211,212,213,214,215,216,217,218,219,220,221,222,223,
    224,225,226,227,228,229,230,231,232,233,234,235,236,237,238,239,240,241,242,243,244,245,246,247,248,249,250,251,252,253,254,255
};

#define STR_ENDS_WITH(str, suffix)  ((str.length() >= suffix.length()) && (str.compare(str.length() - suffix.length(), std::string_view::npos, suffix)) == 0)
#define STR_STARTS_WITH(str, prefix)  ((str.length() >= prefix.length()) && (str.compare(0, prefix.length(), prefix) == 0))



/**
 * @brief a basic renderer to convert data types to basic/simple strings
 * @param info
 * @param value
 * @return
 */
std::string renderVariableToString(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    int precision = (info.flags & DATA_FLAGS_FIXED_DECIMAL_MASK);

    try {
        switch (info.type) {
            case DATA_TYPE_INT8:    return utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%02X" : "%d"), std::any_cast<int8_t>(value));
            case DATA_TYPE_UINT8:   return utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%02X" : "%u"), std::any_cast<uint8_t>(value));
            case DATA_TYPE_INT16:   return utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%04X" : "%d"), std::any_cast<int16_t>(value));
            case DATA_TYPE_UINT16:  return utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%04X" : "%u"), std::any_cast<uint16_t>(value));
            case DATA_TYPE_INT32:   return utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%08X" : "%d"), std::any_cast<int32_t>(value));
            case DATA_TYPE_UINT32:  return utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%08X" : "%u"), std::any_cast<uint32_t>(value));
            case DATA_TYPE_INT64:   return utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%016llX" : "%lld"), std::any_cast<int64_t>(value));
            case DATA_TYPE_UINT64:  return utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%016llX" : "%llu"), std::any_cast<uint64_t>(value));
            case DATA_TYPE_F32: {
                if (precision) return utils::string_format("%.*f", precision - 1, std::any_cast<float>(value) * info.conversion);
                else return utils::string_format("%.8g", std::any_cast<float>(value) * info.conversion);
            }
            case DATA_TYPE_F64: {
                if (precision) return utils::string_format("%.*f", precision - 1, std::any_cast<double>(value) * info.conversion);
                else return utils::string_format("%.8g", std::any_cast<double>(value) * info.conversion);
            };

            case DATA_TYPE_STRING:        // TODO: Not sure what to do here....
            case DATA_TYPE_BINARY:        // TODO: Not sure what to do here, either...
            default:
                return "";
        }
    } catch (std::bad_any_cast& e) {
    }
    return "";
}

/**
 * @brief a basic renderer to convert data types to basic/simple strings
 * @param info
 * @param value
 * @return
 */
std::string renderVariableAndStatsToString(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    int precision = (info.flags & DATA_FLAGS_FIXED_DECIMAL_MASK);
    std::stringstream ss;
    try {
        switch (info.type) {
            case DATA_TYPE_INT8:    ss << utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%02X" : "%d"), std::any_cast<int8_t>(value)); break;
            case DATA_TYPE_UINT8:   ss << utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%02X" : "%u"), std::any_cast<uint8_t>(value)); break;
            case DATA_TYPE_INT16:   ss << utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%04X" : "%d"), std::any_cast<int16_t>(value)); break;
            case DATA_TYPE_UINT16:  ss << utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%04X" : "%u"), std::any_cast<uint16_t>(value)); break;
            case DATA_TYPE_INT32:   ss << utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%08X" : "%d"), std::any_cast<int32_t>(value)); break;
            case DATA_TYPE_UINT32:  ss << utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%08X" : "%u"), std::any_cast<uint32_t>(value)); break;
            case DATA_TYPE_INT64:   ss << utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%016llX" : "%lld"), std::any_cast<int64_t>(value)); break;
            case DATA_TYPE_UINT64:  ss << utils::string_format( (info.flags & DATA_FLAGS_DISPLAY_HEX ? "0x%016llX" : "%llu"), std::any_cast<uint64_t>(value)); break;
            case DATA_TYPE_F32: {
                if (precision) ss << utils::string_format("%.*f", precision - 1, std::any_cast<float>(value) * info.conversion);
                else ss << utils::string_format("%.8g", std::any_cast<float>(value) * info.conversion);
                break;
            }
            case DATA_TYPE_F64: {
                if (precision) ss << utils::string_format("%.*f", precision - 1, std::any_cast<double>(value) * info.conversion);
                else ss << utils::string_format("%.8g", std::any_cast<double>(value) * info.conversion);
                break;
            };

            case DATA_TYPE_STRING:        // TODO: Not sure what to do here....
            case DATA_TYPE_BINARY:        // TODO: Not sure what to do here, either...
            default:
                return "";
        }
    } catch (std::bad_any_cast& e) {
    }

    if (!info.units.empty()) ss << " " << info.units[0];
    return ss.str();
}


/**
 * @brief a custom data renderer for serialNumber fields (SN-8985): unsigned decimal, with an unprogrammed serial (0 or 0xFFFFFFFF)
 * shown as the "SN-unset" marker instead of 4294967295. Only renderExtended uses it; renderBasic stays numeric for CSV/log output.
 */
std::string renderSerialNumber(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4))
        return "";
    try {
        uint32_t serialNumber = std::any_cast<uint32_t>(value);
        return serialNumberIsSet(serialNumber) ? utils::string_format("%u", serialNumber) : std::string("SN-unset");
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for DID_SYS_PARAMS::
 * @param info
 * @param value
 * @return
 */
std::string renderInsStatus(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "insStatus"))
        return "";

    // SN-7919 (D-53): insStatus bit semantics now live in a single structural source of truth —
    // the decode table in ISStatusDecode.cpp. This renderer delegates to the table-driven
    // RenderStatusFromDecode so the human prose and the structured decode the status-ribbon
    // chart consumes can never drift. test_ISStatusDecode.cpp asserts this produces output
    // byte-identical to the original hand-written renderer across a value sweep.
    try {
        uint32_t insStatus = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("insStatus");
        return dec ? RenderStatusFromDecode(*dec, insStatus) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

std::string renderHdwStatus(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "hdwStatus"))
        return "";

    // SN-7919 (D-53): delegates to the hdwStatus decode table (ISStatusDecode.cpp); see the
    // renderInsStatus note above. test_ISStatusDecode.cpp asserts byte-identical output.
    try {
        uint32_t hdwStatus = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("hdwStatus");
        return dec ? RenderStatusFromDecode(*dec, hdwStatus) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

std::string renderSysStatus(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "sysStatus"))
        return "";

    // SN-7919 (D-53): delegates to the sysStatus decode table (ISStatusDecode.cpp).
    try {
        uint32_t sysStatus = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("sysStatus");
        return dec ? RenderStatusFromDecode(*dec, sysStatus) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

std::string renderGenFaultCode(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "genFaultCode"))
        return "";

    // SN-7919 (D-53): delegates to the genFaultCode decode table (ISStatusDecode.cpp).
    try {
        uint32_t genFault = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("genFaultCode");
        return dec ? RenderStatusFromDecode(*dec, genFault) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief One (mask, name) pair for renderBitNameList(). Deliberately NOT part of the SN-7919
 *        status_field_decode_t framework: RTKCfgBits, grmcBits, grmcNMEABits, and rmc_t.bits are
 *        pure flat lists of independent enable flags with no sub-fields worth structuring, so a
 *        full decode table would be pointless boilerplate. (Kyle, 2026-08-13: confirmed simple
 *        list-enabled-names rendering, closer to the original hand-written renderRTKCfgBits style,
 *        over building decode tables for these.)
 */
struct BitName { uint64_t mask; const char* name; };

/**
 * @brief Render one line per set bit in `value` whose mask appears in `names`, in `names` order.
 *        Bits not present in `names` are silently skipped (not garbage/unknown lines). The
 *        "0xHEX - " prefix is derived directly from `bn.mask` (single source of truth -- never a
 *        hand-typed literal that could drift from the real mask), matching the "0xHEX -
 *        description" convention used pervasively throughout the rest of this file's
 *        renderExtended functions (insStatus, hdwStatus, sysCfgBits, etc.). `hexDigits` selects the
 *        field's natural width for display (8 for a uint32_t field like RTKCfgBits/rtkMode, 16 for
 *        a uint64_t field like grmcBits, grmcNMEABits, or rmc_t.bits) -- Kyle, 2026-08-13: confirmed
 *        one consistent hex-prefix style across every renderExtended function, replacing
 *        RTKCfgBits' prior "name (0xHEX)" postfix style and grmcBits/grmcNMEABits/rmc_t.bits'
 *        prior no-hex-at-all style.
 */
std::string renderBitNameList(uint64_t value, const std::vector<BitName>& names, int hexDigits = 16) {
    std::stringstream buff;
    char hexbuf[24];
    for (const auto& bn : names) {
        if (!(value & bn.mask))
            continue;
        snprintf(hexbuf, sizeof(hexbuf), (hexDigits <= 8) ? "0x%08llX" : "0x%016llX", (unsigned long long)bn.mask);
        buff << hexbuf << " - " << bn.name << std::endl;
    }
    return buff.str();
}

/**
 * @brief The eRTKConfigBits bit/name list, shared by renderRTKCfgBits (nvm_flash_cfg_t and
 *        gpx_flash_cfg_t's RTKCfgBits field) and renderRtkMode (gpx_status_t::rtkMode). (Kyle,
 *        2026-08-13: gpx_status_t.rtkMode's own hand-written tooltip description in this file
 *        implied a DIFFERENT bit layout than eRTKConfigBits -- e.g. its bit 0x40 read as an RTCM
 *        Ser0 output, where eRTKConfigBits' bit 0x40 is GNSS1_UBLOX_SER2 -- and no dedicated named
 *        enum backs rtkMode anywhere in the codebase. Confirmed treating rtkMode as reusing
 *        eRTKConfigBits' actual bit positions (per its data_sets.h doc comment) and disregarding
 *        that inconsistent hand-written string, rather than inventing unreferenced hex literals
 *        for a scheme that may never have been real.
 */
const std::vector<BitName>& RtkConfigBitNames() {
    static const std::vector<BitName> names = {
        { RTK_CFG_BITS_ROVER_MODE_RTK_POSITIONING_MASK, "RTK Positioning" },
        { RTK_CFG_BITS_ROVER_MODE_RTK_COMPASSING_MASK,  "RTK Compassing" },
        { RTK_CFG_BITS_BASE_MODE,                       "RTK Base enabled" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS1_UBLOX_SER0,    "GNSS1 UBLOX Ser0" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS1_UBLOX_SER1,    "GNSS1 UBLOX Ser1" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS1_UBLOX_SER2,    "GNSS1 UBLOX Ser2" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS1_UBLOX_USB,     "GNSS1 UBLOX USB" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS1_RTCM3_SER0,    "GNSS1 RTCM3 Ser0" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS1_RTCM3_SER1,    "GNSS1 RTCM3 Ser1" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS1_RTCM3_SER2,    "GNSS1 RTCM3 Ser2" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS1_RTCM3_USB,     "GNSS1 RTCM3 USB" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS2_UBLOX_SER0,    "GNSS2 UBLOX Ser0" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS2_UBLOX_SER1,    "GNSS2 UBLOX Ser1" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS2_UBLOX_SER2,    "GNSS2 UBLOX Ser2" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS2_UBLOX_USB,     "GNSS2 UBLOX USB" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS2_RTCM3_SER0,    "GNSS2 RTCM3 Ser0" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS2_RTCM3_SER1,    "GNSS2 RTCM3 Ser1" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS2_RTCM3_SER2,    "GNSS2 RTCM3 Ser2" },
        { RTK_CFG_BITS_BASE_OUTPUT_GNSS2_RTCM3_USB,     "GNSS2 RTCM3 USB" },
    };
    return names;
}

/**
 * @brief a custom data renderer for RTKCfgBits (eRTKConfigBits), shared verbatim by
 *        nvm_flash_cfg_t and gpx_flash_cfg_t
 *
 *        Flattened from the original nested/indented rendering (RTK_CFG_BITS_BASE_MODE gating a
 *        GNSS1/GNSS2 UBLOX/RTCM3 choice, which itself gated 4 per-serial-port bits) to a single
 *        flat list -- each bit renders independently regardless of any other bit's state. (Kyle,
 *        2026-08-13: confirmed flattening over extending the decode-table model to preserve the
 *        nesting.) RTK_CFG_BITS_BASE_MODE itself is the OR of all 16 per-port bits below it (not
 *        an independent bit), so it still functions as a "some base output is enabled" summary
 *        line alongside the individual bits, with no gating logic needed to produce that.
 * @param info
 * @param value
 * @return
 */
std::string renderRTKCfgBits(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "RTKCfgBits"))
        return "";

    try {
        uint32_t rtkCfgBits = std::any_cast<uint32_t>(value);
        return renderBitNameList(rtkCfgBits, RtkConfigBitNames(), 8);
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for gpx_status_t::rtkMode. Reuses the exact same eRTKConfigBits
 *        bit/name list as renderRTKCfgBits -- rtkMode's own data_sets.h doc comment says "(see
 *        eRTKConfigBits)"; its bit positions are treated as authoritative over this file's
 *        pre-existing (and, on inspection, internally inconsistent) hand-written description
 *        string for the field, per Kyle's 2026-08-13 call (see RtkConfigBitNames() above).
 * @param info
 * @param value
 * @return
 */
std::string renderRtkMode(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "rtkMode"))
        return "";

    try {
        uint32_t rtkMode = std::any_cast<uint32_t>(value);
        return renderBitNameList(rtkMode, RtkConfigBitNames(), 8);
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for gpx_status_t::grmcBits{Ser0,Ser1,Ser2,USB} (GRMC_BITS_*).
 *        The bit layout is identical across all 4 ports (only which port it applies to differs),
 *        so one renderer/table covers all 4 AddMember calls -- not 4 separate ones. (Kyle,
 *        2026-08-12: confirmed the per-port bit semantics are identical.)
 * @param info
 * @param value
 * @return
 */
std::string renderGpxGrmcBits(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT64) || (info.size != 8) || !STR_STARTS_WITH(info.name, std::string("grmcBits")))
        return "";

    try {
        uint64_t bits = std::any_cast<uint64_t>(value);
        return renderBitNameList(bits, {
            { GRMC_BITS_DEV_INFO,        "Device info" },
            { GRMC_BITS_FLASH_CFG,       "Flash config" },
            { GRMC_BITS_STATUS,          "GPX status" },
            { GRMC_BITS_RTOS_INFO,       "RTOS info" },
            { GRMC_BITS_DEBUG_ARRAY,     "Debug array" },
            { GRMC_BITS_GNSS1_POS,       "GNSS1 position" },
            { GRMC_BITS_GNSS1_VEL,       "GNSS1 velocity" },
            { GRMC_BITS_GNSS1_SAT,       "GNSS1 satellite info" },
            { GRMC_BITS_GNSS1_SIG,       "GNSS1 signal info" },
            { GRMC_BITS_GNSS1_RAW,       "GNSS1 raw observation/ephemeris" },
            { GRMC_BITS_GNSS1_VERSION,   "GNSS1 receiver version" },
            { GRMC_BITS_GNSS2_POS,       "GNSS2 position" },
            { GRMC_BITS_GNSS2_VEL,       "GNSS2 velocity" },
            { GRMC_BITS_GNSS2_SAT,       "GNSS2 satellite info" },
            { GRMC_BITS_GNSS2_SIG,       "GNSS2 signal info" },
            { GRMC_BITS_GNSS2_RAW,       "GNSS2 raw observation/ephemeris" },
            { GRMC_BITS_GNSS2_VERSION,   "GNSS2 receiver version" },
            { GRMC_BITS_GNSS1_RTK_POS,      "GNSS1 RTK position" },
            { GRMC_BITS_GNSS1_RTK_POS_MISC, "GNSS1 RTK position misc" },
            { GRMC_BITS_GNSS1_RTK_POS_REL,  "GNSS1 RTK relative position" },
            { GRMC_BITS_GNSS2_RTK_CMP_MISC, "GNSS2 RTK compassing misc" },
            { GRMC_BITS_GNSS2_RTK_CMP_REL,  "GNSS2 RTK compassing relative position/heading" },
            { GRMC_BITS_DID_RTK_DEBUG,   "RTK debug" },
            { GRMC_BITS_PORT_MON,        "Port monitor" },
            { GRMC_BITS_GPX_PORT_MON,    "GPX port monitor" },
            { GRMC_BITS_GNSS_BASE_RAW,   "GNSS base raw" },
            { GRMC_BITS_GPX_SYS_FAULT,   "GPX system fault" },
            { GRMC_BITS_TIME,            "Inertial Sense GNSS timepulse" },
            { GRMC_BITS_GNSS1_RCVR_POS,  "GNSS1 receiver position" },
            { GRMC_BITS_EXT_AIDING_POS,  "External aiding position" },
            { GRMC_BITS_EXT_AIDING_VEL,  "External aiding velocity" },
            { GRMC_BITS_PRESET,          "Preset" },
        });
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for gpx_status_t::grmcNMEABits{Ser0,Ser1,Ser2,USB}
 *        (NMEA_RMC_BITS_*, keyed off the 19 BASE eNmeaMsgId values -- the GSV per-constellation
 *        special-case ID permutations (3840-3951) are a separate encoding, not independent enable
 *        bits, so they're not part of this list). One renderer/table covers all 4 ports.
 * @param info
 * @param value
 * @return
 */
std::string renderGpxGrmcNmeaBits(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT64) || (info.size != 8) || !STR_STARTS_WITH(info.name, std::string("grmcNMEABits")))
        return "";

    try {
        uint64_t bits = std::any_cast<uint64_t>(value);
        return renderBitNameList(bits, {
            { NMEA_RMC_BITS_PIMU,   "$PIMU" },
            { NMEA_RMC_BITS_PPIMU,  "$PPIMU" },
            { NMEA_RMC_BITS_PRIMU,  "$PRIMU" },
            { NMEA_RMC_BITS_PINS1,  "$PINS1" },
            { NMEA_RMC_BITS_PINS2,  "$PINS2" },
            { NMEA_RMC_BITS_PGNSSP, "$PGNSSP" },
            { NMEA_RMC_BITS_PGPSP,  "$PGPSP" },
            { NMEA_RMC_BITS_GNGGA,  "$GNGGA" },
            { NMEA_RMC_BITS_GNGLL,  "$GNGLL" },
            { NMEA_RMC_BITS_GNGSA,  "$GNGSA" },
            { NMEA_RMC_BITS_GNRMC,  "$GNRMC" },
            { NMEA_RMC_BITS_GNZDA,  "$GNZDA" },
            { NMEA_RMC_BITS_PASHR,  "$PASHR" },
            { NMEA_RMC_BITS_PSTRB,  "$PSTRB" },
            { NMEA_RMC_BITS_INFO,   "$INFO" },
            { NMEA_RMC_BITS_GNGSV,  "$GNGSV" },
            { NMEA_RMC_BITS_GNVTG,  "$GNVTG" },
            { NMEA_RMC_BITS_INTEL,  "$INTEL" },
            { NMEA_RMC_BITS_POWGPS, "$POWGPS" },
            { NMEA_RMC_BITS_POWTLV, "$POWTLV" },
        });
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for rmc_t::bits (RMC_BITS_*), shared verbatim by DID_RMC and
 *        DID_GPX_RMC (both registered by PopulateMapRmc()). NOT the same enum/namespace as
 *        gpx_status_t.grmcBits* (GRMC_BITS_*) despite the similar name -- see the ISStatusDecode.h
 *        disambiguation notes for the rmc_t.options renderer above this one's sibling field.
 * @param info
 * @param value
 * @return
 */
std::string renderRmcBits(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT64) || (info.size != 8) || (info.name != "bits"))
        return "";

    try {
        uint64_t bits = std::any_cast<uint64_t>(value);
        return renderBitNameList(bits, {
            { RMC_BITS_INS1,                "INS1" },
            { RMC_BITS_INS2,                "INS2" },
            { RMC_BITS_INS3,                "INS3" },
            { RMC_BITS_INS4,                "INS4" },
            { RMC_BITS_IMU,                 "IMU" },
            { RMC_BITS_PIMU,                "PIMU" },
            { RMC_BITS_BAROMETER,           "Barometer" },
            { RMC_BITS_MAGNETOMETER,        "Magnetometer" },
            { RMC_BITS_IMUS,                "IMUs" },
            { RMC_BITS_GNSS1_POS,           "GNSS1 position" },
            { RMC_BITS_GNSS2_POS,           "GNSS2 position" },
            { RMC_BITS_GNSS1_RAW,           "GNSS1 raw" },
            { RMC_BITS_GNSS2_RAW,           "GNSS2 raw" },
            { RMC_BITS_GNSS1_SAT,           "GNSS1 satellite info" },
            { RMC_BITS_GNSS2_SAT,           "GNSS2 satellite info" },
            { RMC_BITS_GNSS_BASE_RAW,       "GNSS base raw" },
            { RMC_BITS_STROBE_IN_TIME,      "Strobe input time" },
            { RMC_BITS_DIAGNOSTIC_MESSAGE,  "Diagnostic message" },
            { RMC_BITS_IMUS_UNCAL,          "IMUs (uncalibrated)" },
            { RMC_BITS_GNSS1_VEL,           "GNSS1 velocity" },
            { RMC_BITS_GNSS2_VEL,           "GNSS2 velocity" },
            { RMC_BITS_GNSS1_UBX_POS,       "GNSS1 UBX position" },
            { RMC_BITS_GNSS1_RTK_POS,       "GNSS1 RTK position" },
            { RMC_BITS_GNSS1_RTK_POS_REL,   "GNSS1 RTK relative position" },
            { RMC_BITS_GNSS1_RTK_POS_MISC,  "GNSS1 RTK position misc" },
            { RMC_BITS_INL2_NED_SIGMA,      "INL2 NED sigma" },
            { RMC_BITS_RTK_STATE,           "RTK state" },
            { RMC_BITS_RTK_CODE_RESIDUAL,   "RTK code residual" },
            { RMC_BITS_RTK_PHASE_RESIDUAL,  "RTK phase residual" },
            { RMC_BITS_WHEEL_ENCODER,       "Wheel encoder" },
            { RMC_BITS_GROUND_VEHICLE,      "Ground vehicle" },
            { RMC_BITS_IMU_MAG,             "IMU + Mag" },
            { RMC_BITS_PIMU_MAG,            "PIMU + Mag" },
            { RMC_BITS_GNSS1_RTK_HDG_REL,   "GNSS1 RTK heading relative" },
            { RMC_BITS_GNSS1_RTK_HDG_MISC,  "GNSS1 RTK heading misc" },
            { RMC_BITS_REFERENCE_IMU,       "Reference IMU" },
            { RMC_BITS_REFERENCE_PIMU,      "Reference PIMU" },
            { RMC_BITS_IMUS_RAW,            "IMUs raw" },
            { RMC_BITS_IMU_RAW,             "IMU raw" },
            { RMC_BITS_GNSS1_SIG,           "GNSS1 signal info" },
            { RMC_BITS_GNSS2_SIG,           "GNSS2 signal info" },
            { RMC_BITS_GPX_RTOS_INFO,       "GPX RTOS info" },
            { RMC_BITS_GPX_DEBUG_ARRAY,     "GPX debug array" },
            { RMC_BITS_GPX_STATUS,          "GPX status" },
            { RMC_BITS_GPX_DEV_INFO,        "GPX device info" },
            { RMC_BITS_GPX_RMC,             "GPX RMC" },
            { RMC_BITS_GPX_SYS_FAULT,       "GPX system fault" },
            { RMC_BITS_GPX_BIT,             "GPX BIT" },
            { RMC_BITS_GPX_PORT_MON,        "GPX port monitor" },
            { RMC_BITS_GPX_RTK_DBG,         "GPX RTK debug" },
            { RMC_BITS_TIME,       "GPX timepulse" },
            { RMC_BITS_EXT_AIDING_POS,      "External aiding position" },
            { RMC_BITS_EXT_AIDING_VEL,      "External aiding velocity" },
            { RMC_BITS_EXT_AIDING_SPEED,    "External aiding speed" },
            { RMC_BITS_EXT_AIDING_DIR_SPEED,"External aiding dir+speed" },
            { RMC_BITS_EXT_AIDING_HEADING,  "External aiding heading" },
            { RMC_BITS_EXT_AIDING_ATTITUDE, "External aiding attitude" },
            { RMC_BITS_EVENT,               "Event" },
            { RMC_BITS_INTERNAL_LOW_BW,     "Internal low-bandwidth data" },
            { RMC_BITS_INTERNAL_PPD,        "Internal post-processing data" },
            { RMC_BITS_PRESET,              "Preset" },
        });
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for GNSS Status Bits
 * @param info
 * @param value
 * @return
 */
std::string renderGnssStatusBits(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "status"))
        return "";

    // SN-7919 (D-53): delegates to the GNSS status decode table (key "gnssStatus" — the on-wire
    // field name "status" is shared with GPX, so this renderer requests its specific variant).
    try {
        uint32_t gnssStatusBits = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gnssStatus");
        return dec ? RenderStatusFromDecode(*dec, gnssStatusBits) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for GNSS status2 (jam/spoof interference flags)
 * @param info
 * @param value
 * @return
 */
std::string renderGnssStatus2(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT8) || (info.size != 1) || (info.name != "status2"))
        return "";

    // SN-8126 built the "status2" decode table (jam/spoof flags); SN-8491 wires it up here so
    // EvalTool actually shows it as a tooltip.
    try {
        uint8_t status2 = std::any_cast<uint8_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("status2");
        return dec ? RenderStatusFromDecode(*dec, status2) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for gnss_status_t.status (lifecycle phase, antenna state and receiver fault flags)
 * @param info   the field being rendered; must be the 32-bit "status" of DID_GNSS1_STATUS or DID_GNSS2_STATUS
 * @param value  the field's raw value
 * @param arrayIdx  unused
 * @param flags     unused
 * @return the decoded flags, one line each, or an empty string if @p info is not that field
 */
std::string renderGnssRcvrStatus(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx;
    (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "status")) return "";
    try {
        uint32_t status = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gnssRcvrStatus");
        return dec ? RenderStatusFromDecode(*dec, status) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for gnss_status_t.initStep, which names the gnss::GnssStep it carries
 * @param info   the field being rendered; must be the 8-bit "initStep" of DID_GNSS1_STATUS or DID_GNSS2_STATUS
 * @param value  the field's raw value
 * @param arrayIdx  unused
 * @param flags     unused
 * @return the step's name, or an empty string if @p info is not that field or the value is not a step
 */
std::string renderGnssInitStep(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx;
    (void)flags;
    if ((info.type != DATA_TYPE_UINT8) || (info.size != 1) || (info.name != "initStep")) return "";
    try {
        uint8_t step = std::any_cast<uint8_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gnssInitStep");
        return dec ? RenderStatusFromDecode(*dec, step) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

std::string renderGpxStatus_status(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "status")) return "";

    // SN-7919 (D-53): delegates to the GPX status decode table (key "gpxStatus").
    try {
        uint32_t status = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gpxStatus");
        return dec ? RenderStatusFromDecode(*dec, status) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

std::string renderGpxStatus_hdwStatus(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "hdwStatus"))
        return "";

    // SN-7919 (D-53): delegates to the GPX hardware-status decode table (key "gpxHdwStatus").
    try {
        uint32_t hdwStatus = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gpxHdwStatus");
        return dec ? RenderStatusFromDecode(*dec, hdwStatus) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

std::string renderGpxStatus_gnssLastResetCause(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT8) || (info.size != 1) || !STR_ENDS_WITH(info.name, std::string("lastRstCause")))
        return "";
    // SN-7919 (D-53): delegates to the gnssLastResetCause scalar-enum decode table.
    try {
        uint8_t v = std::any_cast<uint8_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gnssLastResetCause");
        return dec ? RenderStatusFromDecode(*dec, v) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

std::string renderGpxStatus_gnssInitState(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT8) || (info.size != 1) || !STR_ENDS_WITH(info.name, std::string("initState")))
        return "";
    // SN-7919 (D-53): delegates to the gnssInitState scalar-enum decode table.
    try {
        uint8_t v = std::any_cast<uint8_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gnssInitState");
        return dec ? RenderStatusFromDecode(*dec, v) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

std::string renderGpxStatus_gnssRunState(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT8) || (info.size != 1) || !STR_ENDS_WITH(info.name, std::string("runState")))
        return "";
    // SN-7919 (D-53): delegates to the gnssRunState scalar-enum decode table.
    try {
        uint8_t v = std::any_cast<uint8_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gnssRunState");
        return dec ? RenderStatusFromDecode(*dec, v) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}


std::string renderGpxStatus_gnssFwUpdateState(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT8) || (info.size != 1) || !STR_ENDS_WITH(info.name, std::string("fwUpdateState")))
        return "";
    // SN-7919 (D-53): delegates to the gnssFwUpdateState scalar-enum decode table.
    try {
        uint8_t v = std::any_cast<uint8_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gnssFwUpdateState");
        return dec ? RenderStatusFromDecode(*dec, v) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}


std::string renderImxHdwBitStatus(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "hdwBitStatus"))
        return "";

    // SN-7919 (D-53): delegates to the hdwBitStatus decode table (key "hdwBitStatus").
    try {
        uint32_t hdwBitStatus = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("hdwBitStatus");
        return dec ? RenderStatusFromDecode(*dec, hdwBitStatus) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

std::string renderImxCalBitStatus(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "calBitStatus"))
        return "";

    // SN-7919 (D-53): delegates to the calBitStatus decode table (key "calBitStatus").
    try {
        uint32_t calBitStatus = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("calBitStatus");
        return dec ? RenderStatusFromDecode(*dec, calBitStatus) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

std::string renderGpxBitResults(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "results"))
        return "";

    // SN-7919 (D-53): delegates to the GPX BIT results decode table (key "gpxBitResults").
    try {
        uint32_t results = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gpxBitResults");
        return dec ? RenderStatusFromDecode(*dec, results) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

std::string renderGpxBitState(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    if ((info.type != DATA_TYPE_UINT8) || (info.size != 1) || (info.name != "state"))
        return "";

    // SN-7919 (D-53): delegates to the GPX BIT state decode table (key "gpxBitState").
    try {
        uint8_t state = std::any_cast<uint8_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gpxBitState");
        return dec ? RenderStatusFromDecode(*dec, state) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for imu_t / pimu_t status (eImuStatus)
 * @param info
 * @param value
 * @return
 */
std::string renderImuStatus(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "status"))
        return "";

    // The "imuStatus" decode table (eImuStatus) was built alongside the original SN-7919 work but
    // never wired to a renderer; SN-8491 adds this thin wrapper (mirroring renderInsStatus) and
    // assigns it to imu_t/pimu_t::status.
    try {
        uint32_t imuStatus = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("imuStatus");
        return dec ? RenderStatusFromDecode(*dec, imuStatus) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for gnssSatSigConst (eGnssSatSigConst), shared verbatim by
 *        nvm_flash_cfg_t and gpx_flash_cfg_t
 * @param info
 * @param value
 * @return
 */
std::string renderGnssSatSigConst(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT16) || (info.size != 2) || (info.name != "gnssSatSigConst"))
        return "";

    try {
        uint16_t gnssSatSigConst = std::any_cast<uint16_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gnssSatSigConst");
        return dec ? RenderStatusFromDecode(*dec, (uint32_t)gnssSatSigConst) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for dynamicModel (eDynamicModel), shared verbatim by
 *        nvm_flash_cfg_t and gpx_flash_cfg_t
 * @param info
 * @param value
 * @return
 */
std::string renderDynamicModel(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT8) || (info.size != 1) || (info.name != "dynamicModel"))
        return "";

    try {
        uint8_t dynamicModel = std::any_cast<uint8_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("dynamicModel");
        return dec ? RenderStatusFromDecode(*dec, (uint32_t)dynamicModel) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for nvm_flash_cfg_t::sysCfgBits (eSysConfigBits). GPX's
 *        gpx_flash_cfg_t::sysCfgBits uses a different enum (eGpxSysConfigBits) and is not
 *        rendered by this function -- see the GetStatusDecode() disambiguation in
 *        ISStatusDecode.cpp.
 * @param info
 * @param value
 * @return
 */
std::string renderImxSysCfgBits(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "sysCfgBits"))
        return "";

    try {
        uint32_t sysCfgBits = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("sysCfgBits");
        return dec ? RenderStatusFromDecode(*dec, sysCfgBits) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for gpx_flash_cfg_t::sysCfgBits (eGpxSysConfigBits). GPX-only,
 *        a much smaller/different enum than the IMX counterpart despite the identical field name
 *        -- see the GetStatusDecode() DID-based routing to the "gpxSysCfgBits" key.
 * @param info
 * @param value
 * @return
 */
std::string renderGpxSysCfgBits(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "sysCfgBits"))
        return "";

    try {
        uint32_t sysCfgBits = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("gpxSysCfgBits");
        return dec ? RenderStatusFromDecode(*dec, sysCfgBits) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for rmc_t::options (RMC_OPTIONS_*), shared verbatim by
 *        DID_RMC and DID_GPX_RMC (both registered by PopulateMapRmc())
 * @param info
 * @param value
 * @return
 */
std::string renderRmcOptions(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "options"))
        return "";

    try {
        uint32_t options = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("rmcOptions");
        return dec ? RenderStatusFromDecode(*dec, options) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for nvm_flash_cfg_t::ioConfig (eIoConfig). IMX-only.
 * @param info
 * @param value
 * @return
 */
std::string renderIoConfig(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "ioConfig"))
        return "";

    try {
        uint32_t ioConfig = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("ioConfig");
        return dec ? RenderStatusFromDecode(*dec, ioConfig) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for nvm_flash_cfg_t::ioConfig2 (eIoConfig2). IMX-only.
 * @param info
 * @param value
 * @return
 */
std::string renderIoConfig2(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT8) || (info.size != 1) || (info.name != "ioConfig2"))
        return "";

    try {
        uint8_t ioConfig2 = std::any_cast<uint8_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("ioConfig2");
        return dec ? RenderStatusFromDecode(*dec, (uint32_t)ioConfig2) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * @brief a custom data renderer for nvm_flash_cfg_t::sensorConfig (eSensorConfig). IMX-only.
 * @param info
 * @param value
 * @return
 */
std::string renderSensorConfig(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "sensorConfig"))
        return "";

    try {
        uint32_t sensorConfig = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("sensorConfig");
        return dec ? RenderStatusFromDecode(*dec, sensorConfig) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}

/**
 * Custom data renderer for nvm_flash_cfg_t::sensorConfig2 (eSensorConfig2). IMX-only.
 *
 * @param info      field description
 * @param value     field value
 * @param arrayIdx  unused
 * @param flags     unused
 * @return decoded text, or empty if info is not sensorConfig2
 */
std::string renderSensorConfig2(const data_info_t& info, std::any value, int arrayIdx, int flags) {
    (void)arrayIdx; (void)flags;
    if ((info.type != DATA_TYPE_UINT32) || (info.size != 4) || (info.name != "sensorConfig2"))
        return "";

    try {
        uint32_t sensorConfig2 = std::any_cast<uint32_t>(value);
        const status_field_decode_t* dec = GetStatusDecodeByField("sensorConfig2");
        return dec ? RenderStatusFromDecode(*dec, sensorConfig2) : std::string();
    } catch (std::bad_any_cast& e) {
        (void)e;
        return "";
    }
}


static void PopulateMapTimestampField(data_set_t data_set[DID_COUNT], uint32_t did)
{
    static const string timestampFields[] = { "time", "timeOfWeek", "timeOfWeekMs", "seconds" };
    const map_name_to_info_t& offsetMap = data_set[did].nameToInfo;

    if (offsetMap.size() != 0)
    {
        for (size_t i = 0; i < _ARRAY_ELEMENT_COUNT(timestampFields); i++)
        {
            map_name_to_info_t::const_iterator timestampField = offsetMap.find(timestampFields[i]);
            if (timestampField != offsetMap.end())
            {
                data_set[did].timestampFields = (const data_info_t*)&timestampField->second;
                return;
            }
        }
    }

    data_set[did].timestampFields = NULLPTR;  // ensure value is not garbage
}

static void PopulateMapDeviceInfo(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<dev_info_t> mapper(data_set, did);
    mapper.AddMember("reserved", &dev_info_t::reserved, DATA_TYPE_UINT8, "", "", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("buildFlags", &dev_info_t::buildFlags, DATA_TYPE_UINT8, "", "Build flags: 0x1=debug mode, 0x2=dirty", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("hardwareState", &dev_info_t::hdwRunState, DATA_TYPE_UINT8, "", "Hardware state: APP, BOOTLOADER, ", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("hardwareType", &dev_info_t::hardwareType, DATA_TYPE_UINT8,  "", "Hardware type: 1=uINS, 2=EVB, 3=IMX, 4=GPX", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("serialNumber", &dev_info_t::serialNumber, DATA_TYPE_UINT32, "", "Serial number", DATA_FLAGS_READ_ONLY).renderExtended = renderSerialNumber;
    mapper.AddArray("hardwareVer", &dev_info_t::hardwareVer, DATA_TYPE_UINT8, 3, {""}, {"Hardware version"}, DATA_FLAGS_READ_ONLY);
    mapper.AddMember("hardwareVariant", &dev_info_t::hardwareVariant, DATA_TYPE_UINT8, {""}, {"Hardware variant"}, DATA_FLAGS_READ_ONLY);
    mapper.AddArray("firmwareVer", &dev_info_t::firmwareVer, DATA_TYPE_UINT8, 4, {""}, {"Firmware version"}, DATA_FLAGS_READ_ONLY);
    mapper.AddMember("buildNumber", &dev_info_t::buildNumber, DATA_TYPE_UINT32, "", "Build number (0xFFFFF000 = Host key, 0x00000FFF = Build #)", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX);
    mapper.AddArray("protocolVer", &dev_info_t::protocolVer, DATA_TYPE_UINT8, 4, {""}, {"Communications protocol version"}, DATA_FLAGS_READ_ONLY);
    mapper.AddMember("repoRevision", &dev_info_t::repoRevision, DATA_TYPE_UINT32, "", "Repo revision", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("manufacturer", &dev_info_t::manufacturer, DATA_TYPE_STRING, "", "manufacturer", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("buildType", &dev_info_t::buildType, DATA_TYPE_UINT8, "", "'a'(97)=ALPHA, 'b'(98)=BETA, 'c'(99)=CANDIDATE, '\0'(0)=PRODUCTION, 'd'(100)=develop, 's'(115)=snapshot, '^'(94)=dirty", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("buildYear", &dev_info_t::buildYear, DATA_TYPE_UINT8, "", "Build year-2000", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("buildMonth", &dev_info_t::buildMonth, DATA_TYPE_UINT8, "", "Build month", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("buildDay", &dev_info_t::buildDay, DATA_TYPE_UINT8, "", "Build day", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("buildHour", &dev_info_t::buildHour, DATA_TYPE_UINT8, "", "Build hour", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("buildMinute", &dev_info_t::buildMinute, DATA_TYPE_UINT8, "", "Build minute", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("buildSecond", &dev_info_t::buildSecond, DATA_TYPE_UINT8, "", "Build second", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("buildMillisecond", &dev_info_t::buildMillisecond, DATA_TYPE_UINT8, "", "Build millisecond", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("addInfo", &dev_info_t::addInfo, DATA_TYPE_STRING, "", "Additional info", DATA_FLAGS_READ_ONLY);
}

static void PopulateMapManufacturingInfo(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<manufacturing_info_t> mapper(data_set, did);
    mapper.AddMember("serialNumber", &manufacturing_info_t::serialNumber, DATA_TYPE_UINT32, "", "Serial number", DATA_FLAGS_READ_ONLY).renderExtended = renderSerialNumber;
    mapper.AddMember("hardwareId", &manufacturing_info_t::hardwareId, DATA_TYPE_UINT16, "", "Hardware Id", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("lotNumber", &manufacturing_info_t::lotNumber, DATA_TYPE_UINT16, "", "Lot number", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("date", &manufacturing_info_t::date, DATA_TYPE_STRING, "", "Manufacturing date (YYYYMMDDHHMMSS)", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("key", &manufacturing_info_t::key, DATA_TYPE_UINT32, "", "key (times OTP area was set, 15 max)", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("platformType", &manufacturing_info_t::platformType, DATA_TYPE_INT32, "", "Platform type (carrier board)", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("reserved", &manufacturing_info_t::reserved, DATA_TYPE_INT32, "", "Reserved", DATA_FLAGS_READ_ONLY);
    mapper.AddArray("uid", &manufacturing_info_t::uid, DATA_TYPE_UINT32, 4, {""}, {"Unique microcontroller identifier"}, DATA_FLAGS_READ_ONLY);
}

static void PopulateMapBit(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<bit_t> mapper(data_set, did);
    mapper.AddMember("command", &bit_t::command, DATA_TYPE_UINT8, "", "[cmd: "
        + std::to_string(BIT_CMD_NONE) + "=none, "
        + std::to_string(BIT_CMD_OFF) + "=off, "
        + std::to_string(BIT_CMD_FULL_STATIONARY) + "=start full, "
        + std::to_string(BIT_CMD_BASIC_MOVING) + "=start basic, "
        + std::to_string(BIT_CMD_FULL_STATIONARY_POST_CALIBRATION) + "=start full post-cal, "
        + std::to_string(BIT_CMD_IMU_REJECT) + "=IMU fault rej., "
        + std::to_string(BIT_CMD_IMU_REJECT_CONTINUOUS) + "=IMU fault rej. cont., "
        + std::to_string(BIT_CMD_IMU_INVALID_DATA) + "=IMU invalid, "
        + std::to_string(BIT_CMD_IMU_SATURATED_SENSOR) + "=IMU saturated]");
    mapper.AddMember("lastCommand", &bit_t::lastCommand, DATA_TYPE_UINT8, "", "Last input command", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("state", &bit_t::state, DATA_TYPE_UINT8, "", "[state: " + std::to_string(BIT_STATE_RUNNING) + "=running " + std::to_string(BIT_STATE_DONE) + "=done]", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("reserved", &bit_t::reserved, DATA_TYPE_UINT8);
    mapper.AddMember("hdwBitStatus", &bit_t::hdwBitStatus, DATA_TYPE_UINT32, "", "Hardware built-in test status. See eHdwBitStatusFlags for info.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderImxHdwBitStatus;
    mapper.AddMember("calBitStatus", &bit_t::calBitStatus, DATA_TYPE_UINT32, "", "Calibration built-in test status. See eCalBitStatusFlags for info.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderImxCalBitStatus;
    mapper.AddMember("tcPqrBias", &bit_t::tcPqrBias, DATA_TYPE_F32, SYM_DEG_PER_S "/C", "Gyro temp cal bias", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4, C_RAD2DEG);
    mapper.AddMember("tcAccBias", &bit_t::tcAccBias, DATA_TYPE_F32, SYM_M_PER_S_2 "/C", "Gyro temp cal slope", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("tcPqrSlope", &bit_t::tcPqrSlope, DATA_TYPE_F32, SYM_DEG_PER_S "/C", "Gyro temp cal linearity", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4, C_RAD2DEG);
    mapper.AddMember("tcAccSlope", &bit_t::tcAccSlope, DATA_TYPE_F32, SYM_M_PER_S_2 "/C", "Accel temp cal bias", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("tcPqrLinearity", &bit_t::tcPqrLinearity, DATA_TYPE_F32, SYM_DEG_PER_S "/C", "Accel temp cal slope", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4, C_RAD2DEG);
    mapper.AddMember("tcAccLinearity", &bit_t::tcAccLinearity, DATA_TYPE_F32, SYM_M_PER_S_2 "/C", "Accel temp cal linearity", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("pqr", &bit_t::pqr, DATA_TYPE_F32, SYM_DEG_PER_S, "Angular rate error", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4, C_RAD2DEG);
    mapper.AddMember("acc", &bit_t::acc, DATA_TYPE_F32, SYM_M_PER_S_2, "Acceleration error", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("pqrSigma", &bit_t::pqrSigma, DATA_TYPE_F32, SYM_DEG_PER_S, "Angular rate standard deviation", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4, C_RAD2DEG);
    mapper.AddMember("accSigma", &bit_t::accSigma, DATA_TYPE_F32, SYM_M_PER_S_2, "Acceleration standard deviation", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("testMode", &bit_t::testMode, DATA_TYPE_UINT8, "", "Test Mode: "
        + std::to_string(BIT_TEST_MODE_SIM_GNSS_NOISE) + "=GNSS noise, "
        + std::to_string(BIT_TEST_MODE_SERIAL_DRIVER_RX_OVERFLOW) + "=Rx overflow, "
        + std::to_string(BIT_TEST_MODE_SERIAL_DRIVER_TX_OVERFLOW) + "=Tx overflow, "
        + std::to_string(BIT_TEST_MODE_IMU_FAULT_REJECTION) + "=IMU fault rej., "
        + std::to_string(BIT_TEST_MODE_IMU_INVALID_DATA) + "=IMU invalid, "
        + std::to_string(BIT_TEST_MODE_IMU_SATURATION_DATA) + "=IMU saturation");
    mapper.AddMember("testVar", &bit_t::testVar, DATA_TYPE_UINT8, "", "Test Mode variable (port number)");
    mapper.AddMember("detectedHardwareId", &bit_t::detectedHardwareId, DATA_TYPE_UINT16, "", "Hardware ID detected (see eIsHardwareType) used to validate correct firmware use.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX);
}

static void PopulateMapGpxBit(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gpx_bit_t> mapper(data_set, did);
    mapper.AddMember("results", &gpx_bit_t::results, DATA_TYPE_UINT32, "", "GPX BIT test status (see eGPXBit_results)", DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGpxBitResults;
    mapper.AddMember("command", &gpx_bit_t::command, DATA_TYPE_UINT8, "", "Command (see eGPXBit_CMD)");
    mapper.AddMember("port", &gpx_bit_t::port, DATA_TYPE_UINT8, "", "Port used with the test");
    mapper.AddMember("testMode", &gpx_bit_t::testMode, DATA_TYPE_UINT8, "", "Self-test mode: 102=TxOverflow, 103=RxOverflow (see eGPXBit_test_mode)");
    mapper.AddMember("state", &gpx_bit_t::state, DATA_TYPE_UINT8, "", "Built-in self-test state (see eGPXBit_state)").renderExtended = renderGpxBitState;
    mapper.AddMember("detectedHardwareId", &gpx_bit_t::detectedHardwareId, DATA_TYPE_UINT16, "", "Hardware ID detected (see eIsHardwareType) used to validate correct firmware use.", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddArray("reserved", &gpx_bit_t::reserved, DATA_TYPE_UINT8, 2);
}

static void PopulateMapSystemFault(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<system_fault_t> mapper(data_set, did);
    int flags = DATA_FLAGS_DISPLAY_HEX;
    mapper.AddMember("upTime", &system_fault_t::upTime, DATA_TYPE_UINT32, "", "System uptime in milliseconds");
    mapper.AddMember("status", &system_fault_t::status, DATA_TYPE_UINT32, "", "Bits: 23:20[flashMigMrk, code, stkOverflow, malloc] 19:16[busFlt, memMng, usageFlt, hardFlt] 7:4[flashMig, softRst] 3:0[bootldrRst, userRst]", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("fileNum", &system_fault_t::fileNum, DATA_TYPE_UINT32, "", "File number at fault");
    mapper.AddMember("lineNum", &system_fault_t::lineNum, DATA_TYPE_UINT32, "", "Line number at fault");
    mapper.AddMember("haltReason", &system_fault_t::haltReason, DATA_TYPE_UINT32, "", "Zephyr halt reason");
    mapper.AddMember("lr", &system_fault_t::lr, DATA_TYPE_UINT32, "", "Load register at fault", flags);
    mapper.AddMember("pc", &system_fault_t::pc, DATA_TYPE_UINT32, "", "program counter at fault", flags);
    mapper.AddMember("psr", &system_fault_t::psr, DATA_TYPE_UINT32, "", "program status register at fault", flags);    
    mapper.AddMember("taskALastFeed", &system_fault_t::taskALastFeed, DATA_TYPE_UINT32, "", "Milliseconds since task A last ran");
    mapper.AddMember("taskBLastFeed", &system_fault_t::taskBLastFeed, DATA_TYPE_UINT32, "", "Milliseconds since task B last ran");
    mapper.AddMember("wdtLastFeed", &system_fault_t::wdtLastFeed, DATA_TYPE_UINT32, "", "Milliseconds since WDT last fed");
    mapper.AddMember("var0", &system_fault_t::var0, DATA_TYPE_UINT32, "", "var0 at fault (usage depends on fault type, see var1, var2, var3)");
    mapper.AddMember("var1", &system_fault_t::var1, DATA_TYPE_UINT32, "", "var1 at fault (usage depends on fault type, see var1, var2, var3)");
    mapper.AddMember("var2", &system_fault_t::var2, DATA_TYPE_UINT32, "", "var2 at fault (usage depends on fault type, see var1, var2, var3)");
    mapper.AddMember("var3", &system_fault_t::var3, DATA_TYPE_UINT32, "", "var3 at fault (usage depends on fault type, see var1, var2, var3)");
} 

/**
 * Maps DID_CBOR. The CBOR map is exposed as raw bytes; decoding it is up to the caller (see cbor/cbor_registry.h).
*/
static void PopulateMapCbor(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<cbor_msg_t> mapper(data_set, did);
    mapper.AddMember("data", &cbor_msg_t::data, DATA_TYPE_BINARY, "", "CBOR map", DATA_FLAGS_DISPLAY_HEX);
}

static void PopulateMapGpxSystemFault(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<system_fault_t> mapper(data_set, did);
    int flags = DATA_FLAGS_DISPLAY_HEX;
    mapper.AddMember("upTime", &system_fault_t::upTime, DATA_TYPE_UINT32, "", "System uptime in milliseconds");
    mapper.AddMember("status", &system_fault_t::status, DATA_TYPE_UINT32, "", "Bits: 23:20[flashMigMrk, code, stkOverflow, malloc] 19:16[busFlt, memMng, usageFlt, hardFlt] 7:4[flashMig, softRst] 3:0[bootldrRst, userRst]", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("fileNum", &system_fault_t::fileNum, DATA_TYPE_UINT32, "", "File number at fault");
    mapper.AddMember("lineNum", &system_fault_t::lineNum, DATA_TYPE_UINT32, "", "Line number at fault");
    mapper.AddMember("haltReason", &system_fault_t::haltReason, DATA_TYPE_UINT32, "", "Zephyr halt reason");
    mapper.AddMember("lr", &system_fault_t::lr, DATA_TYPE_UINT32, "", "Load register at fault", flags);
    mapper.AddMember("pc", &system_fault_t::pc, DATA_TYPE_UINT32, "", "program counter at fault", flags);
    mapper.AddMember("psr", &system_fault_t::psr, DATA_TYPE_UINT32, "", "program status register at fault", flags);    
    mapper.AddMember("taskALastFeed", &system_fault_t::taskALastFeed, DATA_TYPE_UINT32, "", "Milliseconds since task A last ran");
    mapper.AddMember("taskBLastFeed", &system_fault_t::taskBLastFeed, DATA_TYPE_UINT32, "", "Milliseconds since task B last ran");
    mapper.AddMember("wdtLastFeed", &system_fault_t::wdtLastFeed, DATA_TYPE_UINT32, "", "Milliseconds since WDT last fed");
    mapper.AddMember("var0", &system_fault_t::var0, DATA_TYPE_UINT32, "", "var0 at fault (usage depends on fault type, see var1, var2, var3)");
    mapper.AddMember("var1", &system_fault_t::var1, DATA_TYPE_UINT32, "", "var1 at fault (usage depends on fault type, see var1, var2, var3)");
    mapper.AddMember("var2", &system_fault_t::var2, DATA_TYPE_UINT32, "", "var2 at fault (usage depends on fault type, see var1, var2, var3)");
    mapper.AddMember("var3", &system_fault_t::var3, DATA_TYPE_UINT32, "", "var3 at fault (usage depends on fault type, see var1, var2, var3)");
}

static void PopulateMapISBTimepulse(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<is_timepulse_t> mapper(data_set, did);
    mapper.AddMember("week", &is_timepulse_t::week, DATA_TYPE_UINT32, "", "GPS number of weeks since January 6th, 1980");
    mapper.AddMember("timeOfWeekMs", &is_timepulse_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "GPS time of week of the timepulse event");
    mapper.AddMember("status", &is_timepulse_t::status, DATA_TYPE_UINT32, "", "Timepulse status flags", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("syncCnt", &is_timepulse_t::syncCnt, DATA_TYPE_UINT32, "", "Count of timepulse sync events since power-on");
    mapper.AddArray("reserved", &is_timepulse_t::reserved, DATA_TYPE_UINT32, 4, {}, {}, DATA_FLAGS_READ_ONLY);
}

// PopulateMapPortMonitor is defined below, after the SN-8068 array-of-struct helper block
// (it calls registerArrayStruct / makePortIdentityFn which are defined there).

void PopulateMapNmeaMsgs(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<nmea_msgs_t> mapper(data_set, did);
    mapper.AddMember("options", &nmea_msgs_t::options, DATA_TYPE_UINT32, "", "Port selection[0x0=current, 0xFF=all, 0x1=ser0, 0x2=ser1, 0x4=ser2, 0x8=USB]. (see RMC_OPTIONS_...)", DATA_FLAGS_DISPLAY_HEX);    
    for (int i=0; i<MAX_nmeaBroadcastMsgPairs; i++)
    {
        mapper.AddMember2("[" + std::to_string(i) + "].ID",     i*sizeof(nmeaBroadcastMsgPair_t) + offsetof(nmeaBroadcastMsgPair_t, msgID),     DATA_TYPE_UINT8, "", "NMEA_ID (See eNmeaAsciiMsgId)");
        mapper.AddMember2("[" + std::to_string(i) + "].Period", i*sizeof(nmeaBroadcastMsgPair_t) + offsetof(nmeaBroadcastMsgPair_t, msgPeriod), DATA_TYPE_UINT8, "", "NMEA_PerieNmeaMsgIdin multiples of 200ms. Ie value of 1 is 200ms or 5 is 1000ms/1s. A value of 0 stops the message broadcast.");
    }
}

static void PopulateMapImu(data_set_t data_set[DID_COUNT], uint32_t did, string description)
{
    DataMapper<imu_t> mapper(data_set, did);
    mapper.AddMember("time", &imu_t::time, DATA_TYPE_F64, "s", "Time since boot up", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray2("pqr", offsetof(imu_t, I.pqr), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"Angular rate.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2, C_RAD2DEG);
    mapper.AddArray2("acc", offsetof(imu_t, I.acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Linear acceleration.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("status", &imu_t::status, DATA_TYPE_UINT32, "", s_imuStatusDescription, DATA_FLAGS_DISPLAY_HEX).renderExtended = renderImuStatus;
}

static void PopulateMapImus(data_set_t data_set[DID_COUNT], uint32_t did, string description)
{
    DataMapper<imus_t> mapper(data_set, did);
    mapper.AddMember("time", &imus_t::time, DATA_TYPE_F64, "s", "Time since boot up", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("status", &imus_t::status, DATA_TYPE_UINT32, "", s_imuStatusDescription, DATA_FLAGS_DISPLAY_HEX);
    mapper.AddArray2("I0.pqr", offsetof(imus_t, I[0].pqr), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"IMU 1 angular rate.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2, C_RAD2DEG);
    mapper.AddArray2("I0.acc", offsetof(imus_t, I[0].acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"IMU 1 linear acceleration.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray2("I1.pqr", offsetof(imus_t, I[1].pqr), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"IMU 2 angular rate.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2, C_RAD2DEG);
    mapper.AddArray2("I1.acc", offsetof(imus_t, I[1].acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"IMU 2 linear acceleration.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray2("I2.pqr", offsetof(imus_t, I[2].pqr), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"IMU 3 angular rate.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2, C_RAD2DEG);
    mapper.AddArray2("I2.acc", offsetof(imus_t, I[2].acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"IMU 3 linear acceleration.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray2("I3.pqr", offsetof(imus_t, I[3].pqr), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"IMU 4 angular rate.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2, C_RAD2DEG);
    mapper.AddArray2("I3.acc", offsetof(imus_t, I[3].acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"IMU 4 linear acceleration.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray2("I4.pqr", offsetof(imus_t, I[4].pqr), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"IMU 5 angular rate.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2, C_RAD2DEG);
    mapper.AddArray2("I4.acc", offsetof(imus_t, I[4].acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"IMU 5 linear acceleration.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
}

static void PopulateMapSysParams(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sys_params_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs",        &sys_params_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning, GMT", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("insStatus",           &sys_params_t::insStatus, DATA_TYPE_UINT32, "", s_insStatusDescription, DATA_FLAGS_DISPLAY_HEX | DATA_FLAGS_INS_STATUS).renderExtended = renderInsStatus;
    mapper.AddMember("hdwStatus",           &sys_params_t::hdwStatus, DATA_TYPE_UINT32, "", s_hdwStatusDescription, DATA_FLAGS_DISPLAY_HEX).renderExtended = renderHdwStatus;
    mapper.AddMember("imuTemp",             &sys_params_t::imuTemp, DATA_TYPE_F32, SYM_DEG_C, "IMU temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("baroTemp",            &sys_params_t::baroTemp, DATA_TYPE_F32, SYM_DEG_C, "Barometer temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("mcuTemp",             &sys_params_t::mcuTemp, DATA_TYPE_F32, SYM_DEG_C, "MCU temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("sysStatus",           &sys_params_t::sysStatus, DATA_TYPE_UINT32, "", "System Status Flags (See eSysStatusFlags)", DATA_FLAGS_DISPLAY_HEX).renderExtended = renderSysStatus;
    mapper.AddMember("sampleTaskPeriodMs",  &sys_params_t::sampleTaskPeriodMs, DATA_TYPE_UINT32, "ms", "IMU sample task period, not the sensor sample period (see eImuOdr). Zero disables sensor sampling");
    mapper.AddMember("navOutputPeriodMs",   &sys_params_t::navOutputPeriodMs, DATA_TYPE_UINT32, "ms", "Navigation/AHRS filter ouput period");
    mapper.AddMember("navUpdatePeriodMs",   &sys_params_t::navUpdatePeriodMs, DATA_TYPE_UINT32, "ms", "Navigation/AHRS filter update period", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("sensorTruePeriod",    &sys_params_t::sensorTruePeriod, DATA_TYPE_F64, "us", "Actual sample period relative to GNSS PPS", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4, 1.0e6);
    mapper.AddMember("flashCfgChecksum",    &sys_params_t::flashCfgChecksum, DATA_TYPE_UINT32, "", "Flash config checksum used with host SDK synchronization", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("genFaultCode",        &sys_params_t::genFaultCode, DATA_TYPE_UINT32, "", "General fault code descriptor", DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGenFaultCode;
    mapper.AddMember("upTime",              &sys_params_t::upTime, DATA_TYPE_F64, "s", "Local time since startup", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
}

static void PopulateMapSysSensors(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sys_sensors_t> mapper(data_set, did);
    mapper.AddMember("time", &sys_sensors_t::time, DATA_TYPE_F64, "s", "Time since boot up", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("temp", &sys_sensors_t::temp, DATA_TYPE_F32, SYM_DEG_C, "System temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray("pqr", &sys_sensors_t::pqr, DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"Angular rate"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4, C_RAD2DEG);
    mapper.AddArray("acc", &sys_sensors_t::acc, DATA_TYPE_F32, 3, {SYM_M_PER_S}, {"Linear acceleration"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray("mag", &sys_sensors_t::mag, DATA_TYPE_F32, 3, {""}, {"Magnetometer normalized gauss"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("bar", &sys_sensors_t::bar, DATA_TYPE_F32, "kPa", "Barometric pressure", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3 );
    mapper.AddMember("barTemp", &sys_sensors_t::barTemp, DATA_TYPE_F32, "m", "Barometer MSL altitude", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2 );
    mapper.AddMember("mslBar", &sys_sensors_t::mslBar, DATA_TYPE_F32, "C", "Barometer temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("humidity", &sys_sensors_t::humidity, DATA_TYPE_F32, "%rH", "Relative humidity, 0%-100%", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("vin", &sys_sensors_t::vin, DATA_TYPE_F32, "V", "System input voltage", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("ana1", &sys_sensors_t::ana1, DATA_TYPE_F32, "V", "ADC analog 1 input voltage", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("ana3", &sys_sensors_t::ana1, DATA_TYPE_F32, "V", "ADC analog 3 input voltage", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("ana4", &sys_sensors_t::ana1, DATA_TYPE_F32, "V", "ADC analog 4 input voltage", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
}

static void PopulateMapRmc(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<rmc_t> mapper(data_set, did);
    mapper.AddMember("bits", &rmc_t::bits, DATA_TYPE_UINT64, "", "Data stream enable bits for the specified ports.  (see RMC_BITS_...)", DATA_FLAGS_DISPLAY_HEX).renderExtended = renderRmcBits;
    mapper.AddMember("options", &rmc_t::options, DATA_TYPE_UINT32, "", "Options to select alternate ports to output data, etc.  (see RMC_OPTIONS_...)", DATA_FLAGS_DISPLAY_HEX).renderExtended = renderRmcOptions;
}

void PopulateMapIns1(data_set_t data_set[DID_COUNT], uint32_t did)
{
    std::string str;
    DataMapper<ins_1_t> mapper(data_set, did);
    uint32_t flags = DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3;
    mapper.AddMember("week", &ins_1_t::week, DATA_TYPE_UINT32, "week", "Weeks since Jan 6, 1980", flags);
    mapper.AddMember("timeOfWeek", &ins_1_t::timeOfWeek, DATA_TYPE_F64, "s", "Time of week since Sunday morning, GMT", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("insStatus", &ins_1_t::insStatus, DATA_TYPE_UINT32,  "", s_insStatusDescription, DATA_FLAGS_DISPLAY_HEX | DATA_FLAGS_INS_STATUS).renderExtended = renderInsStatus;
    mapper.AddMember("hdwStatus", &ins_1_t::hdwStatus, DATA_TYPE_UINT32,  "", s_hdwStatusDescription, DATA_FLAGS_DISPLAY_HEX).renderExtended = renderHdwStatus;
    mapper.AddVec3Rpy("theta", offsetof(ins_1_t,theta), DATA_TYPE_F32, SYM_DEG, "euler angle", flags | DATA_FLAGS_ANGLE, C_RAD2DEG); // ERROR_THRESH_ROLLPITCH);
    mapper.AddVec3Xyz("uvw", offsetof(ins_1_t,uvw), DATA_TYPE_F32, "m/s", "velocity in body frame", flags);
    str = " offset from reference LLA";
    mapper.AddArray("ned", &ins_1_t::ned, DATA_TYPE_F32, 3, {"m"}, {"North"+str, "East"+str, "Down"+str}, flags);
    mapper.AddLlaDegM("lla", offsetof(ins_1_t, lla), "WGS84 coordinate", "ellipsoid altitude", DATA_FLAGS_READ_ONLY);
}

static void PopulateMapIns2(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<ins_2_t> mapper(data_set, did);
    uint32_t flags = DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3;
    mapper.AddMember("week", &ins_2_t::week, DATA_TYPE_UINT32, "week", "Weeks since Jan 6, 1980", flags);
    mapper.AddMember("timeOfWeek", &ins_2_t::timeOfWeek, DATA_TYPE_F64, "s", "Time of week since Sunday morning, GMT", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("insStatus", &ins_2_t::insStatus, DATA_TYPE_UINT32,  "", s_insStatusDescription, DATA_FLAGS_DISPLAY_HEX | DATA_FLAGS_INS_STATUS).renderExtended = renderInsStatus;
    mapper.AddMember("hdwStatus", &ins_2_t::hdwStatus, DATA_TYPE_UINT32,  "", s_hdwStatusDescription, DATA_FLAGS_DISPLAY_HEX).renderExtended = renderHdwStatus;
    std::string str = " quaternion body rotation with respect to NED";
    mapper.AddArray("qn2b", &ins_2_t::qn2b, DATA_TYPE_F32, 4, {""}, {"W"+str, "X"+str, "Y"+str, "Z"+str}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddVec3Xyz("uvw", offsetof(ins_2_t, uvw), DATA_TYPE_F32, "m/s", "velocity in body frame", flags);
    mapper.AddLlaDegM("lla", offsetof(ins_2_t, lla), "WGS84 coordinate", "ellipsoid altitude", DATA_FLAGS_READ_ONLY);
}

static void PopulateMapIns3(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<ins_3_t> mapper(data_set, did);
    uint32_t flags = DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3;
    mapper.AddMember("week", &ins_3_t::week, DATA_TYPE_UINT32, "week", "Weeks since Jan 6, 1980", flags);
    mapper.AddMember("timeOfWeek", &ins_3_t::timeOfWeek, DATA_TYPE_F64, "s", "Time of week since Sunday morning, GMT", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("insStatus", &ins_3_t::insStatus, DATA_TYPE_UINT32,  "", s_insStatusDescription, DATA_FLAGS_DISPLAY_HEX | DATA_FLAGS_INS_STATUS).renderExtended = renderInsStatus;
    mapper.AddMember("hdwStatus", &ins_3_t::hdwStatus, DATA_TYPE_UINT32,  "", s_hdwStatusDescription, DATA_FLAGS_DISPLAY_HEX).renderExtended = renderHdwStatus;
    std::string str = " quaternion body rotation with respect to NED";
    mapper.AddArray("qn2b", &ins_3_t::qn2b, DATA_TYPE_F32, 4, {""}, {"W"+str, "X"+str, "Y"+str, "Z"+str}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddVec3Xyz("uvw", offsetof(ins_3_t, uvw), DATA_TYPE_F32, "m/s", "velocity in body frame", flags);
    mapper.AddLlaDegM("lla", offsetof(ins_3_t, lla), "WGS84 coordinate", "ellipsoid altitude", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("msl", &ins_3_t::msl, DATA_TYPE_F32, "m", "Height above mean sea level (MSL)", flags);
}

static void PopulateMapIns4(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<ins_4_t> mapper(data_set, did);
    uint32_t flags = DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3;
    mapper.AddMember("week", &ins_4_t::week, DATA_TYPE_UINT32, "week", "Weeks since Jan 6, 1980", flags);
    mapper.AddMember("timeOfWeek", &ins_4_t::timeOfWeek, DATA_TYPE_F64, "s", "Time of week since Sunday morning, GMT", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("insStatus", &ins_4_t::insStatus, DATA_TYPE_UINT32,  "", s_insStatusDescription, DATA_FLAGS_DISPLAY_HEX | DATA_FLAGS_INS_STATUS).renderExtended = renderInsStatus;
    mapper.AddMember("hdwStatus", &ins_4_t::hdwStatus, DATA_TYPE_UINT32,  "", s_hdwStatusDescription, DATA_FLAGS_DISPLAY_HEX).renderExtended = renderHdwStatus;
    std::string str = " quaternion body rotation with respect to ECEF";
    mapper.AddArray("qe2b", &ins_4_t::qe2b, DATA_TYPE_F32, 4, {""}, {"W"+str, "X"+str, "Y"+str, "Z"+str}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddVec3Xyz("ve", offsetof(ins_4_t,ve), DATA_TYPE_F32, "m/s", "velocity in ECEF (earth-centered earth-fixed) frame", flags);
    mapper.AddVec3Xyz("ecef", offsetof(ins_4_t,ecef), DATA_TYPE_F64, "m", "position in ECEF (earth-centered earth-fixed) frame", flags);
}

static void PopulateMapGnssPos(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gnss_pos_t> mapper(data_set, did);
    mapper.AddMember("week", &gnss_pos_t::week, DATA_TYPE_UINT32, "week", "Weeks since Jan 6, 1980", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("timeOfWeekMs", &gnss_pos_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("status", &gnss_pos_t::status, DATA_TYPE_UINT32, "", "GNSS status: [0x000000xx] number of satellites used, [0x0000xx00] fix type, [0x00xx0000] status flags", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX | DATA_FLAGS_GNSS_STATUS).renderExtended = renderGnssStatusBits;
    mapper.AddArray("ecef", &gnss_pos_t::ecef, DATA_TYPE_F64, 3, {"m"}, {"Position in ECEF {x,y,z}"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddLlaDegM("lla", offsetof(gnss_pos_t, lla), "", "ellipsoid altitude", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("hMSL", &gnss_pos_t::hMSL, DATA_TYPE_F32, "m", "Meters above sea level", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("hAcc", &gnss_pos_t::hAcc, DATA_TYPE_F32, "m", "Position horizontal accuracy", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vAcc", &gnss_pos_t::vAcc, DATA_TYPE_F32, "m", "Position vertical accuracy", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("pDop", &gnss_pos_t::pDop, DATA_TYPE_F32, "m", "Position dilution of precision", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("cnoMean", &gnss_pos_t::cnoMean, DATA_TYPE_F32, "dBHz", "Average of non-zero satellite carrier to noise ratios (signal strengths)", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_1);
    mapper.AddMember("towOffset", &gnss_pos_t::towOffset, DATA_TYPE_F64, "sec", "Time sync offset from local clock", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_5);
    mapper.AddMember("leapS", &gnss_pos_t::leapS, DATA_TYPE_UINT8, "", "GNSS leap seconds (GNSS-UTC). Receiver's best knowledge of the leap seconds offset from UTC to GNSS time.", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("satsUsed", &gnss_pos_t::satsUsed, DATA_TYPE_UINT8, "", "Number of satellites used in the solution", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("cnoMeanSigma", &gnss_pos_t::cnoMeanSigma, DATA_TYPE_UINT8, "10dBHz", "10x standard deviation of CNO mean over past 5 seconds", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("status2", &gnss_pos_t::status2, DATA_TYPE_UINT8, "", "(see eGnssStatus2) GNSS status2: [0x0X] Spoofing/Jamming status, [0xX0] Unused", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX ).renderExtended = renderGnssStatus2;
}

static void PopulateMapGnssVel(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gnss_vel_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", &gnss_vel_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray("vel", &gnss_vel_t::vel, DATA_TYPE_F32, 3, {"m/s"}, {"Velocity in ECEF {vx,vy,vz} or NED {vN, vE, 0} if status GNSS_STATUS_FLAGS_GNSS_NMEA_DATA = 0 or 1"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("sAcc", &gnss_vel_t::sAcc, DATA_TYPE_F32, "m/s", "Speed accuracy", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("status", &gnss_vel_t::status, DATA_TYPE_UINT32, "", "GNSS status: NMEA input if status flag GNSS_STATUS_FLAGS_GNSS_NMEA_DATA", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGnssStatusBits;;
}

// ===== SN-8068: array-of-struct element model + generic per-DID element identity =====
//
// Registry of array-of-struct descriptors keyed by DID. Populated once during
// cISDataMappings construction (singleton); read by the static accessors below.
// Additive: existing nameToInfo entries, indexToInfo, and ElementCount iteration
// order are untouched — the "<struct>.<field>" views go into nameToInfo only.
//
// Construct-on-first-use: the singleton whose constructor populates this registry
// (cISDataMappingsInternal::s_map) is a value-typed static defined in a different
// translation unit, so plain file-scope static init here is not guaranteed to run
// first. A function-local static is initialized on first access, closing that
// static-initialization-order hole.
static std::map<uint32_t, std::vector<array_struct_info_t>>& s_arrayStructInfo()
{
    static std::map<uint32_t, std::vector<array_struct_info_t>> registry;
    return registry;
}

namespace
{
    // One inner-struct field to expose as "<struct>.<field>".
    struct StructArrayFieldDecl
    {
        const char* name;
        uint32_t    offsetInElement;    // byte offset of the field within the inner element struct
        eDataType   type;
        const char* units;
        const char* description;
        int         flags;
    };

    inline uint32_t readCount(const uint8_t* buf, uint32_t off, eDataType type)
    {
        switch (type)
        {
            case DATA_TYPE_UINT8:  return buf[off];
            case DATA_TYPE_UINT16: { uint16_t v; memcpy(&v, buf + off, 2); return v; }
            case DATA_TYPE_INT32:  { int32_t  v; memcpy(&v, buf + off, 4); return (v < 0 ? 0u : (uint32_t)v); }
            case DATA_TYPE_UINT32: default: { uint32_t v; memcpy(&v, buf + off, 4); return v; }
        }
    }

    // Default identity: a slot whose identity is simply its array index. Used for any
    // array-of-struct DID that does not register a semantic decoder.
    element_identity_t defaultElementIdentity(const uint8_t* /*buf*/, uint32_t slot)
    {
        return { (uint64_t)slot, "[" + std::to_string(slot) + "]", true };
    }

    // GNSS constellation single-letter prefix. Uses the Inertial Sense eSatSvGnssId
    // enum (data_sets.h) — NOT the u-blox numbering.
    inline const char* gnssConstellationPrefix(uint8_t gnssId)
    {
        switch (gnssId)
        {
            case SAT_SV_GNSS_ID_GPS:  return "G";    // 1 GPS
            case SAT_SV_GNSS_ID_SBS:  return "S";    // 2 SBAS
            case SAT_SV_GNSS_ID_GAL:  return "E";    // 3 Galileo
            case SAT_SV_GNSS_ID_BEI:  return "C";    // 4 BeiDou
            case SAT_SV_GNSS_ID_QZS:  return "J";    // 5 QZSS
            case SAT_SV_GNSS_ID_GLO:  return "R";    // 6 GLONASS
            case SAT_SV_GNSS_ID_IRN:  return "I";    // 7 IRNSS / NavIC
            case SAT_SV_GNSS_ID_IME:  return "M";    // 8 IMES
            default:                  return "U";    // 0 unknown / multi-constellation
        }
    }

    // Identity decoder for GNSS SAT/SIG: a satellite's identity is (constellation, svId/PRN),
    // stable across messages even as it migrates between sat[]/sig[] slots. Live slots are the
    // first `count` (numSats / numSigs); an svId of 0 is treated as an empty sentinel.
    ElementIdentityFn makeGnssSvIdentityFn(uint32_t base, uint32_t stride,
                                           uint32_t gnssIdOff, uint32_t svIdOff,
                                           uint32_t countOff)
    {
        return [=](const uint8_t* buf, uint32_t slot) -> element_identity_t
        {
            uint32_t n = readCount(buf, countOff, DATA_TYPE_UINT32);
            const uint8_t* e = buf + base + (size_t)slot * stride;
            uint8_t gnssId = e[gnssIdOff];
            uint8_t svId   = e[svIdOff];
            element_identity_t id;
            id.keyId = ((uint64_t)gnssId << 8) | svId;
            id.label = std::string(gnssConstellationPrefix(gnssId)) + std::to_string(svId);
            id.valid = (slot < n) && (svId != 0);
            return id;
        };
    }

    inline const char* portTypeName(uint8_t typeNibbleHi)   // (portInfo & 0xF0)
    {
        switch (typeNibbleHi)
        {
            case PORT_MON_PORT_TYPE_UART: return "ser";
            case PORT_MON_PORT_TYPE_USB:  return "usb";
            case PORT_MON_PORT_TYPE_SPI:  return "spi";
            case PORT_MON_PORT_TYPE_I2C:  return "i2c";
            case PORT_MON_PORT_TYPE_CAN:  return "can";
            default:                      return "port";
        }
    }

    // Identity decoder for port_monitor_t: a port's identity is encoded in portInfo
    // (high nibble = type per ePortMonPortType, low nibble = index) -> "ser0", "usb1", etc.
    // Port slots are fixed, but a slot with no decodable type is treated as unpopulated.
    ElementIdentityFn makePortIdentityFn(uint32_t base, uint32_t stride, uint32_t portInfoOff)
    {
        return [=](const uint8_t* buf, uint32_t slot) -> element_identity_t
        {
            const uint8_t* e = buf + base + (size_t)slot * stride;
            uint8_t portInfo = e[portInfoOff];
            uint8_t typeHi = portInfo & 0xF0;
            uint8_t idx    = portInfo & 0x0F;
            element_identity_t id;
            id.keyId = portInfo;        // type+index byte is the stable port identity
            id.label = std::string(portTypeName(typeHi)) + std::to_string(idx);
            id.valid = (typeHi != 0) && (typeHi < PORT_MON_PORT_TYPE_MAX);
            return id;
        };
    }

    // Register the inner fields of an array-of-struct member as "<struct>.<field>" views in
    // nameToInfo (offset = base + fieldOffset, elementSize = struct stride, arraySize = max),
    // and record an array_struct_info_t (with identity decoder) for variable-count, identity-
    // keyed consumers. Does NOT touch indexToInfo / elementToInfo / elementCount, so existing
    // ElementCount()/ElementToInfo() iteration is unaffected.
    void registerArrayStruct(data_set_t& ds, uint32_t did,
                             const std::string& structName,
                             uint32_t arrayBaseOffset, uint32_t elementStride, uint32_t maxElements,
                             uint32_t countOffset, eDataType countType,
                             ElementIdentityFn identity,
                             const std::vector<StructArrayFieldDecl>& fields)
    {
        // Idempotent against accidental re-registration of the same struct on a DID.
        auto& vec = s_arrayStructInfo()[did];
        for (const auto& existing : vec)
            if (existing.structName == structName) return;

        for (const auto& f : fields)
        {
            const std::string name = structName + "." + f.name;
            data_info_t info{};
            info.offset      = arrayBaseOffset + f.offsetInElement;
            info.size        = elementStride * maxElements;     // total span of the array region
            info.type        = f.type;
            info.arraySize   = maxElements;
            info.elementSize = elementStride;                   // STRIDE: offset + slot*elementSize addresses element `slot`
            info.flags       = eDataFlags(f.flags);
            info.name        = name;
            info.units       = { f.units ? f.units : "" };
            info.description = { f.description ? f.description : "" };
            info.conversion  = 1.0;
            info.renderBasic    = renderVariableToString;
            info.renderExtended = renderVariableAndStatsToString;
            ds.nameToInfo[name] = info;
        }

        array_struct_info_t asi;
        asi.structName      = structName;
        asi.arrayBaseOffset = arrayBaseOffset;
        asi.elementStride   = elementStride;
        asi.maxElements     = maxElements;
        asi.countOffset     = countOffset;
        asi.countType       = countType;
        asi.identity        = identity ? std::move(identity) : ElementIdentityFn(defaultElementIdentity);
        vec.push_back(std::move(asi));
    }
} // namespace

const std::vector<array_struct_info_t>* cISDataMappings::ArrayStructFields(uint32_t did)
{
    DataSet(did);   // ensure the singleton (and thus the array-struct registry) has been built
    auto& registry = s_arrayStructInfo();
    auto it = registry.find(did);
    return (it != registry.end()) ? &it->second : nullptr;
}

uint32_t cISDataMappings::ElementCountForRecord(const array_struct_info_t& info, const uint8_t* recordBuf)
{
    if (!recordBuf || info.maxElements == 0) return 0;
    uint32_t n = readCount(recordBuf, info.countOffset, info.countType);
    return (n > info.maxElements) ? info.maxElements : n;
}

element_identity_t cISDataMappings::ElementIdentity(const array_struct_info_t& info, const uint8_t* recordBuf, uint32_t slot)
{
    if (!recordBuf || slot >= info.maxElements || !info.identity)
        return {};
    return info.identity(recordBuf, slot);
}

static void PopulateMapGnssSat(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gnss_sat_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", &gnss_sat_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning, GMT", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("numSats", &gnss_sat_t::numSats, DATA_TYPE_UINT32, "", "Number of satellites in sky", DATA_FLAGS_READ_ONLY);
    // Account the per-satellite array region for the DataMapper size check; the inner fields
    // are exposed individually below as "sat.<field>" (SN-8068 array-of-struct model) rather
    // than as ~300 flat sat0..sat49 entries.
    mapper.AddMember2("sat", offsetof(gnss_sat_t, sat), DATA_TYPE_BINARY, "", "Per-satellite array; expanded as sat.<field> across all tracked satellites", DATA_FLAGS_READ_ONLY, 1.0, (uint32_t)(MAX_NUM_SATELLITES * sizeof(gnss_sat_sv_t)));

    registerArrayStruct(data_set[did], did, "sat",
        (uint32_t)offsetof(gnss_sat_t, sat), (uint32_t)sizeof(gnss_sat_sv_t), (uint32_t)MAX_NUM_SATELLITES,
        (uint32_t)offsetof(gnss_sat_t, numSats), DATA_TYPE_UINT32,
        makeGnssSvIdentityFn((uint32_t)offsetof(gnss_sat_t, sat), (uint32_t)sizeof(gnss_sat_sv_t),
                             (uint32_t)offsetof(gnss_sat_sv_t, gnssId), (uint32_t)offsetof(gnss_sat_sv_t, svId),
                             (uint32_t)offsetof(gnss_sat_t, numSats)),
        {
            { "gnssId", (uint32_t)offsetof(gnss_sat_sv_t, gnssId), DATA_TYPE_UINT8,  "",     "GNSS constellation id (eSatSvGnssId: 1 GPS,2 SBAS,3 GAL,4 BDS,5 QZSS,6 GLO,7 IRN,8 IMES)", DATA_FLAGS_READ_ONLY },
            { "svId",   (uint32_t)offsetof(gnss_sat_sv_t, svId),   DATA_TYPE_UINT8,  "",     "Satellite vehicle id (PRN)",          DATA_FLAGS_READ_ONLY },
            { "elev",   (uint32_t)offsetof(gnss_sat_sv_t, elev),   DATA_TYPE_INT8,   "deg",  "Elevation (-90..90)",                 DATA_FLAGS_READ_ONLY },
            { "azim",   (uint32_t)offsetof(gnss_sat_sv_t, azim),   DATA_TYPE_INT16,  "deg",  "Azimuth (0..360)",                    DATA_FLAGS_READ_ONLY },
            { "cno",    (uint32_t)offsetof(gnss_sat_sv_t, cno),    DATA_TYPE_UINT8,  "dBHz", "Carrier-to-noise density ratio",      DATA_FLAGS_READ_ONLY },
            { "status", (uint32_t)offsetof(gnss_sat_sv_t, status), DATA_TYPE_UINT16, "",     "Satellite status flags (eSatSvStatus)", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX },
        });
}

static void PopulateMapGnssSig(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gnss_sig_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", &gnss_sig_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning, GMT", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("numSigs", &gnss_sig_t::numSigs, DATA_TYPE_UINT32, "", "Number of signals in sky", DATA_FLAGS_READ_ONLY);
    // See PopulateMapGnssSat: the per-signal array is exposed as "sig.<field>" rather than flat.
    mapper.AddMember2("sig", offsetof(gnss_sig_t, sig), DATA_TYPE_BINARY, "", "Per-signal array; expanded as sig.<field> across all tracked signals", DATA_FLAGS_READ_ONLY, 1.0, (uint32_t)(MAX_NUM_SAT_SIGNALS * sizeof(gnss_sig_sv_t)));

    registerArrayStruct(data_set[did], did, "sig",
        (uint32_t)offsetof(gnss_sig_t, sig), (uint32_t)sizeof(gnss_sig_sv_t), (uint32_t)MAX_NUM_SAT_SIGNALS,
        (uint32_t)offsetof(gnss_sig_t, numSigs), DATA_TYPE_UINT32,
        makeGnssSvIdentityFn((uint32_t)offsetof(gnss_sig_t, sig), (uint32_t)sizeof(gnss_sig_sv_t),
                             (uint32_t)offsetof(gnss_sig_sv_t, gnssId), (uint32_t)offsetof(gnss_sig_sv_t, svId),
                             (uint32_t)offsetof(gnss_sig_t, numSigs)),
        {
            { "gnssId",  (uint32_t)offsetof(gnss_sig_sv_t, gnssId),  DATA_TYPE_UINT8,  "",     "GNSS constellation id",               DATA_FLAGS_READ_ONLY },
            { "svId",    (uint32_t)offsetof(gnss_sig_sv_t, svId),    DATA_TYPE_UINT8,  "",     "Satellite vehicle id (PRN)",          DATA_FLAGS_READ_ONLY },
            { "sigId",   (uint32_t)offsetof(gnss_sig_sv_t, sigId),   DATA_TYPE_UINT8,  "",     "Signal id / frequency band",          DATA_FLAGS_READ_ONLY },
            { "cno",     (uint32_t)offsetof(gnss_sig_sv_t, cno),     DATA_TYPE_UINT8,  "dBHz", "Carrier-to-noise density ratio",      DATA_FLAGS_READ_ONLY },
            { "quality", (uint32_t)offsetof(gnss_sig_sv_t, quality), DATA_TYPE_UINT8,  "",     "Signal quality indicator (eSatSigQuality)", DATA_FLAGS_READ_ONLY },
            { "status",  (uint32_t)offsetof(gnss_sig_sv_t, status),  DATA_TYPE_UINT16, "",     "Signal status flags (eSatSigStatus)", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX },
        });
}

// Relocated from above so it follows the SN-8068 array-of-struct helper block.
void PopulateMapPortMonitor(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<port_monitor_t> mapper(data_set, did);
    mapper.AddMember("activePorts", &port_monitor_t::activePorts, DATA_TYPE_UINT8, "", "Number of active ports", DATA_FLAGS_READ_ONLY);
    for (int i=0; i<NUM_COM_PORTS; i++)
    {
        mapper.AddMember2("[" + std::to_string(i) + "].portInfo",           i*sizeof(port_stats_t) + offsetof(port_stats_t, portInfo), DATA_TYPE_UINT8, "", "High nib port type (see ePortMonPortType) low nib index.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX);
        mapper.AddMember2("[" + std::to_string(i) + "].status",             i*sizeof(port_stats_t) + offsetof(port_stats_t, status), DATA_TYPE_UINT32, "", "", DATA_FLAGS_DISPLAY_HEX);
        mapper.AddMember2("[" + std::to_string(i) + "].txBytesPerSec",      i*sizeof(port_stats_t) + offsetof(port_stats_t, txBytesPerSec), DATA_TYPE_UINT32, "bytes/s", "Tx data rate", DATA_FLAGS_READ_ONLY);
        mapper.AddMember2("[" + std::to_string(i) + "].rxBytesPerSec",      i*sizeof(port_stats_t) + offsetof(port_stats_t, rxBytesPerSec), DATA_TYPE_UINT32, "bytes/s", "Rx data rate", DATA_FLAGS_READ_ONLY);
        mapper.AddMember2("[" + std::to_string(i) + "].txBytes",            i*sizeof(port_stats_t) + offsetof(port_stats_t, txBytes), DATA_TYPE_UINT32, "bytes", "Tx byte count");
        mapper.AddMember2("[" + std::to_string(i) + "].rxBytes",            i*sizeof(port_stats_t) + offsetof(port_stats_t, rxBytes), DATA_TYPE_UINT32, "bytes", "Rx byte count");
        mapper.AddMember2("[" + std::to_string(i) + "].txDataDrops",        i*sizeof(port_stats_t) + offsetof(port_stats_t, txDataDrops), DATA_TYPE_UINT32, "", "Tx buffer data drop occurrences");
        mapper.AddMember2("[" + std::to_string(i) + "].rxOverflows",        i*sizeof(port_stats_t) + offsetof(port_stats_t, rxOverflows), DATA_TYPE_UINT32, "", "Rx buffer overflow occurrences");
        mapper.AddMember2("[" + std::to_string(i) + "].txBytesDropped",     i*sizeof(port_stats_t) + offsetof(port_stats_t, txBytesDropped), DATA_TYPE_UINT32, "bytes", "Tx number of bytes that were not sent");
        mapper.AddMember2("[" + std::to_string(i) + "].rxChecksumErrors",   i*sizeof(port_stats_t) + offsetof(port_stats_t, rxChecksumErrors), DATA_TYPE_UINT32, "", "Rx number of checksum failures");
    }

    // SN-8068: additionally expose the per-port fields once as "port.<field>", fanned out
    // across all ports and labeled by port identity (ser0/usb1/...). The flat "[i].field"
    // entries above are kept for backward compatibility (cltool/EvalTool name lookups).
    registerArrayStruct(data_set[did], did, "port",
        0u, (uint32_t)sizeof(port_stats_t), (uint32_t)NUM_COM_PORTS,
        (uint32_t)offsetof(port_monitor_t, activePorts), DATA_TYPE_UINT8,
        makePortIdentityFn(0u, (uint32_t)sizeof(port_stats_t), (uint32_t)offsetof(port_stats_t, portInfo)),
        {
            { "portInfo",         (uint32_t)offsetof(port_stats_t, portInfo),         DATA_TYPE_UINT8,  "",        "High nib port type (see ePortMonPortType) low nib index", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX },
            { "status",           (uint32_t)offsetof(port_stats_t, status),           DATA_TYPE_UINT32, "",        "Status",                          DATA_FLAGS_DISPLAY_HEX },
            { "txBytesPerSec",    (uint32_t)offsetof(port_stats_t, txBytesPerSec),    DATA_TYPE_UINT32, "bytes/s", "Tx data rate",                    DATA_FLAGS_READ_ONLY },
            { "rxBytesPerSec",    (uint32_t)offsetof(port_stats_t, rxBytesPerSec),    DATA_TYPE_UINT32, "bytes/s", "Rx data rate",                    DATA_FLAGS_READ_ONLY },
            { "txBytes",          (uint32_t)offsetof(port_stats_t, txBytes),          DATA_TYPE_UINT32, "bytes",   "Tx byte count",                   0 },
            { "rxBytes",          (uint32_t)offsetof(port_stats_t, rxBytes),          DATA_TYPE_UINT32, "bytes",   "Rx byte count",                   0 },
            { "txDataDrops",      (uint32_t)offsetof(port_stats_t, txDataDrops),      DATA_TYPE_UINT32, "",        "Tx buffer data drop occurrences", 0 },
            { "rxOverflows",      (uint32_t)offsetof(port_stats_t, rxOverflows),      DATA_TYPE_UINT32, "",        "Rx buffer overflow occurrences",  0 },
            { "txBytesDropped",   (uint32_t)offsetof(port_stats_t, txBytesDropped),   DATA_TYPE_UINT32, "bytes",   "Tx bytes not sent",               0 },
            { "rxChecksumErrors", (uint32_t)offsetof(port_stats_t, rxChecksumErrors), DATA_TYPE_UINT32, "",        "Rx checksum failures",            0 },
        });
}

static void PopulateMapGnssVersion(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gnss_version_t> mapper(data_set, did);
    mapper.AddMember("swVersion", &gnss_version_t::swVersion, DATA_TYPE_STRING, "", "Software version");
    mapper.AddMember("hwVersion", &gnss_version_t::hwVersion, DATA_TYPE_STRING, "", "Hardware version");
    mapper.AddArray("extension", &gnss_version_t::extension, DATA_TYPE_STRING, GNSS_VER_NUM_EXTENSIONS, {""}, {"Extension 30 bytes array description."});
}

/**
 * Maps DID_GNSS1_STATUS and DID_GNSS2_STATUS (gnss_status_t).
 *
 * Each cell of the per-constellation, per-band table is mapped as two fields named after the constellation and the band,
 * for example gpsL1Count and gpsL1Cno, so every tool that works from the mappings (YAML, CSV, EvalTool) shows the table.
 * The table is an optional tail: when a message is sent without it, the band fields lie past the received size and read as
 * absent rather than as stale data.
 *
 * @param data_set  The data set table to register the mapping in.
 * @param did       The DID to map, DID_GNSS1_STATUS or DID_GNSS2_STATUS.
 */
static void PopulateMapGnssStatus(data_set_t data_set[DID_COUNT], uint32_t did) {
    DataMapper<gnss_status_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", &gnss_status_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning, GMT. Local time when the receiver's time is not valid.",
                     DATA_FLAGS_READ_ONLY);
    mapper
        .AddMember("status", &gnss_status_t::status, DATA_TYPE_UINT32, "", "Receiver status flags (eGnssRcvrStatus): lifecycle phase, antenna state and fault bits",
                   DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX)
        .renderExtended = renderGnssRcvrStatus;
    mapper
        .AddMember("initStep", &gnss_status_t::initStep, DATA_TYPE_UINT8, "",
                   "Init step (gnss::GnssStep): the step being run, the step that failed while faulted, or the step that warned while degraded", DATA_FLAGS_READ_ONLY)
        .renderExtended = renderGnssInitStep;
    mapper.AddMember("faultReason", &gnss_status_t::faultReason, DATA_TYPE_UINT8, "", "Opaque diagnostic code for why the init step failed; meaningful to Inertial Sense only; 0 = none", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("initCount", &gnss_status_t::initCount, DATA_TYPE_UINT8, "", "Times init has started over since boot; 0 = never restarted, wraps 255 to 1", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("rxErrorCount", &gnss_status_t::rxErrorCount, DATA_TYPE_UINT16, "", "Frames from the receiver that failed checksum or parsing since boot", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("satsTracked", &gnss_status_t::satsTracked, DATA_TYPE_UINT8, "", "Satellites tracked: non-zero C/N0 and a known elevation", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("satsUsed", &gnss_status_t::satsUsed, DATA_TYPE_UINT8, "", "Satellites used in the position solution", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("cnoUsed", &gnss_status_t::cnoUsed, DATA_TYPE_UINT8, "dBHz", "Mean C/N0 of the satellites used in the solution", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("rcvrInfo", &gnss_status_t::rcvrInfo, DATA_TYPE_STRING, "", "Receiver type and firmware version", DATA_FLAGS_READ_ONLY);
    // Constellation names in gnss_status_t.band order (gnssId - SAT_SV_GNSS_ID_GPS), and band names in eGnssBand order
    static const char* const CONST_NAME[GNSS_STATUS_NUM_CONST] = {"gps", "sbas", "galileo", "beidou", "qzss", "glonass", "navic"};
    static const char* const CONST_LABEL[GNSS_STATUS_NUM_CONST] = {"GPS", "SBAS", "Galileo", "BeiDou", "QZSS", "GLONASS", "NavIC"};
    static const char* const BAND_NAME[GNSS_BAND_COUNT] = {"L1", "L2", "L5", "E5B"};
    static_assert(sizeof(CONST_NAME) / sizeof(CONST_NAME[0]) == GNSS_STATUS_NUM_CONST, "one name per constellation in gnss_status_t.band");
    static_assert(sizeof(BAND_NAME) / sizeof(BAND_NAME[0]) == GNSS_BAND_COUNT, "one name per eGnssBand");
    for (int c = 0; c < GNSS_STATUS_NUM_CONST; c++) {
        for (int b = 0; b < GNSS_BAND_COUNT; b++) {
            const uint32_t cell = (uint32_t)(offsetof(gnss_status_t, band) + (c * GNSS_BAND_COUNT + b) * sizeof(gnss_status_band_t));
            const std::string field = std::string(CONST_NAME[c]) + BAND_NAME[b];
            const std::string label = std::string(CONST_LABEL[c]) + " " + BAND_NAME[b];
            mapper.AddMember2(field + "Count", cell + (uint32_t)offsetof(gnss_status_band_t, count), DATA_TYPE_UINT8, "", label + " satellites tracked", DATA_FLAGS_READ_ONLY);
            mapper.AddMember2(field + "Cno", cell + (uint32_t)offsetof(gnss_status_band_t, cno), DATA_TYPE_UINT8, "dBHz", label + " mean C/N0 of the tracked signals", DATA_FLAGS_READ_ONLY);
        }
    }
}

static void PopulateMapGnssTimepulse(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gnss_timesync_t> mapper(data_set, did);
    mapper.AddMember("towOffset", &gnss_timesync_t::towOffset, DATA_TYPE_F64, "s", "Week seconds offset from MCU to GNSS time.", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("towGps", &gnss_timesync_t::towGps, DATA_TYPE_F64, "s", "Week seconds for next timepulse (from start of GNSS week)", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("timeMcu", &gnss_timesync_t::timeMcu, DATA_TYPE_F64, "s", "Local MCU week seconds.", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("msgTimeMs", &gnss_timesync_t::msgTimeMs, DATA_TYPE_UINT32, "ms", "Local timestamp of TIM-TP message used to validate timepulse.");
    mapper.AddMember("plsTimeMs", &gnss_timesync_t::plsTimeMs, DATA_TYPE_UINT32, "ms", "Local timestamp of time sync pulse external interrupt used to validate timepulse.");
    mapper.AddMember("syncCount", &gnss_timesync_t::syncCount, DATA_TYPE_UINT8, "", "Counter for successful timesync events.");
    mapper.AddMember("badPulseAgeCount", &gnss_timesync_t::badPulseAgeCount, DATA_TYPE_UINT8, "", "Counter for failed timesync events.");
    mapper.AddMember("ppsInterruptReinitCount", &gnss_timesync_t::ppsInterruptReinitCount, DATA_TYPE_UINT8, "", "Counter for GNSS PPS interrupt re-initalization.");
    mapper.AddMember("plsCount", &gnss_timesync_t::plsCount, DATA_TYPE_UINT8, "", "Counter of GNSS PPS via GPIO, not interrupt.");
    mapper.AddMember("lastSyncTimeMs", &gnss_timesync_t::lastSyncTimeMs, DATA_TYPE_UINT32, "ms", "Local timestamp of last valid PPS sync.");
    mapper.AddMember("sinceLastSyncTimeMs", &gnss_timesync_t::sinceLastSyncTimeMs, DATA_TYPE_UINT32, "ms", "Time since last valid PPS sync.");
}

static void PopulateMapMagnetometer(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<magnetometer_t> mapper(data_set, did);
    mapper.AddMember("time", &magnetometer_t::time, DATA_TYPE_F64, "s", "Time since boot up", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray("mag", &magnetometer_t::mag, DATA_TYPE_F32, 3, {"uT"}, {"Magnetic field in microtesla"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
}

static void PopulateMapBarometer(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<barometer_t> mapper(data_set, did);
    mapper.AddMember("time", &barometer_t::time, DATA_TYPE_F64, "s", "Time since boot up", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("bar", &barometer_t::bar, DATA_TYPE_F32, "kPa", "Barometric pressure", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("mslBar", &barometer_t::mslBar, DATA_TYPE_F32, "m", "MSL altitude from barometric pressure sensor", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("barTemp", &barometer_t::barTemp, DATA_TYPE_F32, SYM_DEG_C, "Barometer temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("humidity", &barometer_t::humidity, DATA_TYPE_F32, "%rH", "Relative humidity, 0%-100%", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
}

static void PopulateMapPimu(data_set_t data_set[DID_COUNT], uint32_t did, string description)
{
    DataMapper<pimu_t> mapper(data_set, did);
    mapper.AddMember("time", &pimu_t::time, DATA_TYPE_F64, "s", "Local time since startup.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("dt", &pimu_t::dt, DATA_TYPE_F32, "s", "Integration period.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("status", &pimu_t::status, DATA_TYPE_UINT32, "", s_imuStatusDescription, DATA_FLAGS_DISPLAY_HEX).renderExtended = renderImuStatus;
    mapper.AddArray("theta", &pimu_t::theta, DATA_TYPE_F32, 3, {SYM_DEG}, {"IMU delta theta coning and sculling integrals in body/IMU frame.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4, C_RAD2DEG);
    mapper.AddArray("vel", &pimu_t::vel, DATA_TYPE_F32, 3, {"m/s"}, {"IMU delta velocity coning and sculling integrals in body/IMU frame.  " + description}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_5);
}

static void PopulateMapPimuMag(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<pimu_mag_t> mapper(data_set, did);
    mapper.AddMember2("imutime", offsetof(pimu_mag_t, pimu.time), DATA_TYPE_F64, "s", "Local time since startup.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray2("theta", offsetof(pimu_mag_t, pimu.theta), DATA_TYPE_F32, 3, {SYM_DEG}, {"IMU delta theta coning and sculling integrals in body/IMU frame."}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4, C_RAD2DEG);
    mapper.AddArray2("vel", offsetof(pimu_mag_t, pimu.vel), DATA_TYPE_F32, 3, {"m/s"}, {"IMU delta velocity coning and sculling integrals in body/IMU frame."}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_5);
    mapper.AddMember2("dt", offsetof(pimu_mag_t, pimu.dt), DATA_TYPE_F32, "s", "Integration period.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember2("imustatus", offsetof(pimu_mag_t, pimu.status), DATA_TYPE_UINT32, "", s_imuStatusDescription, DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember2("magtime", offsetof(pimu_mag_t, mag.time), DATA_TYPE_F64, "s", "Local time since startup.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray2("mag", offsetof(pimu_mag_t, mag.mag), DATA_TYPE_F32, 3, {""}, {"Normalized gauss"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
}

static void PopulateMapImuMag(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<imu_mag_t> mapper(data_set, did);
    mapper.AddMember2("imutime", offsetof(imu_mag_t, imu.time), DATA_TYPE_F64, "s", "Time since boot up", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray2("pqr", offsetof(imu_mag_t, imu.I.pqr), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"IMU Angular rate"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2, C_RAD2DEG);
    mapper.AddArray2("acc", offsetof(imu_mag_t, imu.I.acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"IMU Linear acceleration"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember2("imustatus", offsetof(imu_mag_t, imu.status), DATA_TYPE_UINT32, "", s_imuStatusDescription, DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember2("magtime", offsetof(imu_mag_t, mag.time), DATA_TYPE_F64, "s", "Local time since startup.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray2("mag", offsetof(imu_mag_t, mag.mag), DATA_TYPE_F32, 3, {""}, {"Normalized gauss"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
}

static void PopulateMapMagCal(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<mag_cal_t> mapper(data_set, did);
    mapper.AddMember("state", &mag_cal_t::state, DATA_TYPE_UINT32, "", "Mag recalibration state.  COMMANDS: 1=multi-axis, 2=single-axis, 101=abort, STATUS: 200=running, 201=done (see eMagCalState)");
    mapper.AddMember("progress", &mag_cal_t::progress, DATA_TYPE_F32, "%", "Mag recalibration progress indicator: 0-100 %", DATA_FLAGS_FIXED_DECIMAL_1);
    mapper.AddMember("declination", &mag_cal_t::declination, DATA_TYPE_F32, SYM_DEG, "Magnetic declination estimate", DATA_FLAGS_FIXED_DECIMAL_2, C_RAD2DEG);
}

static void PopulateMapMagCalCoverage(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<mag_cal_coverage_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", &mag_cal_coverage_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "GPS time of week", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("cellScheme", &mag_cal_coverage_t::cellScheme, DATA_TYPE_UINT8, "", "Cell layout: 0=128 equal-area cells (8 z bands x 16 longitude sectors)", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("lifecycle", &mag_cal_coverage_t::lifecycle, DATA_TYPE_UINT8, "", "Lifecycle: 0=not calibrated, 1=collecting, 2=fitting, 3=complete, 4=aborted, 5=not supported, 6=calibrated (idle)", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("mode", &mag_cal_coverage_t::mode, DATA_TYPE_UINT8, "", "Recalibration mode: 1=multi-axis, 2=single-axis", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("reason", &mag_cal_coverage_t::reason, DATA_TYPE_UINT8, "", "Why not advancing: 0=none, 1=rotation slow, 2=wrong axis, 3=field unsteady, 4=region full, 5=fit rejected, 6=norm check, 7=mode unsupported", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("quality", &mag_cal_coverage_t::quality, DATA_TYPE_UINT8, "", "Calibration quality: 0=none, 1=poor, 2=degraded, 3=good, 255=unknown", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("progressPct", &mag_cal_coverage_t::progressPct, DATA_TYPE_UINT8, "%", "Required coverage reached (0-100). 100 only once the calibration is applied", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("coveragePct", &mag_cal_coverage_t::coveragePct, DATA_TYPE_UINT8, "%", "Percent of all cells covered (informational)", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("flags", &mag_cal_coverage_t::flags, DATA_TYPE_UINT8, "", "0x1=coverage valid, 0x2=required valid, 0x4=auto recal, 0x8=field steady, 0x10=quality held (turning fast), 0x20=gravity valid", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("fitQuality", &mag_cal_coverage_t::fitQuality, DATA_TYPE_F32, "", "Calibration quality metric Tcal (lower is better)", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("sampleCount", &mag_cal_coverage_t::sampleCount, DATA_TYPE_UINT32, "", "Samples in the least-squares accumulator", DATA_FLAGS_READ_ONLY);
    mapper.AddArray("poseDir", &mag_cal_coverage_t::poseDir, DATA_TYPE_INT8, 3, {""}, {"Guidance pose: body-frame unit vector x127 of the part of the device that should point at the FLOOR"}, DATA_FLAGS_READ_ONLY);
    mapper.AddMember("guidePhase", &mag_cal_coverage_t::guidePhase, DATA_TYPE_UINT8, "", "Guidance phase: 0=none, 1=aim poseDir at the floor, 2=turn slowly about the vertical", DATA_FLAGS_READ_ONLY);
    mapper.AddArray("fieldDir", &mag_cal_coverage_t::fieldDir, DATA_TYPE_INT8, 3, {""}, {"Current field direction in the sensor frame (unit vector x127)"}, DATA_FLAGS_READ_ONLY);
    mapper.AddMember("fitStage", &mag_cal_coverage_t::fitStage, DATA_TYPE_UINT8, "", "Diagnostic: which check rejected the last fit: 1 few samples, 2 r2<=0, 3 no +eigenvalue, 4 bad eigenvector, 5 not ellipsoid, 6 not pos-def, 7 sphere failed, 8 norm tolerance, 9 single-axis", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("poseErrDeg", &mag_cal_coverage_t::poseErrDeg, DATA_TYPE_UINT8, SYM_DEG, "Angle between the floor and poseDir: how far still to tilt", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("ringPct", &mag_cal_coverage_t::ringPct, DATA_TYPE_UINT8, "%", "Share of this pose's ring already covered", DATA_FLAGS_READ_ONLY);
    mapper.AddArray("gravDir", &mag_cal_coverage_t::gravDir, DATA_TYPE_INT8, 3, {""}, {"Direction of the floor in the sensor frame (unit vector x127)"}, DATA_FLAGS_READ_ONLY);
    mapper.AddMember("inclSin", &mag_cal_coverage_t::inclSin, DATA_TYPE_INT8, "", "sin(inclination) x127: the firmware estimate of field . floor", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("qualityWhy", &mag_cal_coverage_t::qualityWhy, DATA_TYPE_UINT8, "", "Why the quality is not GOOD (eMagCalQualityWhy)", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("normErrPct", &mag_cal_coverage_t::normErrPct, DATA_TYPE_UINT8, "%", "Calibrated field magnitude error vs 1.0", DATA_FLAGS_READ_ONLY);
    mapper.AddArray("required", &mag_cal_coverage_t::required, DATA_TYPE_UINT8, MAG_CAL_CELL_COUNT / 8, {""}, {"Required-cell bit mask (1 bit per cell, LSB first)"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX);
    mapper.AddArray("cells", &mag_cal_coverage_t::cells, DATA_TYPE_UINT8, MAG_CAL_CELL_COUNT / 2, {""}, {"4-bit saturating sample count per cell (even cell = low nibble)"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX);
}

static void PopulateMapInfieldCal(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<infield_cal_t> mapper(data_set, did);
    mapper.AddMember("state", &infield_cal_t::state, DATA_TYPE_UINT32, "", "0=off, init[1=IMU, 2=gyro, 3=accel], init align INS[4, 5=+IMU, 6=+gyro, 7=+accel], 8=sample, 9=finish (see eInfieldCalState)");
    mapper.AddMember("status", &infield_cal_t::status, DATA_TYPE_UINT32, "", "Infield cal status (see eInfieldCalStatus)", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("sampleTimeMs", &infield_cal_t::sampleTimeMs, DATA_TYPE_UINT32, "ms", "Duration of IMU sample averaging. sampleTimeMs = 0 means \"imu\" member contains the IMU bias from flash.");

    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddArray2("imu" + std::to_string(i) + ".pqr", i*sizeof(imui_t) + offsetof(infield_cal_t, imu[0].pqr), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"Sampled angular rate.  IMU bias when state=INFIELD_CAL_STATE_SAVED_AND_FINISHED"}, DATA_FLAGS_FIXED_DECIMAL_3, C_RAD2DEG);
        mapper.AddArray2("imu" + std::to_string(i) + ".acc", i*sizeof(imui_t) + offsetof(infield_cal_t, imu[0].acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Sampled linear acceleration.  IMU bias when state=INFIELD_CAL_STATE_SAVED_AND_FINISHED"}, DATA_FLAGS_FIXED_DECIMAL_4);
    }

    for (int i=0; i<3; i++)
    {
        for (int d=0; d<MAX_IMU_DEVICES; d++)
        {
            mapper.AddArray2( "calData" + std::to_string(i) + ".down.dev[" + std::to_string(d) + "].acc", i*sizeof(infield_cal_vaxis_t) + d*sizeof(imu_acc_t) + offsetof(infield_cal_t, calData[0].down.dev[0].acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Linear acceleration"}, DATA_FLAGS_FIXED_DECIMAL_4);
        }
        mapper.AddMember2("calData" + std::to_string(i) + ".down.yaw", i*sizeof(infield_cal_vaxis_t) + offsetof(infield_cal_t, calData[0].down.yaw), DATA_TYPE_F32, SYM_DEG, "Yaw angle. >=999 means two samples have been averaged.", DATA_FLAGS_FIXED_DECIMAL_1, C_RAD2DEG);
        for (int d=0; d<MAX_IMU_DEVICES; d++)
        {
            mapper.AddArray2( "calData" + std::to_string(i) + ".up.dev[" + std::to_string(d) + "].acc", i*sizeof(infield_cal_vaxis_t) + d*sizeof(imu_acc_t) + offsetof(infield_cal_t, calData[0].up.dev[0].acc),   DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Linear acceleration"}, DATA_FLAGS_FIXED_DECIMAL_4);
        }
        mapper.AddMember2("calData" + std::to_string(i) + ".up.yaw", i*sizeof(infield_cal_vaxis_t) + offsetof(infield_cal_t, calData[0].up.yaw), DATA_TYPE_F32, SYM_DEG, "Yaw angle. >=999 means two samples have been averaged.", DATA_FLAGS_FIXED_DECIMAL_1, C_RAD2DEG);
    }
}

static void PopulateMapWheelEncoder(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<wheel_encoder_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeek", &wheel_encoder_t::timeOfWeek, DATA_TYPE_F64, "s", "Time of measurement wrt current week", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("status", &wheel_encoder_t::status, DATA_TYPE_UINT32, "", "", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("theta_l", &wheel_encoder_t::theta_l, DATA_TYPE_F32, SYM_DEG, "Left wheel angle", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3, C_RAD2DEG);
    mapper.AddMember("omega_l", &wheel_encoder_t::omega_l, DATA_TYPE_F32, SYM_DEG_PER_S, "Left wheel angular rate", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2, C_RAD2DEG);
    mapper.AddMember("theta_r", &wheel_encoder_t::theta_r, DATA_TYPE_F32, SYM_DEG, "Right wheel angle", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3, C_RAD2DEG);
    mapper.AddMember("omega_r", &wheel_encoder_t::omega_r, DATA_TYPE_F32, SYM_DEG_PER_S, "Right wheel angular rate", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2, C_RAD2DEG);
    mapper.AddMember("wrap_count_l", &wheel_encoder_t::wrap_count_l, DATA_TYPE_UINT32, "", "");
    mapper.AddMember("wrap_count_r", &wheel_encoder_t::wrap_count_r, DATA_TYPE_UINT32, "", "");
    mapper.AddMember("var_wheel_omega", &wheel_encoder_t::var_wheel_omega, DATA_TYPE_F32, "rad^2/s^2", "Wheel encoder velocity noise variance");
    mapper.AddMember("var_wheel_theta", &wheel_encoder_t::var_wheel_theta, DATA_TYPE_F32, "rad^2",     "Wheel encoder angle noise variance");
}

static void PopulateMapGroundVehicle(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<ground_vehicle_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", &ground_vehicle_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning, GMT", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("status", &ground_vehicle_t::status, DATA_TYPE_UINT32, "", "", DATA_FLAGS_DISPLAY_HEX | DATA_FLAGS_READ_ONLY);
    mapper.AddMember("mode", &ground_vehicle_t::mode, DATA_TYPE_UINT32, "", "1=learning; Commands[2=start, 3=resume, 4=clear&start, 5=stop&save, 6=cancel]");
    mapper.AddMember2("wheelConfig.bits", offsetof(ground_vehicle_t, wheelConfig.bits), DATA_TYPE_UINT32, "", "", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddArray2("wheelConfig.transform.e_b2w", offsetof(ground_vehicle_t, wheelConfig.transform.e_b2w), DATA_TYPE_F32, 3, { "rad" }, { "Euler angle rotation from imu (body) to wheel frame (center of non-steering axle)" }, DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray2("wheelConfig.transform.e_b2w_sigma", offsetof(ground_vehicle_t, wheelConfig.transform.e_b2w_sigma), DATA_TYPE_F32, 3, { "rad" }, { "Standard deviation of Euler angles describing rotation from imu (body) to wheel frame (center of non-steering axle)" }, DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray2("wheelConfig.transform.t_b2w", offsetof(ground_vehicle_t, wheelConfig.transform.t_b2w), DATA_TYPE_F32, 3, { "m" }, { "Translation from imu (body) to wheel frame origin (center of non-steering axle), expressed in imu (body) frame" }, DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray2("wheelConfig.transform.t_b2w_sigma", offsetof(ground_vehicle_t, wheelConfig.transform.t_b2w_sigma), DATA_TYPE_F32, 3, { "m" }, { "Standard deviation of translation from imu (body) to wheel frame origin (center of non-steering axle), expressed in imu (body) frame" }, DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember2("wheelConfig.track_width", offsetof(ground_vehicle_t, wheelConfig.track_width), DATA_TYPE_F32, "m", "Distance between left and right wheels");
    mapper.AddMember2("wheelConfig.radius", offsetof(ground_vehicle_t, wheelConfig.radius), DATA_TYPE_F32, "m", "Wheel radius");
}

static void PopulateMapExtAidingPos(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<ext_aiding_pos_t> mapper(data_set, did);
    mapper.AddMember("timeMs", &ext_aiding_pos_t::timeMs, DATA_TYPE_UINT32, "ms", "When the measurement was taken: GNSS time of week, or its age when the IMX receives it, per the status time bits (see eExtAidingStatus)");
    mapper.AddMember("status", &ext_aiding_pos_t::status, DATA_TYPE_UINT32, "", "Frame of measurement: 1=ECEF, 2=NED. Time bits 0x300: 0=GNSS time of week, 0x100=latency (see eExtAidingStatus)", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddArray("pos", &ext_aiding_pos_t::pos, DATA_TYPE_F64, 3, {"m"}, {"Position {x,y,z}, in the frame given by status (ECEF expected)"}, DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray("offset", &ext_aiding_pos_t::offset, DATA_TYPE_F32, 3, {"m"}, {"Point of measurement relative to IMU origin, in IMU (body) frame {x,y,z}"}, DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray("var", &ext_aiding_pos_t::var, DATA_TYPE_F32, 3, {"m^2"}, {"Observation variance per axis, in NED.  Must be non-zero or the observation is discarded"}, DATA_FLAGS_FIXED_DECIMAL_4);
}

static void PopulateMapExtAidingVel(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<ext_aiding_vel_t> mapper(data_set, did);
    mapper.AddMember("timeMs", &ext_aiding_vel_t::timeMs, DATA_TYPE_UINT32, "ms", "When the measurement was taken: GNSS time of week, or its age when the IMX receives it, per the status time bits (see eExtAidingStatus)");
    mapper.AddMember("status", &ext_aiding_vel_t::status, DATA_TYPE_UINT32, "", "Frame of measurement: 1=ECEF, 2=NED, 3=Body. Time bits 0x300: 0=GNSS time of week, 0x100=latency (see eExtAidingStatus)", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddArray("vel", &ext_aiding_vel_t::vel, DATA_TYPE_F32, 3, {SYM_M_PER_S}, {"Velocity {vx,vy,vz}, in the frame given by status (ECEF expected)"}, DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddArray("offset", &ext_aiding_vel_t::offset, DATA_TYPE_F32, 3, {"m"}, {"Point of measurement relative to IMU origin, in IMU (body) frame {x,y,z}"}, DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray("var", &ext_aiding_vel_t::var, DATA_TYPE_F32, 3, {"m^2/s^2"}, {"Observation variance per axis, in NED.  Must be non-zero or the observation is discarded"}, DATA_FLAGS_FIXED_DECIMAL_4);
}

static void PopulateMapExtAidingSpeed(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<ext_aiding_speed_t> mapper(data_set, did);
    mapper.AddMember("timeMs", &ext_aiding_speed_t::timeMs, DATA_TYPE_UINT32, "ms", "When the measurement was taken: GNSS time of week, or its age when the IMX receives it, per the status time bits (see eExtAidingStatus)");
    mapper.AddMember("status", &ext_aiding_speed_t::status, DATA_TYPE_UINT32, "", "Speed type: 1=3D magnitude, 2=horizontal magnitude (see eExtAidingSpeedType). Time bits 0x300: 0=GNSS time of week, 0x100=latency (see eExtAidingStatus)", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("speed", &ext_aiding_speed_t::speed, DATA_TYPE_F32, SYM_M_PER_S, "Speed magnitude", DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("var", &ext_aiding_speed_t::var, DATA_TYPE_F32, "m^2/s^2", "Observation variance.  Must be non-zero or the observation is discarded", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray("offset", &ext_aiding_speed_t::offset, DATA_TYPE_F32, 3, {"m"}, {"Point of measurement relative to IMU origin, in IMU (body) frame {x,y,z}"}, DATA_FLAGS_FIXED_DECIMAL_3);
}

static void PopulateMapExtAidingDirSpeed(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<ext_aiding_dir_speed_t> mapper(data_set, did);
    mapper.AddMember("timeMs", &ext_aiding_dir_speed_t::timeMs, DATA_TYPE_UINT32, "ms", "When the measurement was taken: GNSS time of week, or its age when the IMX receives it, per the status time bits (see eExtAidingStatus)");
    mapper.AddMember("status", &ext_aiding_dir_speed_t::status, DATA_TYPE_UINT32, "", "Time bits 0x300: 0=GNSS time of week, 0x100=latency (see eExtAidingStatus). Other bits reserved", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("speed", &ext_aiding_dir_speed_t::speed, DATA_TYPE_F32, SYM_M_PER_S, "Speed along `direction`", DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("var", &ext_aiding_dir_speed_t::var, DATA_TYPE_F32, "m^2/s^2", "Observation variance.  Must be non-zero or the observation is discarded", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray("offset", &ext_aiding_dir_speed_t::offset, DATA_TYPE_F32, 3, {"m"}, {"Point of measurement relative to IMU origin, in IMU (body) frame {x,y,z}"}, DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray("direction", &ext_aiding_dir_speed_t::direction, DATA_TYPE_F32, 3, {""}, {"Unit vector, in IMU (body) frame, along which `speed` is measured"}, DATA_FLAGS_FIXED_DECIMAL_3);
}

static void PopulateMapExtAidingHeading(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<ext_aiding_heading_t> mapper(data_set, did);
    mapper.AddMember("timeMs", &ext_aiding_heading_t::timeMs, DATA_TYPE_UINT32, "ms", "When the measurement was taken: GNSS time of week, or its age when the IMX receives it, per the status time bits (see eExtAidingStatus)");
    mapper.AddMember("status", &ext_aiding_heading_t::status, DATA_TYPE_UINT32, "", "Heading type: 1=true, 2=magnetic, 3=course over ground (see eExtAidingHeadingType). Time bits 0x300: 0=GNSS time of week, 0x100=latency (see eExtAidingStatus)", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("heading", &ext_aiding_heading_t::heading, DATA_TYPE_F32, SYM_DEG, "Heading, 0=north, positive clockwise", DATA_FLAGS_FIXED_DECIMAL_2, C_RAD2DEG);
    mapper.AddMember("var", &ext_aiding_heading_t::var, DATA_TYPE_F32, "rad^2", "Observation variance.  Must be non-zero or the observation is discarded", DATA_FLAGS_FIXED_DECIMAL_4);
}

static void PopulateMapExtAidingAttitude(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<ext_aiding_attitude_t> mapper(data_set, did);
    mapper.AddMember("timeMs", &ext_aiding_attitude_t::timeMs, DATA_TYPE_UINT32, "ms", "When the measurement was taken: GNSS time of week, or its age when the IMX receives it, per the status time bits (see eExtAidingStatus)");
    mapper.AddMember("status", &ext_aiding_attitude_t::status, DATA_TYPE_UINT32, "", "Attitude representation: 1=euler, 2=quaternion (see eExtAidingAttitudeType). Time bits 0x300: 0=GNSS time of week, 0x100=latency (see eExtAidingStatus)", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddArray("att", &ext_aiding_attitude_t::att, DATA_TYPE_F32, 4, {""}, {"Attitude, interpreted per `status`: euler {roll,pitch,yaw,-} or quaternion {w,x,y,z}"}, DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray("var", &ext_aiding_attitude_t::var, DATA_TYPE_F32, 9, {"rad^2"}, {"3x3 row-major attitude-error covariance, in the roll/pitch/yaw tangent space.  Must have a non-zero diagonal or the observation is discarded"}, DATA_FLAGS_FIXED_DECIMAL_4);
}


static void PopulateMapSystemCommand(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<system_command_t> mapper(data_set, did);
    mapper.AddMember("command", &system_command_t::command, DATA_TYPE_INT32, "", "99=software reset, 5=zero sensors");
    mapper.AddMember("invCommand", &system_command_t::invCommand, DATA_TYPE_INT32, "", "Bitwise inverse of command ((-command) - 1) required to process command.");
}

static void PopulateMapNvmFlashCfg(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<nvm_flash_cfg_t> mapper(data_set, did);
    // Descriptions, units and display flags of the members the CBOR registry holds come from applyRegistryMetadata().
    mapper.AddMember("startupImuOdr", &nvm_flash_cfg_t::startupImuOdr, DATA_TYPE_UINT32);
    mapper.AddMember("startupNavDtMs", &nvm_flash_cfg_t::startupNavDtMs, DATA_TYPE_UINT32);
    mapper.AddMember("startupGnssDtMs", &nvm_flash_cfg_t::startupGnssDtMs, DATA_TYPE_UINT32);
    mapper.AddMember("ser0BaudRate", &nvm_flash_cfg_t::ser0BaudRate, DATA_TYPE_UINT32);
    mapper.AddMember("ser1BaudRate", &nvm_flash_cfg_t::ser1BaudRate, DATA_TYPE_UINT32);
    mapper.AddMember("ser2BaudRate", &nvm_flash_cfg_t::ser2BaudRate, DATA_TYPE_UINT32);
    mapper.AddVec3Rpy("insRotation", offsetof(nvm_flash_cfg_t, insRotation), DATA_TYPE_F32);
    mapper.AddVec3Xyz("insOffset", offsetof(nvm_flash_cfg_t, insOffset), DATA_TYPE_F32);
    mapper.AddVec3Xyz("gnss1AntOffset", offsetof(nvm_flash_cfg_t, gnss1AntOffset), DATA_TYPE_F32);
    mapper.AddVec3Xyz("gnss2AntOffset", offsetof(nvm_flash_cfg_t, gnss2AntOffset), DATA_TYPE_F32);

    mapper.AddMember("gnssTimeSyncPeriodMs", &nvm_flash_cfg_t::gnssTimeSyncPeriodMs, DATA_TYPE_UINT32);
    mapper.AddMember("gnssTimeUserDelay", &nvm_flash_cfg_t::gnssTimeUserDelay, DATA_TYPE_F32);
    mapper.AddMember("gnssMinimumElevation", &nvm_flash_cfg_t::gnssMinimumElevation, DATA_TYPE_F32);
    mapper.AddMember("gnssSatSigConst", &nvm_flash_cfg_t::gnssSatSigConst, DATA_TYPE_UINT16).renderExtended = renderGnssSatSigConst;

    mapper.AddMember("dynamicModel", &nvm_flash_cfg_t::dynamicModel, DATA_TYPE_UINT8).renderExtended = renderDynamicModel;
    mapper.AddMember("sysCfgBits", &nvm_flash_cfg_t::sysCfgBits, DATA_TYPE_UINT32).renderExtended = renderImxSysCfgBits;
    mapper.AddMember("RTKCfgBits", &nvm_flash_cfg_t::RTKCfgBits, DATA_TYPE_UINT32).renderExtended = renderRTKCfgBits;
    mapper.AddMember("ioConfig", &nvm_flash_cfg_t::ioConfig, DATA_TYPE_UINT32).renderExtended = renderIoConfig;
    mapper.AddMember("ioConfig2", &nvm_flash_cfg_t::ioConfig2, DATA_TYPE_UINT8).renderExtended = renderIoConfig2;
    mapper.AddMember("platformConfig", &nvm_flash_cfg_t::platformConfig, DATA_TYPE_UINT32);
    mapper.AddMember("sensorConfig", &nvm_flash_cfg_t::sensorConfig, DATA_TYPE_UINT32).renderExtended = renderSensorConfig;

    mapper.AddLlaDegM("refLla", offsetof(nvm_flash_cfg_t, refLla));
    mapper.AddLlaDegM("lastLla", offsetof(nvm_flash_cfg_t, lastLla));
    mapper.AddMember("lastLlaTimeOfWeekMs", &nvm_flash_cfg_t::lastLlaTimeOfWeekMs, DATA_TYPE_UINT32);
    mapper.AddMember("lastLlaWeek", &nvm_flash_cfg_t::lastLlaWeek, DATA_TYPE_UINT32);
    mapper.AddMember("lastLlaUpdateDistance", &nvm_flash_cfg_t::lastLlaUpdateDistance, DATA_TYPE_F32);
    mapper.AddMember("magDeclination", &nvm_flash_cfg_t::magDeclination, DATA_TYPE_F32);
    mapper.AddMember("magInterferenceThreshold", &nvm_flash_cfg_t::magInterferenceThreshold, DATA_TYPE_F32);
    mapper.AddMember("magCalibrationQualityThreshold", &nvm_flash_cfg_t::magCalibrationQualityThreshold, DATA_TYPE_F32);
    mapper.AddArray("zeroVelRotation", &nvm_flash_cfg_t::zeroVelRotation, DATA_TYPE_F32, 3);
    mapper.AddArray("zeroVelOffset", &nvm_flash_cfg_t::zeroVelOffset, DATA_TYPE_F32, 3);
    mapper.AddMember2("wheelConfig.bits", offsetof(nvm_flash_cfg_t, wheelConfig.bits), DATA_TYPE_UINT32);
    mapper.AddArray2("wheelConfig.transform.e_b2w", offsetof(nvm_flash_cfg_t, wheelConfig.transform.e_b2w), DATA_TYPE_F32, 3);
    mapper.AddArray2("wheelConfig.transform.e_b2w_sigma", offsetof(nvm_flash_cfg_t, wheelConfig.transform.e_b2w_sigma), DATA_TYPE_F32, 3);
    mapper.AddArray2("wheelConfig.transform.t_b2w", offsetof(nvm_flash_cfg_t, wheelConfig.transform.t_b2w), DATA_TYPE_F32, 3);
    mapper.AddArray2("wheelConfig.transform.t_b2w_sigma", offsetof(nvm_flash_cfg_t, wheelConfig.transform.t_b2w_sigma), DATA_TYPE_F32, 3);
    mapper.AddMember2("wheelConfig.track_width", offsetof(nvm_flash_cfg_t, wheelConfig.track_width), DATA_TYPE_F32);
    mapper.AddMember2("wheelConfig.radius", offsetof(nvm_flash_cfg_t, wheelConfig.radius), DATA_TYPE_F32);
    mapper.AddMember("debug", &nvm_flash_cfg_t::debug, DATA_TYPE_UINT8);
    mapper.AddMember("gnssCn0Minimum", &nvm_flash_cfg_t::gnssCn0Minimum, DATA_TYPE_UINT8);
    mapper.AddMember("gnssRtkCn0DynMinOffset", &nvm_flash_cfg_t::gnssRtkCn0DynMinOffset, DATA_TYPE_UINT8);
    mapper.AddMember("imuRejectThreshGyroLow", &nvm_flash_cfg_t::imuRejectThreshGyroLow, DATA_TYPE_UINT8);
    mapper.AddMember("imuRejectThreshGyroHigh", &nvm_flash_cfg_t::imuRejectThreshGyroHigh, DATA_TYPE_UINT8);
    mapper.AddMember("imuShockDetectLatencyMs", &nvm_flash_cfg_t::imuShockDetectLatencyMs, DATA_TYPE_UINT8);
    mapper.AddMember("imuShockRejectLatchMs", &nvm_flash_cfg_t::imuShockRejectLatchMs, DATA_TYPE_UINT8);
    mapper.AddMember("imuShockOptions", &nvm_flash_cfg_t::imuShockOptions, DATA_TYPE_UINT8);
    mapper.AddMember("imuShockDeltaAccHighThreshold", &nvm_flash_cfg_t::imuShockDeltaAccHighThreshold, DATA_TYPE_UINT8);
    mapper.AddMember("imuShockDeltaAccLowThreshold", &nvm_flash_cfg_t::imuShockDeltaAccLowThreshold, DATA_TYPE_UINT8);
    mapper.AddMember("imuShockDeltaGyroHighThreshold", &nvm_flash_cfg_t::imuShockDeltaGyroHighThreshold, DATA_TYPE_UINT8);
    mapper.AddMember("imuShockDeltaGyroLowThreshold", &nvm_flash_cfg_t::imuShockDeltaGyroLowThreshold, DATA_TYPE_UINT8);
    mapper.AddMember("deadReckoningTimeout", &nvm_flash_cfg_t::deadReckoningTimeout, DATA_TYPE_UINT8);
    mapper.AddMember("reserved1", &nvm_flash_cfg_t::reserved1, DATA_TYPE_UINT8, "", "", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("reserved2", &nvm_flash_cfg_t::reserved2, DATA_TYPE_UINT16, "", "", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("sensorConfig2", &nvm_flash_cfg_t::sensorConfig2, DATA_TYPE_UINT32).renderExtended = renderSensorConfig2;
    mapper.AddMember("reserved4", &nvm_flash_cfg_t::reserved4, DATA_TYPE_UINT32, "", "", DATA_FLAGS_READ_ONLY);

    // Keep at end
    mapper.AddMember("size", &nvm_flash_cfg_t::size, DATA_TYPE_UINT32, "", "Flash group size. Set to 1 to reset this flash group.");
    mapper.AddMember("checksum", &nvm_flash_cfg_t::checksum, DATA_TYPE_UINT32, "", "Flash checksum");
    mapper.AddMember("key", &nvm_flash_cfg_t::key, DATA_TYPE_UINT32, "", "Flash key");
}

/**
 * Maps DID_EVENT for SDK
*/
static void PopulateMapISEvent(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<did_event_t> mapper(data_set, did);
    mapper.AddMember("Time stamp of message (System Up seconds)", &did_event_t::time, DATA_TYPE_F64, "sec", "", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_1);
    mapper.AddMember("Senders serial number", &did_event_t::senderSN, DATA_TYPE_UINT32, "", "");
    mapper.AddMember("Sender hardware type", &did_event_t::senderHdwId, DATA_TYPE_UINT16, "", "Hardware: 0=Host, 1=uINS, 2=EVB, 3=IMX, 4=GPX (see eIsHardwareType)");
    mapper.AddMember("Message ID", &did_event_t::msgTypeID, DATA_TYPE_UINT16, "", "(see eEventMsgTypeID)");
    mapper.AddMember("Priority", &did_event_t::priority, DATA_TYPE_UINT8, "", "see eEventPriority");
    mapper.AddMember("Length", &did_event_t::length, DATA_TYPE_UINT16, "bytes", "");
    mapper.AddMember("data", &did_event_t::data, DATA_TYPE_STRING, "", "", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("Reserved 8 bit", &did_event_t::res8, DATA_TYPE_UINT8, "", "");
}

static void PopulateMapGpxFlashCfg(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gpx_flash_cfg_t> mapper(data_set, did);
    // Descriptions, units and display flags of the members the CBOR registry holds come from applyRegistryMetadata().
    mapper.AddMember("ser0BaudRate", &gpx_flash_cfg_t::ser0BaudRate, DATA_TYPE_UINT32);
    mapper.AddMember("ser1BaudRate", &gpx_flash_cfg_t::ser1BaudRate, DATA_TYPE_UINT32);
    mapper.AddMember("ser2BaudRate", &gpx_flash_cfg_t::ser2BaudRate, DATA_TYPE_UINT32);
    mapper.AddMember("startupGnssDtMs", &gpx_flash_cfg_t::startupGnssDtMs, DATA_TYPE_UINT32);
    mapper.AddArray("gnss1AntOffset", &gpx_flash_cfg_t::gnss1AntOffset, DATA_TYPE_F32, 3);
    mapper.AddArray("gnss2AntOffset", &gpx_flash_cfg_t::gnss2AntOffset, DATA_TYPE_F32, 3);
    mapper.AddMember("gnssSatSigConst", &gpx_flash_cfg_t::gnssSatSigConst, DATA_TYPE_UINT16).renderExtended = renderGnssSatSigConst;
    mapper.AddMember("dynamicModel", &gpx_flash_cfg_t::dynamicModel, DATA_TYPE_UINT8).renderExtended = renderDynamicModel;
    mapper.AddMember("debug", &gpx_flash_cfg_t::debug, DATA_TYPE_UINT8);
    mapper.AddMember("gnssTimeSyncPeriodMs", &gpx_flash_cfg_t::gnssTimeSyncPeriodMs, DATA_TYPE_UINT32);
    mapper.AddMember("gnssTimeUserDelay", &gpx_flash_cfg_t::gnssTimeUserDelay, DATA_TYPE_F32);
    mapper.AddMember("gnssMinimumElevation", &gpx_flash_cfg_t::gnssMinimumElevation, DATA_TYPE_F32);
    mapper.AddMember("RTKCfgBits", &gpx_flash_cfg_t::RTKCfgBits, DATA_TYPE_UINT32).renderExtended = renderRTKCfgBits;
    mapper.AddMember("gnssCn0Minimum", &gpx_flash_cfg_t::gnssCn0Minimum, DATA_TYPE_UINT8);
    mapper.AddMember("gnssRtkCn0DynMinOffset", &gpx_flash_cfg_t::gnssRtkCn0DynMinOffset, DATA_TYPE_UINT8);
    mapper.AddArray("reserved1", &gpx_flash_cfg_t::reserved1, DATA_TYPE_UINT8, 2);
    mapper.AddMember("sysCfgBits", &gpx_flash_cfg_t::sysCfgBits, DATA_TYPE_UINT32).renderExtended = renderGpxSysCfgBits;
    mapper.AddMember("reserved2", &gpx_flash_cfg_t::reserved2, DATA_TYPE_UINT32);
    mapper.AddLlaDegM("refLla", offsetof(gpx_flash_cfg_t, refLla));

    // Keep at end
    mapper.AddMember("size", &gpx_flash_cfg_t::size, DATA_TYPE_UINT32, "", "Flash group size. Set to 1 to reset this flash group.");
    mapper.AddMember("checksum", &gpx_flash_cfg_t::checksum, DATA_TYPE_UINT32, "", "Flash checksum");
    mapper.AddMember("key", &gpx_flash_cfg_t::key, DATA_TYPE_UINT32, "", "Flash key");
}

static void PopulateMapGpxStatus(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gpx_status_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", &gpx_status_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("status",       &gpx_status_t::status,       DATA_TYPE_UINT32, "", "General status flags (see eGpxStatus)", DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGpxStatus_status;;
    mapper.AddMember("hdwStatus",    &gpx_status_t::hdwStatus,    DATA_TYPE_UINT32, "", "Hardware status flags (see eGPXHdwStatusFlags)", DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGpxStatus_hdwStatus;
    mapper.AddMember("grmcBitsSer0", &gpx_status_t::grmcBitsSer0, DATA_TYPE_UINT64, "", "GPX RMC bit Serial 0", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGpxGrmcBits;
    mapper.AddMember("grmcBitsSer1", &gpx_status_t::grmcBitsSer1, DATA_TYPE_UINT64, "", "GPX RMC bit Serial 1", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGpxGrmcBits;
    mapper.AddMember("grmcBitsSer2", &gpx_status_t::grmcBitsSer2, DATA_TYPE_UINT64, "", "GPX RMC bit Serial 2", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGpxGrmcBits;
    mapper.AddMember("grmcBitsUSB",  &gpx_status_t::grmcBitsUSB,  DATA_TYPE_UINT64, "", "GPX RMC bit USB.",     DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGpxGrmcBits;
 
    mapper.AddMember("grmcNMEABitsSer0", &gpx_status_t::grmcNMEABitsSer0, DATA_TYPE_UINT64, "", "GPX RMC NMEA bit Serial 0", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGpxGrmcNmeaBits;
    mapper.AddMember("grmcNMEABitsSer1", &gpx_status_t::grmcNMEABitsSer1, DATA_TYPE_UINT64, "", "GPX RMC NMEA bit Serial 1", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGpxGrmcNmeaBits;
    mapper.AddMember("grmcNMEABitsSer2", &gpx_status_t::grmcNMEABitsSer2, DATA_TYPE_UINT64, "", "GPX RMC NMEA bit Serial 2", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGpxGrmcNmeaBits;
    mapper.AddMember("grmcNMEABitsUSB",  &gpx_status_t::grmcNMEABitsUSB,  DATA_TYPE_UINT64, "", "GPX RMC NMEA bit USB.",     DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderGpxGrmcNmeaBits;
 
    mapper.AddMember("mcuTemp", &gpx_status_t::mcuTemp, DATA_TYPE_F32, SYM_DEG_C, "MCU temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_1);
    mapper.AddMember("navOutputPeriodMs", &gpx_status_t::navOutputPeriodMs, DATA_TYPE_UINT32, "ms", "Nav output period (ms)", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("flashCfgChecksum", &gpx_status_t::flashCfgChecksum, DATA_TYPE_UINT32, "", "Flash config validation", DATA_FLAGS_READ_ONLY);
 
    // SN-8491 (Kyle, 2026-08-13): this description previously read "Rover [0x1=G1, 0x2=G2],
    // 0x8=GCompass, BaseOutG1 [0x10=UbxS0, 0x20=UbxS1, 0x40=RtcmS0, 0x80=RtcmS1], BaseOutG2
    // [0x100=UbxS0, 0x200=UbxS1, 0x400=RtcmS0, 0x800=RtcmS1], 0x1000=MovingBasePos,
    // 0x4000=SameHdwRvrBase" -- a bit layout inconsistent with eRTKConfigBits (e.g. its 0x40 read
    // as an RTCM output, not GNSS1_UBLOX_SER2) and backed by no dedicated enum anywhere. Per
    // Kyle's confirmation, rtkMode's actual bits are eRTKConfigBits' (matching its own data_sets.h
    // doc comment); replaced with an accurate description and wired to the same renderExtended
    // (renderRtkMode) used for RTKCfgBits.
    mapper.AddMember("rtkMode", &gpx_status_t::rtkMode, DATA_TYPE_UINT32, "", "RTK mode bits (see eRTKConfigBits)", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX).renderExtended = renderRtkMode;
    for (int i=0; i<GNSS_RECEIVER_COUNT; i++)
    {
        mapper.AddMember2("gnssStatus" + std::to_string(i) + ".initState",      i*sizeof(gpx_gnss_status_t) + offsetof(gpx_status_t, gnssStatus[0].initState),      DATA_TYPE_UINT8, "", "GNSS init status (see InitSteps)").renderExtended = renderGpxStatus_gnssInitState;
        mapper.AddMember2("gnssStatus" + std::to_string(i) + ".runState",       i*sizeof(gpx_gnss_status_t) + offsetof(gpx_status_t, gnssStatus[0].runState),       DATA_TYPE_UINT8, "", "GNSS run status (see eGPXGnssRunState)").renderExtended = renderGpxStatus_gnssRunState;
        mapper.AddMember2("gnssStatus" + std::to_string(i) + ".fwUpdateState",  i*sizeof(gpx_gnss_status_t) + offsetof(gpx_status_t, gnssStatus[0].fwUpdateState),  DATA_TYPE_UINT8, "", "GNSS FW update status (see FirmwareUpdateState)").renderExtended = renderGpxStatus_gnssFwUpdateState;
        mapper.AddMember2("gnssStatus" + std::to_string(i) + ".lastRstCause", i*sizeof(gpx_gnss_status_t) + offsetof(gpx_status_t, gnssStatus[0].lastRstCause), DATA_TYPE_UINT8, "", "GNSS last reset cause (see eGnssResetCause)").renderExtended = renderGpxStatus_gnssLastResetCause;
    }
    mapper.AddMember("gpxSourcePort", &gpx_status_t::gpxSourcePort, DATA_TYPE_UINT8, "", "Port", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("upTime", &gpx_status_t::upTime, DATA_TYPE_F64, "s", "Local time since startup.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_1);
}

static void PopulateMapSurveyIn(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<survey_in_t> mapper(data_set, did);
    string str = "[status: " + to_string(SURVEY_IN_STATE_OFF) + "=off, " + to_string(SURVEY_IN_STATE_RUNNING_3D) + "-" + to_string(SURVEY_IN_STATE_RUNNING_FIX) + "=running, " + 
        to_string(SURVEY_IN_STATE_DONE) + "=done], [cmd: " + to_string(SURVEY_IN_STATE_CANCEL) + "=cancel, start: " + to_string(SURVEY_IN_STATE_START_3D) + "=3D," + 
        to_string(SURVEY_IN_STATE_START_FLOAT) + "=float," + to_string(SURVEY_IN_STATE_START_FIX) + "=fix]";
    mapper.AddMember("state", &survey_in_t::state, DATA_TYPE_UINT32, "", str);
    mapper.AddMember("maxDurationSec", &survey_in_t::maxDurationSec, DATA_TYPE_UINT32, "s", "Maximum time survey will run if minAccuracy is not achieved.");
    mapper.AddMember("minAccuracy", &survey_in_t::minAccuracy, DATA_TYPE_F32, "m", "Required horizontal accuracy for survey to complete before maxDuration.", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("elapsedTimeSec", &survey_in_t::elapsedTimeSec, DATA_TYPE_UINT32, "s", "Elapsed time of the survey.");
    mapper.AddMember("currentAccuracy", &survey_in_t::hAccuracy, DATA_TYPE_F32, "m", "Approximate horizontal accuracy of the survey.", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddLlaDegM("lla", offsetof(survey_in_t, lla), "Surveyed", "ellipsoid altitude", DATA_FLAGS_READ_ONLY);
}

static void PopulateMapEvbStatus(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<evb_status_t> mapper(data_set, did);
    mapper.AddMember("week", &evb_status_t::week, DATA_TYPE_UINT32, "week", "Weeks since Jan 6, 1980", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("timeOfWeekMs", &evb_status_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning", DATA_FLAGS_READ_ONLY);
    mapper.AddArray("firmwareVer", &evb_status_t::firmwareVer, DATA_TYPE_UINT8, 4, {""}, {"Firmware version"}, DATA_FLAGS_READ_ONLY);
    mapper.AddMember("evbStatus", &evb_status_t::evbStatus, DATA_TYPE_UINT32, "", "EVB status bits", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("loggerMode", &evb_status_t::loggerMode, DATA_TYPE_UINT32, "", std::to_string(EVB2_LOG_CMD_START) + "=start, " + std::to_string(EVB2_LOG_CMD_STOP) + "=stop");
    mapper.AddMember("loggerElapsedTimeMs", &evb_status_t::loggerElapsedTimeMs, DATA_TYPE_UINT32, "ms", "Elapsed time of the current data log.");
    mapper.AddMember("wifiIpAddr", &evb_status_t::wifiIpAddr, DATA_TYPE_UINT32, "", "WiFi IP address", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("sysCommand", &evb_status_t::sysCommand, DATA_TYPE_UINT32, "", "99=software reset, 1122334455=unlock, 1357924681=chip erase");
    mapper.AddMember("towOffset", &evb_status_t::towOffset, DATA_TYPE_F64, "sec", "Time sync offset from local clock", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_5);
}

static void PopulateMapEvbFlashCfg(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<evb_flash_cfg_t> mapper(data_set, did);
    string str = to_string(EVB2_CB_PRESET_RS232) + "=Wireless Off, " 
        + to_string(EVB2_CB_PRESET_RS232_XBEE) + "=XBee On, " 
        + to_string(EVB2_CB_PRESET_RS422_WIFI) + "=WiFi On & RS422, " 
        + to_string(EVB2_CB_PRESET_USB_HUB_RS232) + "=USB hub, " 
        + to_string(EVB2_CB_PRESET_USB_HUB_RS422) + "=USB hub w/ RS422";
    mapper.AddMember("cbPreset", &evb_flash_cfg_t::cbPreset, DATA_TYPE_UINT8, "", str);
    mapper.AddArray("reserved1", &evb_flash_cfg_t::reserved1, DATA_TYPE_UINT8, 3);
    mapper.AddArray("cbf", &evb_flash_cfg_t::cbf, DATA_TYPE_UINT32, EVB2_PORT_COUNT, {""}, {"Communications bridge forwarding"}, DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("cbOptions", &evb_flash_cfg_t::cbOptions, DATA_TYPE_UINT32, "", "Communications bridge options (see eEvb2ComBridgeOptions)", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("uinsComPort", &evb_flash_cfg_t::uinsComPort, DATA_TYPE_UINT8, "", "EVB port for uINS communications and SD card logging. 0=uINS0 (default), 1=uINS1, SP330=5, 6=GPIO_H8 (use eEvb2CommPorts)");
    mapper.AddMember("uinsAuxPort", &evb_flash_cfg_t::uinsAuxPort, DATA_TYPE_UINT8, "", "EVB port for uINS aux com and RTK corrections. 0=uINS0, 1=uINS1 (default), 5=SP330, 6=GPIO_H8 (use eEvb2CommPorts)");
    mapper.AddMember("portOptions", &evb_flash_cfg_t::portOptions, DATA_TYPE_UINT32, "", "EVB port options:  0x1=radio RTK filter ", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("bits", &evb_flash_cfg_t::bits, DATA_TYPE_UINT32, "", "Configuration bits (see eEvb2ConfigBits). 0x10=stream PPD on log button", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("radioPID", &evb_flash_cfg_t::radioPID, DATA_TYPE_UINT32, "", "Radio Preamble ID in hexadecimal. 0x0 to 0x9", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("radioNID", &evb_flash_cfg_t::radioNID, DATA_TYPE_UINT32, "", "Radio Network ID in hexadecimal. 0x0 to 0x7FFF", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("radioPowerLevel", &evb_flash_cfg_t::radioPowerLevel, DATA_TYPE_UINT32, "", "Radio transmitter output power level. (XBee PRO SX 0=20dBm, 1=27dBm, 2=30dBm)");

    for (int i=0; i<NUM_WIFI_PRESETS; i++)
    {
        mapper.AddMember2("wifi[0].ssid", i*sizeof(evb_wifi_t) + offsetof(evb_flash_cfg_t, wifi[0].ssid), DATA_TYPE_STRING, "", "WiFi Service Set Identifier (SSID) or network name.", 0, 1.0, WIFI_SSID_PSK_SIZE);
        mapper.AddMember2("wifi[0].psk",  i*sizeof(evb_wifi_t) + offsetof(evb_flash_cfg_t, wifi[0].psk),  DATA_TYPE_STRING, "", "WiFi Pre-Shared Key (PSK) authentication or network password.", 0, 1.0, WIFI_SSID_PSK_SIZE);
    }

    for (int i=0; i<NUM_WIFI_PRESETS; i++)
    {
        mapper.AddArray2("server" + to_string(i) + ".ipAddr", i*sizeof(evb_server_t) + offsetof(evb_flash_cfg_t, server[0].ipAddr.u8), DATA_TYPE_UINT8, 4, {""}, {"Server IP address"});
        mapper.AddMember2("server" + to_string(i) + ".port",   i*sizeof(evb_server_t) + offsetof(evb_flash_cfg_t, server[0].port), DATA_TYPE_UINT32, "", "Sever port");
    }

    mapper.AddMember("encoderTickToWheelRad", &evb_flash_cfg_t::encoderTickToWheelRad, DATA_TYPE_F32, "rad/tick", "Wheel encoder tick to wheel rotation scalar");
    mapper.AddMember("CANbaud_kbps", &evb_flash_cfg_t::CANbaud_kbps, DATA_TYPE_UINT32, "kbps", "CAN baud rate");
    mapper.AddMember("can_receive_address", &evb_flash_cfg_t::can_receive_address, DATA_TYPE_UINT32, "", "CAN Receive Address", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddArray("reserved2", &evb_flash_cfg_t::reserved2, DATA_TYPE_UINT8, 2);

    mapper.AddMember("h3sp330BaudRate", &evb_flash_cfg_t::h3sp330BaudRate, DATA_TYPE_UINT32, "", "Baud rate for EVB serial port on H3 (SP330 RS233 and RS485/422).");
    mapper.AddMember("h4xRadioBaudRate", &evb_flash_cfg_t::h4xRadioBaudRate, DATA_TYPE_UINT32, "", "Baud rate for EVB serial port H4 (TLL to external radio).");
    mapper.AddMember("h8gpioBaudRate", &evb_flash_cfg_t::h8gpioBaudRate, DATA_TYPE_UINT32, "", "Baud rate for EVB serial port H8 (TLL).");
    mapper.AddMember("wheelCfgBits", &evb_flash_cfg_t::wheelCfgBits, DATA_TYPE_UINT32, "", "(eWheelCfgBits). Reverse encoder [0x100 left, 0x200 right, 0x300 both], enable [0x2 encoder, 0x4 wheel]", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("velocityControlPeriodMs", &evb_flash_cfg_t::velocityControlPeriodMs, DATA_TYPE_UINT32, "ms", "Wheel encoder and control update period");

    mapper.AddMember("size", &evb_flash_cfg_t::size, DATA_TYPE_UINT32, "", "Flash group size. Set to 1 to reset this flash group.");
    mapper.AddMember("checksum", &evb_flash_cfg_t::checksum, DATA_TYPE_UINT32, "", "Flash checksum");
    mapper.AddMember("key", &evb_flash_cfg_t::key, DATA_TYPE_UINT32, "", "Flash key");
}

static void PopulateMapDebugArray(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<debug_array_t> mapper(data_set, did);
    mapper.AddArray("i", &debug_array_t::i, DATA_TYPE_INT32, DEBUG_I_ARRAY_SIZE);
    mapper.AddArray("f", &debug_array_t::f, DATA_TYPE_F32, DEBUG_F_ARRAY_SIZE, {""}, {""}, DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray("lf", &debug_array_t::lf, DATA_TYPE_F64, DEBUG_LF_ARRAY_SIZE, {""}, {""}, DATA_FLAGS_FIXED_DECIMAL_9);
}

static void PopulateMapDebugString(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<debug_string_t> mapper(data_set, did);
    mapper.AddMember("s", &debug_string_t::s, DATA_TYPE_STRING, "", "");
}

#if defined(INCLUDE_LUNA_DATA_SETS)

static void PopulateMapEvbLunaFlashCfg(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<evb_luna_flash_cfg_t> mapper(data_set, did); 
    mapper.AddMember("bits", bits, DATA_TYPE_UINT32, "", "0x1 geof, 0x2 bump, 0x4 prox, 0x100 rkill, 0x200 rkclient, 0x400 rkclient2", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("minLatGeofence", minLatGeofence, DATA_TYPE_F64, "deg", "Geofence Min Latitude");
    mapper.AddMember("maxLatGeofence", maxLatGeofence, DATA_TYPE_F64, "deg", "Geofence Max Latitude");
    mapper.AddMember("minLonGeofence", minLonGeofence, DATA_TYPE_F64, "deg", "Geofence Min Longitude");
    mapper.AddMember("maxLonGeofence", maxLonGeofence, DATA_TYPE_F64, "deg", "Geofence Max Longitude");
    mapper.AddMember("remoteKillTimeoutMs", remoteKillTimeoutMs, DATA_TYPE_UINT32, "", "");
    mapper.AddMember("bumpSensitivity", bumpSensitivity, DATA_TYPE_F32, "", "");
    mapper.AddMember("minProxDistance", minProxDistance, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.config", velControl.config, DATA_TYPE_UINT32, "", "0=hoverbot, 1=ZTM, 2=PWM", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("velControl.cmdTimeoutMs", velControl.cmdTimeoutMs, DATA_TYPE_UINT32, "", "");
    mapper.AddMember("velControl.wheelRadius", velControl.wheelRadius, DATA_TYPE_F32, "rad", "Wheel radius");
    mapper.AddMember("velControl.wheelBaseline", velControl.wheelBaseline, DATA_TYPE_F32, "m", "Wheel baseline, distance between wheels");
    mapper.AddMember("velControl.engine_rpm", velControl.engine_rpm, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.vehicle.u_min", velControl.vehicle.u_min, DATA_TYPE_F32, "m/s", "");
    mapper.AddMember("velControl.vehicle.u_cruise", velControl.vehicle.u_cruise, DATA_TYPE_F32, "m/s", "");
    mapper.AddMember("velControl.vehicle.u_max", velControl.vehicle.u_max, DATA_TYPE_F32, "m/s", "");
    mapper.AddMember("velControl.vehicle.u_slewLimit", velControl.vehicle.u_slewLimit, DATA_TYPE_F32, "m/s", "");
    mapper.AddMember("velControl.vehicle.w_max_autonomous", velControl.vehicle.w_max_autonomous, DATA_TYPE_F32, "rad/s", "");
    mapper.AddMember("velControl.vehicle.w_max", velControl.vehicle.w_max, DATA_TYPE_F32, "rad/s", "");
    mapper.AddMember("velControl.vehicle.w_slewLimit", velControl.vehicle.w_slewLimit, DATA_TYPE_F32, "rad/s", "");
    mapper.AddMember("velControl.vehicle.u_FB_Kp", velControl.vehicle.u_FB_Kp, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.vehicle.w_FB_Kp", velControl.vehicle.w_FB_Kp, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.vehicle.w_FB_Ki", velControl.vehicle.w_FB_Ki, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.vehicle.w_FF_c0", velControl.vehicle.w_FF_c0, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.vehicle.w_FF_c1", velControl.vehicle.w_FF_c1, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.vehicle.w_FF_deadband", velControl.vehicle.w_FF_deadband, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.vehicle.testSweepRate", velControl.vehicle.testSweepRate, DATA_TYPE_F32, "m/s/s", "");
    mapper.AddMember("velControl.wheel.slewRate", velControl.wheel.slewRate, DATA_TYPE_F32, "rad/s/s", "");
    mapper.AddMember("velControl.wheel.velMax", velControl.wheel.velMax, DATA_TYPE_F32, "rad/s", "");
    mapper.AddMember("velControl.wheel.FF_vel_deadband", velControl.wheel.FF_vel_deadband, DATA_TYPE_F32, "rad/s", "");
    mapper.AddMember("velControl.wheel.FF_c_est_Ki[0]", velControl.wheel.FF_c_est_Ki[0], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FF_c_est_Ki[1]", velControl.wheel.FF_c_est_Ki[1], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FF_c_est_max[0]", velControl.wheel.FF_c_est_max[0], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FF_c_est_max[1]", velControl.wheel.FF_c_est_max[1], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FF_c_l[0]", velControl.wheel.FF_c_l[0], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FF_c_l[1]", velControl.wheel.FF_c_l[1], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FF_c_r[0]", velControl.wheel.FF_c_r[0], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FF_c_r[1]", velControl.wheel.FF_c_r[1], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FF_FB_engine_rpm", velControl.wheel.FF_FB_engine_rpm, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FB_Kp", velControl.wheel.FB_Kp, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FB_Ki", velControl.wheel.FB_Ki, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FB_Kd", velControl.wheel.FB_Kd, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.FB_gain_deadband", velControl.wheel.FB_gain_deadband, DATA_TYPE_F32, "rad/s", "");
    mapper.AddMember("velControl.wheel.FB_gain_deadband_reduction", velControl.wheel.FB_gain_deadband_reduction, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.InversePlant_l[0]", velControl.wheel.InversePlant_l[0], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.InversePlant_l[1]", velControl.wheel.InversePlant_l[1], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.InversePlant_l[2]", velControl.wheel.InversePlant_l[2], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.InversePlant_l[3]", velControl.wheel.InversePlant_l[3], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.InversePlant_l[4]", velControl.wheel.InversePlant_l[4], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.InversePlant_r[0]", velControl.wheel.InversePlant_r[0], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.InversePlant_r[1]", velControl.wheel.InversePlant_r[1], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.InversePlant_r[2]", velControl.wheel.InversePlant_r[2], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.InversePlant_r[3]", velControl.wheel.InversePlant_r[3], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.InversePlant_r[4]", velControl.wheel.InversePlant_r[4], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.actuatorTrim_l", velControl.wheel.actuatorTrim_l, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.actuatorTrim_r", velControl.wheel.actuatorTrim_r, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.actuatorLimits_l[0]", velControl.wheel.actuatorLimits_l[0], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.actuatorLimits_l[1]", velControl.wheel.actuatorLimits_l[1], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.actuatorLimits_r[0]", velControl.wheel.actuatorLimits_r[0], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.actuatorLimits_r[1]", velControl.wheel.actuatorLimits_r[1], DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.actuatorDeadbandDuty_l", velControl.wheel.actuatorDeadbandDuty_l, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.actuatorDeadbandDuty_r", velControl.wheel.actuatorDeadbandDuty_r, DATA_TYPE_F32, "", "");
    mapper.AddMember("velControl.wheel.actuatorDeadbandVel", velControl.wheel.actuatorDeadbandVel, DATA_TYPE_F32, "", "");

    mapper.AddMember("size", size, DATA_TYPE_UINT32, "", "Flash group size. Set to 1 to reset this flash group.");
    mapper.AddMember("checksum", checksum, DATA_TYPE_UINT32, "", "Flash checksum");
    mapper.AddMember("key", key, DATA_TYPE_UINT32, "", "Flash key");
}

static void PopulateMapCoyoteStatus(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<evb_luna_status_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", timeOfWeekMs, DATA_TYPE_UINT32, "ms", "GNSS time of week (since Sunday morning).");
    mapper.AddMember("evbLunaStatus", evbLunaStatus, DATA_TYPE_UINT32, "", "", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("motorState", motorState, DATA_TYPE_UINT32, "", "");
    mapper.AddMember("remoteKillMode", remoteKillMode, DATA_TYPE_UINT32, "", "Motor state (eLunaMotorState)");
    mapper.AddMember("supplyVoltage", supplyVoltage, DATA_TYPE_F32, "V", "", DATA_FLAGS_FIXED_DECIMAL_1);
}

static void PopulateMapEvbLunaSensors(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<evb_luna_sensors_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", timeOfWeekMs, DATA_TYPE_UINT32, "s", "GNSS time of week (since Sunday morning).");
    mapper.AddMember("proxSensorOutput[0]", proxSensorOutput[0], DATA_TYPE_F32, "", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("proxSensorOutput[1]", proxSensorOutput[1], DATA_TYPE_F32, "", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("proxSensorOutput[2]", proxSensorOutput[2], DATA_TYPE_F32, "", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("proxSensorOutput[3]", proxSensorOutput[3], DATA_TYPE_F32, "", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("proxSensorOutput[4]", proxSensorOutput[4], DATA_TYPE_F32, "", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("proxSensorOutput[5]", proxSensorOutput[5], DATA_TYPE_F32, "", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("proxSensorOutput[6]", proxSensorOutput[6], DATA_TYPE_F32, "", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("proxSensorOutput[7]", proxSensorOutput[7], DATA_TYPE_F32, "", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("proxSensorOutput[8]", proxSensorOutput[8], DATA_TYPE_F32, "", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("bumpEvent", bumpEvent, DATA_TYPE_INT32, int32_t);
}

static void PopulateMapEvbLunaVelocityControl(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<evb_luna_velocity_control_t> mapper(data_set, did);
    mapper.AddMember("timeMs", timeMs, DATA_TYPE_UINT32, "ms", "");
    mapper.AddMember("dt", dt, DATA_TYPE_F32, "s", "", DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("status", status, DATA_TYPE_UINT32, "", "", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("current_mode", current_mode, DATA_TYPE_UINT32, "", "0 disable, 1 stop, 2 enable, test vel[3 dual, 4 single, 5 sweep], 6 test eff, test duty [7 single, 8 sweep] (eLunaWheelControllerMode)");
    mapper.AddMember("vehicle.velCmd_f", vehicle.velCmd_f, DATA_TYPE_F32, "m/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vehicle.velCmd_w", vehicle.velCmd_w, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vehicle.velCmdMnl_f", vehicle.velCmdMnl_f, DATA_TYPE_F32, "m/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vehicle.velCmdMnl_w", vehicle.velCmdMnl_w, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vehicle.velCmdSlew_f", vehicle.velCmdSlew_f, DATA_TYPE_F32, "m/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vehicle.velCmdSlew_w", vehicle.velCmdSlew_w, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vehicle.vel_f", vehicle.vel_f, DATA_TYPE_F32, "m/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vehicle.vel_w", vehicle.vel_w, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vehicle.err_f", vehicle.err_f, DATA_TYPE_F32, "m/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vehicle.err_w", vehicle.err_w, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vehicle.eff_f", vehicle.eff_f, DATA_TYPE_F32, "m/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vehicle.eff_w", vehicle.eff_w, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_l.velCmd", wheel_l.velCmd, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_l.velCmdSlew", wheel_l.velCmdSlew, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_l.vel", wheel_l.vel, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_l.err", wheel_l.err, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_l.ff_eff", wheel_l.ff_eff, DATA_TYPE_F32, "rad", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_l.fb_eff", wheel_l.fb_eff, DATA_TYPE_F32, "rad", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_l.eff", wheel_l.eff, DATA_TYPE_F32, "rad", "Control effort = ff_eff_l + fb_eff", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_l.effInt", wheel_l.effInt, DATA_TYPE_F32, "rad", "Control effort intermediate", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_l.effDuty", wheel_l.effDuty, DATA_TYPE_F32, "%", "Duty cycle 0-100", DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("wheel_r.velCmd", wheel_r.velCmd, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_r.velCmdSlew", wheel_r.velCmdSlew, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_r.vel", wheel_r.vel, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_r.err", wheel_r.err, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_r.ff_eff", wheel_r.ff_eff, DATA_TYPE_F32, "rad", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_r.fb_eff", wheel_r.fb_eff, DATA_TYPE_F32, "rad", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_r.eff", wheel_r.eff, DATA_TYPE_F32, "rad", "Control effort = ff_eff_l + fb_eff", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_r.effInt", wheel_r.effInt, DATA_TYPE_F32, "rad", "Control effort intermediate", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("wheel_r.effDuty", wheel_r.effDuty, DATA_TYPE_F32, "%", "Duty cycle 0-100", DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("potV_l", potV_l, DATA_TYPE_F32, "V", "Left potentiometer input", DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("potV_r", potV_r, DATA_TYPE_F32, "V", "Right potentiometer input", DATA_FLAGS_FIXED_DECIMAL_3);
}

static void PopulateMapEvbLunaVelocityCommand(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<evb_luna_velocity_command_t> mapper(data_set, did);
    mapper.AddMember("timeMs", timeMs, DATA_TYPE_UINT32, "ms", "");
    mapper.AddMember("modeCmd", modeCmd, DATA_TYPE_UINT32, "", "0 disable, 1 stop, 2 enable, 3 enable w/o watchdog (eLunaVelocityControlMode)");
    mapper.AddMember("fwd_vel", fwd_vel, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("turn_rate", turn_rate, DATA_TYPE_F32, "rad/s", "", DATA_FLAGS_FIXED_DECIMAL_4);
}

static void PopulateMapEvbLunaAuxCmd(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<evb_luna_aux_command_t> mapper(data_set, did);
    
    mapper.AddMember("command", command, DATA_TYPE_UINT32, "", "0 blade off, 1 blade on, 2 ebrake on, 3 ebrake off, 4 beep (eLunaAuxCommands)");

}

#endif

static void PopulateMapGnssRtkRel(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gnss_rtk_rel_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", &gnss_rtk_rel_t::timeOfWeekMs, DATA_TYPE_UINT32,  "ms", "Time of week since Sunday morning", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray("baseToRoverVector", &gnss_rtk_rel_t::baseToRoverVector, DATA_TYPE_F32, 3, {"m"}, {"Vector from base to rover in ECEF. DID_GNSS1_RTK_POS_REL: RTK base station (base) to GNSS1 (rover). DID_GNSS2_RTK_CMP_REL (compassing): GNSS1 (base) to GNSS2 (rover)."}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
    mapper.AddMember("differentialAge", &gnss_rtk_rel_t::differentialAge, DATA_TYPE_F32, "s", "Age of differential signal received.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("arRatio", &gnss_rtk_rel_t::arRatio, DATA_TYPE_F32, "", "Ambiguity resolution ratio factor for validation.", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_1);
    mapper.AddMember("baseToRoverDistance", &gnss_rtk_rel_t::baseToRoverDistance, DATA_TYPE_F32, "", "baseToRoverDistance (m)", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("baseToRoverHeading", &gnss_rtk_rel_t::baseToRoverHeading, DATA_TYPE_F32, SYM_DEG, "Angle from north to baseToRoverVector in local tangent (NED) plane. Compassing mode: GNSS1 (base) to GNSS2 (rover)", DATA_FLAGS_READ_ONLY | DATA_FLAGS_ANGLE | DATA_FLAGS_FIXED_DECIMAL_4, C_RAD2DEG);
    mapper.AddMember("baseToRoverHeadingAcc", &gnss_rtk_rel_t::baseToRoverHeadingAcc, DATA_TYPE_F32, SYM_DEG, "Accuracy of baseToRoverHeading", DATA_FLAGS_READ_ONLY | DATA_FLAGS_ANGLE | DATA_FLAGS_FIXED_DECIMAL_6, C_RAD2DEG);
    mapper.AddMember("status", &gnss_rtk_rel_t::status, DATA_TYPE_UINT32, "", "GNSS status: [0x000000xx] number of satellites used, [0x0000xx00] fix type, [0x00xx0000] status flags", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX | DATA_FLAGS_GNSS_STATUS).renderExtended = renderGnssStatusBits;
    // mapper.AddArray("covEcefPacked", &gnss_rtk_rel_t::covEcefPacked, DATA_TYPE_F32, 6, {"m^2"}, {"RTK solution covariance in ECEF packed as [Pxx, Pyy, Pzz, Pxy, Pyz, Pzx]"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_6);
}

static void PopulateMapGnssRtkMisc(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gnss_rtk_misc_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", &gnss_rtk_misc_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("timeToFirstFixMs", &gnss_rtk_misc_t::timeToFirstFixMs, DATA_TYPE_UINT32, "ms", "Time to first RTK fix", DATA_FLAGS_READ_ONLY);
    mapper.AddArray("accuracyPos", &gnss_rtk_misc_t::accuracyPos, DATA_TYPE_F32, 3, {"m"}, {"Accuracy in meters north, east, up (standard deviation)"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray("accuracyCov", &gnss_rtk_misc_t::accuracyCov, DATA_TYPE_F32, 3, {"m"}, {"Absolute value of means square root of estimated covariance NE, EU, UN"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("arThreshold", &gnss_rtk_misc_t::arThreshold, DATA_TYPE_F32, "", "Ambiguity resolution threshold for validation", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("gDop", &gnss_rtk_misc_t::gDop, DATA_TYPE_F32, "m", "Geomatic dilution of precision", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("hDop", &gnss_rtk_misc_t::hDop, DATA_TYPE_F32, "m", "Horizontal dilution of precision", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("vDop", &gnss_rtk_misc_t::vDop, DATA_TYPE_F32, "m", "Vertical dilution of precision", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddLlaDegM("baseLla", offsetof(gnss_rtk_misc_t, baseLla), "Base position", "altitude", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("cycleSlipCount", &gnss_rtk_misc_t::cycleSlipCount, DATA_TYPE_UINT32, "int", "Cycle slip counter", DATA_FLAGS_READ_ONLY);

    mapper.AddMember("roverGpsObservationCount", &gnss_rtk_misc_t::roverGpsObservationCount, DATA_TYPE_UINT32, "int", "Rover gps observation element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseGpsObservationCount", &gnss_rtk_misc_t::baseGpsObservationCount, DATA_TYPE_UINT32, "int", "Base gps observation element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("roverGlonassObservationCount", &gnss_rtk_misc_t::roverGlonassObservationCount, DATA_TYPE_UINT32, "int", "Rover glonass observation element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseGlonassObservationCount", &gnss_rtk_misc_t::baseGlonassObservationCount, DATA_TYPE_UINT32, "int", "Base glonass observation element counter", DATA_FLAGS_READ_ONLY);

    mapper.AddMember("roverGalileoObservationCount", &gnss_rtk_misc_t::roverGalileoObservationCount, DATA_TYPE_UINT32, "int", "Rover galileo observation element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseGalileoObservationCount", &gnss_rtk_misc_t::baseGalileoObservationCount, DATA_TYPE_UINT32, "int", "Base galileo observation element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("roverBeidouObservationCount", &gnss_rtk_misc_t::roverBeidouObservationCount, DATA_TYPE_UINT32, "int", "Rover beidou observation element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseBeidouObservationCount", &gnss_rtk_misc_t::baseBeidouObservationCount, DATA_TYPE_UINT32, "int", "Base beidou observation element counter", DATA_FLAGS_READ_ONLY);

    mapper.AddMember("roverQzsObservationCount", &gnss_rtk_misc_t::roverQzsObservationCount, DATA_TYPE_UINT32, "int", "Rover qzs observation element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseQzsObservationCount", &gnss_rtk_misc_t::baseQzsObservationCount, DATA_TYPE_UINT32, "int", "Base qzs observation element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("roverGpsEphemerisCount", &gnss_rtk_misc_t::roverGpsEphemerisCount, DATA_TYPE_UINT32, "int", "Rover gps ephemeris element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseGpsEphemerisCount", &gnss_rtk_misc_t::baseGpsEphemerisCount, DATA_TYPE_UINT32, "int", "Base gps ephemeris element counter", DATA_FLAGS_READ_ONLY);

    mapper.AddMember("roverGlonassEphemerisCount", &gnss_rtk_misc_t::roverGlonassEphemerisCount, DATA_TYPE_UINT32, "int", "Rover glonass ephemeris element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseGlonassEphemerisCount", &gnss_rtk_misc_t::baseGlonassEphemerisCount, DATA_TYPE_UINT32, "int", "Base glonass ephemeris element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("roverGalileoEphemerisCount", &gnss_rtk_misc_t::roverGalileoEphemerisCount, DATA_TYPE_UINT32, "int", "Rover galileo ephemeris element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseGalileoEphemerisCount", &gnss_rtk_misc_t::baseGalileoEphemerisCount, DATA_TYPE_UINT32, "int", "Base galileo ephemeris element counter", DATA_FLAGS_READ_ONLY);

    mapper.AddMember("roverBeidouEphemerisCount", &gnss_rtk_misc_t::roverBeidouEphemerisCount, DATA_TYPE_UINT32, "int", "Rover beidou ephemeris element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseBeidouEphemerisCount", &gnss_rtk_misc_t::baseBeidouEphemerisCount, DATA_TYPE_UINT32, "int", "Base beidou ephemeris element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("roverQzsEphemerisCount", &gnss_rtk_misc_t::roverQzsEphemerisCount, DATA_TYPE_UINT32, "int", "Rover qzs ephemeris element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseQzsEphemerisCount", &gnss_rtk_misc_t::baseQzsEphemerisCount, DATA_TYPE_UINT32, "int", "Base qzs ephemeris element counter", DATA_FLAGS_READ_ONLY);

    mapper.AddMember("roverSbasCount", &gnss_rtk_misc_t::roverSbasCount, DATA_TYPE_UINT32, "int", "Rover sbas element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseSbasCount", &gnss_rtk_misc_t::baseSbasCount, DATA_TYPE_UINT32, "int", "Base sbas element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("baseAntennaCount", &gnss_rtk_misc_t::baseAntennaCount, DATA_TYPE_UINT32, "int", "Base antenna position element counter", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("ionUtcAlmCount", &gnss_rtk_misc_t::ionUtcAlmCount, DATA_TYPE_UINT32, "int", "Ion model / utc / alm element counter", DATA_FLAGS_READ_ONLY);

    mapper.AddMember("correctionChecksumFailures", &gnss_rtk_misc_t::correctionChecksumFailures, DATA_TYPE_UINT32, "int", "Correction input checksum failures", DATA_FLAGS_READ_ONLY);
}

static void PopulateMapGnssRaw(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gnss_raw_t> mapper(data_set, did);
    mapper.AddMember("receiveIndex", &gnss_raw_t::receiverIndex, DATA_TYPE_UINT8, "", "Receiver index (1=Rover, 2=Base). RTK positioning or RTK compassing must be enabled to stream raw GNSS data.", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("dataType", &gnss_raw_t::dataType, DATA_TYPE_UINT8, "", "Type of data (eRawDataType: 1=observations, 2=ephemeris, 3=glonassEphemeris, 4=SBAS, 5=baseAntenna, 6=IonosphereModel)", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("obsCount", &gnss_raw_t::obsCount, DATA_TYPE_UINT8, "", "Number of observations in array (obsd_t) when dataType==1", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("reserved", &gnss_raw_t::reserved, DATA_TYPE_UINT8, "", "Reserved", DATA_FLAGS_READ_ONLY);
    mapper.AddMember2("dataBuf", offsetof(gnss_raw_t, data.buf), DATA_TYPE_BINARY, "", "", 0, 1.0, GNSS_RAW_MESSAGE_BUF_SIZE);
}

static void PopulateMapStrobeInTime(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<strobe_in_time_t> mapper(data_set, did);
    mapper.AddMember("week", &strobe_in_time_t::week, DATA_TYPE_UINT32, "week", "Weeks since Jan 6, 1980", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("timeOfWeekMs", &strobe_in_time_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("pin", &strobe_in_time_t::pin, DATA_TYPE_UINT16, "", "STROBE input pin number", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("count", &strobe_in_time_t::count, DATA_TYPE_UINT16, "", "STROBE input serial index number", DATA_FLAGS_READ_ONLY);
}

template <typename TMapper>
static void PopulateRtosTaskMapMembers(TMapper& mapper, int taskCount)
{
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".name",                 i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].name), DATA_TYPE_STRING, "", "Task name", 0, 1.0, MAX_TASK_NAME_LEN); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".cpuUsage",             i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].cpuUsage), DATA_TYPE_F32, "%", "CPU usage", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_1); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".stackUnused",          i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].stackUnused), DATA_TYPE_UINT32, "", "Task stack unused bytes (high-water mark)"); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".priority",             i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].priority), DATA_TYPE_UINT32, "", "Task priority"); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".periodMs",             i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].periodMs), DATA_TYPE_UINT32, "ms", "Task period", DATA_FLAGS_READ_ONLY); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".runtimeUs",            i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].runtimeUs), DATA_TYPE_UINT32, "us", "Task execution time"); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".avgRuntimeUs",         i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].avgRuntimeUs), DATA_TYPE_F32, "us", "Average runtime", DATA_FLAGS_FIXED_DECIMAL_0); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".avgLowerRuntimeUs",    i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].lowerRuntimeUs), DATA_TYPE_F32, "us", "Average of runtimes less than avgRuntimeUs", DATA_FLAGS_FIXED_DECIMAL_0); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".avgUpperRuntimeUs",    i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].upperRuntimeUs), DATA_TYPE_F32, "us", "Average of runtimes greater than avgRuntimeUs", DATA_FLAGS_FIXED_DECIMAL_0); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".maxRuntimeUs",         i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].maxRuntimeUs), DATA_TYPE_UINT32, "us", "Task max execution time"); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".startTimeUs",          i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].startTimeUs), DATA_TYPE_UINT32, "us", ""); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".gapCount",             i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].gapCount), DATA_TYPE_UINT8, "", "Number of times task took too long"); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".doubleGapCount",       i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].doubleGapCount), DATA_TYPE_UINT8, "", "Number of times task took too long 2x in a row"); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".quadGapCount",         i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].quadGapCount), DATA_TYPE_UINT8, "", "Number of times task took too long 4x in a row"); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".reserved",             i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].reserved), DATA_TYPE_UINT8, "", "", DATA_FLAGS_HIDDEN); }
    for (int i=0; i<taskCount; i++) { mapper.AddMember2("T" + to_string(i) + ".handle",               i*sizeof(rtos_task_t) + offsetof(rtos_info_t, task[0].handle), DATA_TYPE_UINT32); }
}

template <typename TData, typename TMapper>
static void PopulateRtosHeapSummaryMembers(TMapper& mapper)
{
    mapper.AddMember("freeHeapSize", &TData::freeHeapSize, DATA_TYPE_UINT32, "", "Heap unused bytes (high-water mark)", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("mallocSize", &TData::mallocSize, DATA_TYPE_UINT32, "", "Total memory allocated using malloc()", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("freeSize", &TData::freeSize, DATA_TYPE_UINT32, "", "Total memory freed using free()", DATA_FLAGS_READ_ONLY);
}

static void PopulateMapRtosInfo(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<rtos_info_t> mapper(data_set, did);
    PopulateRtosHeapSummaryMembers<rtos_info_t>(mapper);
    PopulateRtosTaskMapMembers(mapper, IMX_RTOS_NUM_TASKS);
}

static void PopulateMapGpxRtosInfo(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<gpx_rtos_info_t> mapper(data_set, did);
    PopulateRtosHeapSummaryMembers<gpx_rtos_info_t>(mapper);
    PopulateRtosTaskMapMembers(mapper, GPX_RTOS_NUM_TASKS);
}

static void PopulateMapCanConfig(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<can_config_t> mapper(data_set, did);
    // Descriptions, units and display flags of the members the CBOR registry holds come from applyRegistryMetadata().

    mapper.AddMember2("can_period_mult[CID_INS_TIME]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_TIME, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_STATUS]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_STATUS, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_EULER]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_EULER, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_QUATN2B]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_QUATN2B, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_QUATE2B]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_QUATE2B, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_UVW]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_UVW, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_VE]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_VE, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_LAT]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_LAT, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_LON]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_LON, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_ALT]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_ALT, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_NORTH_EAST]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_NORTH_EAST, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_DOWN]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_DOWN, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_ECEF_X]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_ECEF_X, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_ECEF_Y]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_ECEF_Y, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_ECEF_Z]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_ECEF_Z, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDINS_L]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_INS_MSL, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDPREINT_PX]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_PREINT_PX, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDPREINT_QY]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_PREINT_QY, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDPREINT_RZ]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_PREINT_RZ, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDDUAL_PX]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_DUAL_PX, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDDUAL_QY]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_DUAL_QY, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDDUAL_RZ]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_DUAL_RZ, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDGNSS1_POS]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_GNSS1_POS, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDGNSS2_POS]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_GNSS2_POS, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDGNSS1_RTK_POS_REL]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_GNSS1_RTK_POS_REL, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDGNSS2_RTK_CMP_REL]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_GNSS2_RTK_CMP_REL, DATA_TYPE_UINT16);
    mapper.AddMember2("can_period_mult[CIDROLL_ROLLRATE]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * CID_ROLL_ROLLRATE, DATA_TYPE_UINT16);
    mapper.AddMember2("cantransmit_address[CID_INS_TIME]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_TIME, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_STATUS]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_STATUS, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_EULER]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_EULER, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_QUATN2B]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_QUATN2B, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_QUATE2B]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_QUATE2B, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_UVW]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_UVW, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_VE]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_VE, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_LAT]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_LAT, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_LON]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_LON, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_ALT]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_ALT, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_NORTH_EAST]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_NORTH_EAST, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_DOWN]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_DOWN, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_ECEF_X]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_ECEF_X, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_ECEF_Y]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_ECEF_Y, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_ECEF_Z]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_ECEF_Z, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_INS_MSL]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_INS_MSL, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_PREINT_PX]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_PREINT_PX, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_PREINT_QY]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_PREINT_QY, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_PREINT_RZ]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_PREINT_RZ, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_DUAL_PX]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_DUAL_PX, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_DUAL_QY]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_DUAL_QY, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_DUAL_RZ]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_DUAL_RZ, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_GNSS1_POS]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_GNSS1_POS, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_GNSS2_POS]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_GNSS2_POS, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_GNSS1_RTK_POS_REL]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_GNSS1_RTK_POS_REL, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_GNSS2_RTK_CMP_REL]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_GNSS2_RTK_CMP_REL, DATA_TYPE_UINT32);
    mapper.AddMember2("cantransmit_address[CID_ROLL_ROLLRATE]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * CID_ROLL_ROLLRATE, DATA_TYPE_UINT32);
    mapper.AddMember("can_setting", &can_config_t::can_setting, DATA_TYPE_UINT16);
    mapper.AddMember("can_receive_address", &can_config_t::can_receive_address, DATA_TYPE_UINT32);
}

static void PopulateMapCanFdConfig(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<can_config_t> mapper(data_set, did);

    mapper.AddMember("can_setting",          &can_config_t::can_setting,    DATA_TYPE_UINT16, "", "CAN FD baud rate and mode. Bits 14:0 = baud rate in kbps (e.g. 0x01F4 = 500 kbps, see can_baudrate_t). Bit 15 (0x8000) = CAN-FD enable; when set, payloads > 8 bytes use FD framing with bit-rate switching (BRS).", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("can_receive_address",  &can_config_t::can_receive_address,  DATA_TYPE_UINT32, "",     "CAN receive address", DATA_FLAGS_DISPLAY_HEX);

    mapper.AddMember2("can_fd_period_mult[FDCID_INS_1]",             offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * FDCID_INS_1,             DATA_TYPE_UINT16, "", "FD period multiplier for INS-1");
    mapper.AddMember2("can_fd_period_mult[FDCID_INS_2]",             offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * FDCID_INS_2,             DATA_TYPE_UINT16, "", "FD period multiplier for INS-2 quaternion");
    mapper.AddMember2("can_fd_period_mult[FDCID_INS_3]",             offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * FDCID_INS_3,             DATA_TYPE_UINT16, "", "FD period multiplier for INS-3 MSL");
    mapper.AddMember2("can_fd_period_mult[FDCID_INS_4]",             offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * FDCID_INS_4,             DATA_TYPE_UINT16, "", "FD period multiplier for INS-4");
    mapper.AddMember2("can_fd_period_mult[FDCID_PIMU]",              offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * FDCID_PIMU,              DATA_TYPE_UINT16, "", "FD period multiplier for PIMU");
    mapper.AddMember2("can_fd_period_mult[FDCID_IMU]",               offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * FDCID_IMU,               DATA_TYPE_UINT16, "", "FD period multiplier for IMU");
    mapper.AddMember2("can_fd_period_mult[FDCID_GNSS1_POS]",         offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * FDCID_GNSS1_POS,         DATA_TYPE_UINT16, "", "FD period multiplier for GNSS1 position");
    mapper.AddMember2("can_fd_period_mult[FDCID_GNSS2_POS]",         offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * FDCID_GNSS2_POS,         DATA_TYPE_UINT16, "", "FD period multiplier for GNSS2 position");
    mapper.AddMember2("can_fd_period_mult[FDCID_GNSS1_RTK_POS_REL]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * FDCID_GNSS1_RTK_POS_REL, DATA_TYPE_UINT16, "", "FD period multiplier for GNSS1 RTK relative");
    mapper.AddMember2("can_fd_period_mult[FDCID_GNSS2_RTK_CMP_REL]", offsetof(can_config_t, can_period_mult) + sizeof(uint16_t) * FDCID_GNSS2_RTK_CMP_REL, DATA_TYPE_UINT16, "", "FD period multiplier for GNSS2 RTK compassing relative");

    mapper.AddMember2("can_fd_transmit_address[FDCID_INS_1]",             offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * FDCID_INS_1,             DATA_TYPE_UINT32, "", "FD transmit address for INS-1",                    DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember2("can_fd_transmit_address[FDCID_INS_2]",             offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * FDCID_INS_2,             DATA_TYPE_UINT32, "", "FD transmit address for INS-2",                    DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember2("can_fd_transmit_address[FDCID_INS_3]",             offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * FDCID_INS_3,             DATA_TYPE_UINT32, "", "FD transmit address for INS-3",                    DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember2("can_fd_transmit_address[FDCID_INS_4]",             offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * FDCID_INS_4,             DATA_TYPE_UINT32, "", "FD transmit address for INS-4",                    DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember2("can_fd_transmit_address[FDCID_PIMU]",              offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * FDCID_PIMU,              DATA_TYPE_UINT32, "", "FD transmit address for PIMU",                     DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember2("can_fd_transmit_address[FDCID_IMU]",               offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * FDCID_IMU,               DATA_TYPE_UINT32, "", "FD transmit address for IMU",                      DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember2("can_fd_transmit_address[FDCID_GNSS1_POS]",         offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * FDCID_GNSS1_POS,         DATA_TYPE_UINT32, "", "FD transmit address for GNSS1 position",            DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember2("can_fd_transmit_address[FDCID_GNSS2_POS]",         offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * FDCID_GNSS2_POS,         DATA_TYPE_UINT32, "", "FD transmit address for GNSS2 position",            DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember2("can_fd_transmit_address[FDCID_GNSS1_RTK_POS_REL]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * FDCID_GNSS1_RTK_POS_REL, DATA_TYPE_UINT32, "", "FD transmit address for GNSS1 RTK relative",       DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember2("can_fd_transmit_address[FDCID_GNSS2_RTK_CMP_REL]", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * FDCID_GNSS2_RTK_CMP_REL, DATA_TYPE_UINT32, "", "FD transmit address for GNSS2 RTK compassing relative", DATA_FLAGS_DISPLAY_HEX);

    // can_config_t is shared with DID_CAN_CONFIG, whose arrays are sized NUM_CIDS (27). CAN-FD
    // only uses the first NUM_FDCIDS (10) slots of each array, so the mappings above cover just
    // that subset. The DataMapper invariant requires the mapped fields to span the whole struct,
    // so account for the FD-unused tail of both arrays as reserved regions.
    mapper.AddMember2("can_fd_period_mult_reserved",      offsetof(can_config_t, can_period_mult)      + sizeof(uint16_t) * NUM_FDCIDS, DATA_TYPE_BINARY, "", "Reserved (classic-CAN period-mult slots unused in FD mode)",      DATA_FLAGS_READ_ONLY, 1.0, (uint32_t)(sizeof(uint16_t) * (NUM_CIDS - NUM_FDCIDS)));
    mapper.AddMember2("can_fd_transmit_address_reserved", offsetof(can_config_t, can_transmit_address) + sizeof(uint32_t) * NUM_FDCIDS, DATA_TYPE_BINARY, "", "Reserved (classic-CAN transmit-address slots unused in FD mode)", DATA_FLAGS_READ_ONLY, 1.0, (uint32_t)(sizeof(uint32_t) * (NUM_CIDS - NUM_FDCIDS)));
}

static void PopulateMapDiagMsg(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<diag_msg_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", &diag_msg_t::timeOfWeekMs, DATA_TYPE_UINT32);
    mapper.AddMember("messageLength", &diag_msg_t::messageLength, DATA_TYPE_UINT32);
    mapper.AddMember("message", &diag_msg_t::message, DATA_TYPE_STRING);
}

static void PopulateMapSensorsADC(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sys_sensors_adc_t> mapper(data_set, did);
    mapper.AddMember("time", &sys_sensors_adc_t::time, DATA_TYPE_F64, "s", "Time since boot up", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);    
    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddArray2("imu" + to_string(i) + ".pqr",   i*sizeof(sensors_imu_w_temp_t) + offsetof(sys_sensors_adc_t, imu[0].pqr), DATA_TYPE_F32, 3, {"LSB"}, {"Uncalibrated sensor output."}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
        mapper.AddArray2("imu" + to_string(i) + ".acc",   i*sizeof(sensors_imu_w_temp_t) + offsetof(sys_sensors_adc_t, imu[0].acc), DATA_TYPE_F32, 3, {"LSB"}, {"Uncalibrated sensor output."}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
        mapper.AddMember2("imu" + to_string(i) + ".temp", i*sizeof(sensors_imu_w_temp_t) + offsetof(sys_sensors_adc_t, imu[0].temp), DATA_TYPE_F32, "LSB", "", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    }
    for (int i=0; i<MAX_MAG_DEVICES; i++)
    {
        mapper.AddArray2("mag" + to_string(i) + ".mag", i*sizeof(sensors_mag_t) + offsetof(sys_sensors_adc_t, mag[0].mag), DATA_TYPE_F32, 3, {"LSB"}, {"Uncalibrated sensor output."}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
    }
    mapper.AddMember("bar", &sys_sensors_adc_t::bar, DATA_TYPE_F32, "kPa", "Barometric pressure", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("barTemp", &sys_sensors_adc_t::barTemp, DATA_TYPE_F32, SYM_DEG_C, "Barometer temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("humidity", &sys_sensors_adc_t::humidity, DATA_TYPE_F32, "%rH", "Relative humidity, 0%-100%", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray("ana", &sys_sensors_adc_t::ana, DATA_TYPE_F32, NUM_ANA_CHANNELS, {"V"}, {"ADC analog 0 input voltage"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
}

static void PopulateMapSensorsWTemp(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sensors_w_temp_t> mapper(data_set, did);
    int flags = DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2;
    mapper.AddMember2("imus.time",   offsetof(sensors_w_temp_t, imus.time), DATA_TYPE_F64, "s", "Time since boot up", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember2("imus.status", offsetof(sensors_w_temp_t, imus.status), DATA_TYPE_UINT32, "", "Status", DATA_FLAGS_READ_ONLY | DATA_FLAGS_DISPLAY_HEX);
    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddArray2("imu" + to_string(i) + ".pqr", i*sizeof(imui_t) + offsetof(sensors_w_temp_t, imus.I[0].pqr), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"Uncalibrated sensor output."}, flags, C_RAD2DEG);
        mapper.AddArray2("imu" + to_string(i) + ".acc", i*sizeof(imui_t) + offsetof(sensors_w_temp_t, imus.I[0].acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Uncalibrated sensor output."}, flags);
    }
    mapper.AddArray("temp", &sensors_w_temp_t::temp, DATA_TYPE_F32, MAX_IMU_DEVICES, {SYM_DEG_C}, {"Uncalibrated sensor output."}, flags);
    for (int i=0; i<MAX_MAG_DEVICES; i++)
    {
        mapper.AddArray2("mag" + to_string(i) + ".xyz", i*sizeof(mag_xyz_t) + offsetof(sensors_w_temp_t, mag[0].xyz), DATA_TYPE_F32, 3, {""}, {"Uncalibrated sensor output."}, flags);
    }
}

static void PopulateMapSensors(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sensors_t> mapper(data_set, did);
    int flags = DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3;
    mapper.AddMember("time", &sensors_t::time, DATA_TYPE_F64, "s", "GNSS time of week (since Sunday morning).");
    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddArray2("pqr" + to_string(i), i*sizeof(sensors_mpu_t) + offsetof(sensors_t, mpu[0].pqr), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"Temperature compensation bias"}, flags);
        mapper.AddArray2("acc" + to_string(i), i*sizeof(sensors_mpu_t) + offsetof(sensors_t, mpu[0].acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Temperature compensation bias"}, flags);
        mapper.AddArray2("mag" + to_string(i), i*sizeof(sensors_mpu_t) + offsetof(sensors_t, mpu[0].mag), DATA_TYPE_F32, 3, {""}, {"Temperature compensation bias"}, flags);
    }
}

static void PopulateMapSensorTCalGroup(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sensor_tcal_group_t> mapper(data_set, did);

    // Gyros
    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddMember2("gyr" + std::to_string(i) + ".numPts", i*sizeof(nvm_sensor_tcal_3axis_t) + offsetof(sensor_tcal_group_t, gyr[0].numPts), DATA_TYPE_UINT32, "", "Number of points");
        for (int p = 0; p < TCAL_MAX_NUM_POINTS; p++)
        {
            mapper.AddMember2("gyr" + std::to_string(i) + ".pt" + std::to_string(p) + ".temp", i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_group_t, gyr[0].pt[0].temp), DATA_TYPE_F32, "", "Temperature");
            mapper.AddArray2 ("gyr" + std::to_string(i) + ".pt" + std::to_string(p) + ".ss",   i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_group_t, gyr[0].pt[0].ss), DATA_TYPE_F32, 3, {""}, {"Steady state bias X axis"});
        }
    }

    // Accels
    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddMember2("acc" + std::to_string(i) + ".numPts", i*sizeof(nvm_sensor_tcal_3axis_t) + offsetof(sensor_tcal_group_t, acc[0].numPts), DATA_TYPE_UINT32, "", "Number of points");
        for (int p = 0; p < TCAL_MAX_NUM_POINTS; p++)
        {
            mapper.AddMember2("acc" + std::to_string(i) + ".pt" + std::to_string(p) + ".temp", i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_group_t, acc[0].pt[0].temp), DATA_TYPE_F32, "", "Temperature");
            mapper.AddArray2 ("acc" + std::to_string(i) + ".pt" + std::to_string(p) + ".ss",   i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_group_t, acc[0].pt[0].ss), DATA_TYPE_F32, 3, {""}, {"Steady state bias X axis"});
        }
    }

    // Magnetometers
    for (int i=0; i<MAX_MAG_DEVICES; i++)
    {
        mapper.AddMember2("mag" + std::to_string(i) + ".numPts", i*sizeof(nvm_sensor_tcal_3axis_t) + offsetof(sensor_tcal_group_t, mag[0].numPts), DATA_TYPE_UINT32, "", "Number of points");
        for (int p = 0; p < TCAL_MAX_NUM_POINTS; p++)
        {
            mapper.AddMember2("mag" + std::to_string(i) + ".pt" + std::to_string(p) + ".temp", i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_group_t, mag[0].pt[0].temp), DATA_TYPE_F32, "", "Temperature");
            mapper.AddArray2 ("mag" + std::to_string(i) + ".pt" + std::to_string(p) + ".ss",   i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_group_t, mag[0].pt[0].ss), DATA_TYPE_F32, 3, {""}, {"Steady state bias X axis"});
        }
    }
}

static void PopulateMapSensorSCalInfo(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sensor_cal_info_t> mapper(data_set, did);

    mapper.AddMember2("size",       offsetof(sensor_cal_info_t, size), DATA_TYPE_UINT32, "", "Size of this struct", DATA_FLAGS_READ_ONLY);
    mapper.AddMember2("checksum",   offsetof(sensor_cal_info_t, checksum), DATA_TYPE_UINT32, "", "XOR of all bytes in this struct excluding size and checksum", DATA_FLAGS_READ_ONLY);

    mapper.AddArray2 ("version",    offsetof(sensor_cal_info_t, version), DATA_TYPE_UINT8, 4, {""}, {"Calibration version [major, mid, minor, unused]"}, DATA_FLAGS_READ_ONLY);
    mapper.AddArray2 ("calDate",    offsetof(sensor_cal_info_t, calDate), DATA_TYPE_UINT8, 4, {""}, {"Calibration date [year-2000, month, day, unused]"}, DATA_FLAGS_READ_ONLY);
    mapper.AddArray2 ("calTime",    offsetof(sensor_cal_info_t, calTime), DATA_TYPE_UINT8, 4, {""}, {"Calibration time [hour, minute, second, unused]"}, DATA_FLAGS_READ_ONLY);
    mapper.AddMember2("devSerialNum", offsetof(sensor_cal_info_t, devSerialNum), DATA_TYPE_UINT32, "", "Device serial number", DATA_FLAGS_READ_ONLY);
}

static void PopulateMapSensorTCalGyrGroup(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sensor_tcal_gyr_group_t> mapper(data_set, did);

    // Can be Gyros, Accel, or Magnetometer 
    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddMember2("sensor" + std::to_string(i) + ".numPts", i*sizeof(nvm_sensor_tcal_3axis_t) + offsetof(sensor_tcal_gyr_group_t, sensor[0].numPts), DATA_TYPE_UINT32, "", "Number of points");
        for (int p = 0; p < TCAL_MAX_NUM_POINTS; p++)
        {
            mapper.AddMember2("sensor" + std::to_string(i) + ".pt" + std::to_string(p) + ".temp", i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_gyr_group_t, sensor[0].pt[0].temp), DATA_TYPE_F32, "", "Temperature");
            mapper.AddArray2 ("sensor" + std::to_string(i) + ".pt" + std::to_string(p) + ".ss",   i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_gyr_group_t, sensor[0].pt[0].ss), DATA_TYPE_F32, 3, {""}, {"Steady state bias X axis"});
        }
    }
}

static void PopulateMapSensorTCalAccGroup(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sensor_tcal_acc_group_t> mapper(data_set, did);

    // Can be Gyros, Accel, or Magnetometer 
    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddMember2("sensor" + std::to_string(i) + ".numPts", i*sizeof(nvm_sensor_tcal_3axis_t) + offsetof(sensor_tcal_acc_group_t, sensor[0].numPts), DATA_TYPE_UINT32, "", "Number of points");
        for (int p = 0; p < TCAL_MAX_NUM_POINTS; p++)
        {
            mapper.AddMember2("sensor" + std::to_string(i) + ".pt" + std::to_string(p) + ".temp", i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_acc_group_t, sensor[0].pt[0].temp), DATA_TYPE_F32, "", "Temperature");
            mapper.AddArray2 ("sensor" + std::to_string(i) + ".pt" + std::to_string(p) + ".ss",   i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_acc_group_t, sensor[0].pt[0].ss), DATA_TYPE_F32, 3, {""}, {"Steady state bias X axis"});
        }
    }
}

static void PopulateMapSensorTCalMagGroup(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sensor_tcal_mag_group_t> mapper(data_set, did);

    // Can be Gyros, Accel, or Magnetometer 
    for (int i=0; i<MAX_MAG_DEVICES; i++)
    {
        mapper.AddMember2("sensor" + std::to_string(i) + ".numPts", i*sizeof(nvm_sensor_tcal_3axis_t) + offsetof(sensor_tcal_mag_group_t, sensor[0].numPts), DATA_TYPE_UINT32, "", "Number of points");
        for (int p = 0; p < TCAL_MAX_NUM_POINTS; p++)
        {
            mapper.AddMember2("sensor" + std::to_string(i) + ".pt" + std::to_string(p) + ".temp", i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_mag_group_t, sensor[0].pt[0].temp), DATA_TYPE_F32, "", "Temperature");
            mapper.AddArray2 ("sensor" + std::to_string(i) + ".pt" + std::to_string(p) + ".ss",   i*sizeof(nvm_sensor_tcal_3axis_t) + p*sizeof(sensor_tcal_3axis_pt_t) + offsetof(sensor_tcal_mag_group_t, sensor[0].pt[0].ss), DATA_TYPE_F32, 3, {""}, {"Steady state bias X axis"});
        }
    }
}

static void PopulateMapSensorMCalGyrGroup(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sensor_mcal_gyr_group_t> mapper(data_set, did);
    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddArray2("sensor" + std::to_string(i) + ".orth", i*sizeof(sensor_motion_cal_t) + offsetof(sensor_mcal_gyr_group_t, sensor[0].orth), DATA_TYPE_F32, 9, {""}, {"Gyr ortho-normalization (cross-axis scalars)"});
        mapper.AddArray2("sensor" + std::to_string(i) + ".bias", i*sizeof(sensor_motion_cal_t) + offsetof(sensor_mcal_gyr_group_t, sensor[0].bias), DATA_TYPE_F32, 3, {""}, {"Gyr biases (additive to temp comp)"});
    }
}

static void PopulateMapSensorMCalAccGroup(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sensor_mcal_acc_group_t> mapper(data_set, did);
    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddArray2("sensor" + std::to_string(i) + ".orth", i*sizeof(sensor_motion_cal_t) + offsetof(sensor_mcal_acc_group_t, sensor[0].orth), DATA_TYPE_F32, 9, {""}, {"Acc ortho-normalization (cross-axis scalars)"});
        mapper.AddArray2("sensor" + std::to_string(i) + ".bias", i*sizeof(sensor_motion_cal_t) + offsetof(sensor_mcal_acc_group_t, sensor[0].bias), DATA_TYPE_F32, 3, {""}, {"Acc biases (additive to temp comp)"});
    }
}

static void PopulateMapSensorMCalMagGroup(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sensor_mcal_mag_group_t> mapper(data_set, did);
    for (int i=0; i<MAX_MAG_DEVICES; i++)
    {
        mapper.AddArray2("sensor" + std::to_string(i) + ".orth", i*sizeof(sensor_motion_cal_t) + offsetof(sensor_mcal_mag_group_t, sensor[0].orth), DATA_TYPE_F32, 9, {""}, {"Mag ortho-normalization (cross-axis scalars)"});
        mapper.AddArray2("sensor" + std::to_string(i) + ".bias", i*sizeof(sensor_motion_cal_t) + offsetof(sensor_mcal_mag_group_t, sensor[0].bias), DATA_TYPE_F32, 3, {""}, {"Mag biases (additive to temp comp)"});
    }
}

static void PopulateMapSensorCompensation(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<sensor_compensation_t> mapper(data_set, did);
    int flags = DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4;
    std::string str = 
        std::to_string(SC_RUNTIME) + "=Runtime, Tcal[" +
        std::to_string(SC_TCAL_INIT) + "=Init, " +
        std::to_string(SC_TCAL_RUNNING) + "=Running, " +
        std::to_string(SC_TCAL_STOP) + "=Stop, " +
        std::to_string(SC_TCAL_DONE) + "=Done], MCAL[" +
        std::to_string(SC_MCAL_SAMPLE_INIT) + "=Init, " +
        std::to_string(SC_MCAL_SAMPLE_MEAN_UCAL) + "=UCAL, " +
        std::to_string(SC_MCAL_SAMPLE_MEAN_TCAL) + "=TCAL, " +
        std::to_string(SC_MCAL_SAMPLE_MEAN_MCAL) + "=MCAL, " +
        std::to_string(SC_LPF_SAMPLE) + "=LPF 0.01Hz, " +
        std::to_string(SC_LPF_SAMPLE_FAST) + "=LPF 1Hz ";

    mapper.AddMember("timeMs", &sensor_compensation_t::timeMs, DATA_TYPE_UINT32, "ms", "Time since boot up", DATA_FLAGS_READ_ONLY);
    mapper.AddMember("calState", &sensor_compensation_t::calState, DATA_TYPE_UINT32, "", str);
    mapper.AddMember("status", &sensor_compensation_t::status, DATA_TYPE_UINT32, "", "", DATA_FLAGS_DISPLAY_HEX);
    mapper.AddMember("sampleCount", &sensor_compensation_t::sampleCount, DATA_TYPE_UINT32, "", "Used in averaging");
    mapper.AddArray("alignAccel", &sensor_compensation_t::alignAccel, DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Alignment acceleration"}, flags);
    // Gyros
    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddArray2("pqr" + std::to_string(i) + ".lpfLsb",         i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, pqr[0].lpfLsb), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"Low-pass filtered LSB"}, flags, C_RAD2DEG);
        mapper.AddMember2("pqr" + std::to_string(i) + ".lpfTemp",        i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, pqr[0].lpfTemp), DATA_TYPE_F32, SYM_DEG_C, "Low-pass filtered temperature", flags);
        mapper.AddArray2("pqr" + std::to_string(i) + ".k",              i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, pqr[0].k), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"Slope"}, flags, C_RAD2DEG);
        mapper.AddMember2("pqr" + std::to_string(i) + ".temp",           i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, pqr[0].temp), DATA_TYPE_F32, SYM_DEG_C, "Temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
        mapper.AddMember2("pqr" + std::to_string(i) + ".tempRampRate",   i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, pqr[0].tempRampRate), DATA_TYPE_F32, SYM_DEG_C_PER_S, "Temperature ramp rate", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
        mapper.AddMember2("pqr" + std::to_string(i) + ".tci",            i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, pqr[0].tci), DATA_TYPE_UINT32, "", "Temp comp index", DATA_FLAGS_READ_ONLY);
        mapper.AddMember2("pqr" + std::to_string(i) + ".numTcPts",       i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, pqr[0].numTcPts), DATA_TYPE_UINT32, "", "Number of temp comp points", DATA_FLAGS_READ_ONLY);
        mapper.AddMember2("pqr" + std::to_string(i) + ".dtTemp",         i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, pqr[0].dtTemp), DATA_TYPE_F32, SYM_DEG_C, "Delta from last tc point to current temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    }
    // Accels
    for (int i=0; i<MAX_IMU_DEVICES; i++)
    {
        mapper.AddArray2("acc" + std::to_string(i) + ".lpfLsb",         i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, acc[0].lpfLsb), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Low-pass filtered LSB"}, flags);
        mapper.AddMember2("acc" + std::to_string(i) + ".lpfTemp",        i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, acc[0].lpfTemp), DATA_TYPE_F32, SYM_DEG_C, "Low-pass filtered temperature", flags);
        mapper.AddArray2("acc" + std::to_string(i) + ".k",              i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, acc[0].k), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Slope"}, flags);
        mapper.AddMember2("acc" + std::to_string(i) + ".temp",           i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, acc[0].temp), DATA_TYPE_F32, SYM_DEG_C, "Temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
        mapper.AddMember2("acc" + std::to_string(i) + ".tempRampRate",   i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, acc[0].tempRampRate), DATA_TYPE_F32, SYM_M_PER_S_2, "Temperature ramp rate", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
        mapper.AddMember2("acc" + std::to_string(i) + ".tci",            i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, acc[0].tci), DATA_TYPE_UINT32, "", "Temp comp index", DATA_FLAGS_READ_ONLY);
        mapper.AddMember2("acc" + std::to_string(i) + ".numTcPts",       i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, acc[0].numTcPts), DATA_TYPE_UINT32, "", "Number of temp comp points", DATA_FLAGS_READ_ONLY);
        mapper.AddMember2("acc" + std::to_string(i) + ".dtTemp",         i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, acc[0].dtTemp), DATA_TYPE_F32, SYM_DEG_C, "Delta from last tc point to current temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    }

    // Magnetometers
    for (int i=0; i<MAX_MAG_DEVICES; i++)
    {
        mapper.AddArray2("mag" + std::to_string(i) + ".lpfLsb",        i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, mag[0].lpfLsb), DATA_TYPE_F32, 3, {""}, {"Low-pass filtered LSB"}, flags);
        mapper.AddMember2("mag" + std::to_string(i) + ".lpfTemp",       i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, mag[0].lpfTemp), DATA_TYPE_F32, SYM_DEG_C, "Low-pass filtered temperature", flags);
        mapper.AddArray2("mag" + std::to_string(i) + ".k",             i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, mag[0].k), DATA_TYPE_F32, 3, {""}, {"Slope"}, flags);
        mapper.AddMember2("mag" + std::to_string(i) + ".temp",          i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, mag[0].temp), DATA_TYPE_F32, SYM_DEG_C, "Temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_2);
        mapper.AddMember2("mag" + std::to_string(i) + ".tempRampRate",  i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, mag[0].tempRampRate), DATA_TYPE_F32, "", "Temperature ramp rate", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
        mapper.AddMember2("mag" + std::to_string(i) + ".tci",           i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, mag[0].tci), DATA_TYPE_UINT32, "", "Temp comp index", DATA_FLAGS_READ_ONLY);
        mapper.AddMember2("mag" + std::to_string(i) + ".numTcPts",      i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, mag[0].numTcPts), DATA_TYPE_UINT32, "", "Number of temp comp points", DATA_FLAGS_READ_ONLY);
        mapper.AddMember2("mag" + std::to_string(i) + ".dtTemp",        i*sizeof(sensor_comp_unit_t) + offsetof(sensor_compensation_t, mag[0].dtTemp), DATA_TYPE_F32, SYM_DEG_C, "Delta from last tc point to current temperature", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    }

    // Reference IMU
    mapper.AddArray2("referenceImu.pqr", offsetof(sensor_compensation_t, referenceImu.pqr), DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"Reference IMU angular rate"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3, C_RAD2DEG);
    mapper.AddArray2("referenceImu.acc", offsetof(sensor_compensation_t, referenceImu.acc), DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Reference IMU linear acceleration"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    // Reference Mag
    mapper.AddArray("referenceMag", &sensor_compensation_t::referenceMag, DATA_TYPE_F32, 3, {""}, {"Reference magnetometer"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
}

static void PopulateMapInl2MagObsInfo(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<inl2_mag_obs_info_t> mapper(data_set, did);
    mapper.AddMember("timeOfWeekMs", &inl2_mag_obs_info_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning, GMT", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddMember("Ncal_samples", &inl2_mag_obs_info_t::Ncal_samples, DATA_TYPE_UINT32, "", "");
    mapper.AddMember("ready", &inl2_mag_obs_info_t::ready, DATA_TYPE_UINT32, "", "Data ready to be processed");
    mapper.AddMember("calibrated", &inl2_mag_obs_info_t::calibrated, DATA_TYPE_UINT32, "", "Calibration data present");
    mapper.AddMember("auto_recal", &inl2_mag_obs_info_t::auto_recal, DATA_TYPE_UINT32, "", "Allow mag to auto-recalibrate");
    mapper.AddMember("outlier", &inl2_mag_obs_info_t::outlier, DATA_TYPE_UINT32, "", "Bad sample data");
    mapper.AddMember("magHdg", &inl2_mag_obs_info_t::magHdg, DATA_TYPE_F32, "deg", "Heading from magnetometer", DATA_FLAGS_FIXED_DECIMAL_3 | DATA_FLAGS_ANGLE, C_RAD2DEG);
    mapper.AddMember("insHdg", &inl2_mag_obs_info_t::insHdg, DATA_TYPE_F32, "deg", "Heading from INS", DATA_FLAGS_FIXED_DECIMAL_3 | DATA_FLAGS_ANGLE, C_RAD2DEG);
    mapper.AddMember("magInsHdgDelta", &inl2_mag_obs_info_t::magInsHdgDelta, DATA_TYPE_F32, "deg", "Difference between magHdg and insHdg", DATA_FLAGS_FIXED_DECIMAL_3 | DATA_FLAGS_ANGLE, C_RAD2DEG);
    mapper.AddMember("nis", &inl2_mag_obs_info_t::nis, DATA_TYPE_F32, "", "", DATA_FLAGS_FIXED_DECIMAL_5);
    mapper.AddMember("nis_threshold", &inl2_mag_obs_info_t::nis_threshold, DATA_TYPE_F32, "", "", DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray("Wcal", &inl2_mag_obs_info_t::Wcal, DATA_TYPE_F32, 9, {""}, {""}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddMember("activeCalSet", &inl2_mag_obs_info_t::activeCalSet, DATA_TYPE_UINT32, "", "Active calibration set (0 or 1)");
    mapper.AddMember("magHdgOffset", &inl2_mag_obs_info_t::magHdgOffset, DATA_TYPE_F32, "deg", "Offset from mag heading to ins heading estimate", DATA_FLAGS_FIXED_DECIMAL_3, C_RAD2DEG);
    mapper.AddMember("Tcal", &inl2_mag_obs_info_t::Tcal, DATA_TYPE_F32, "", "Scaled computed variance of calibrated magnetometer samples. Above 5 is bad.", DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray("bias_cal", &inl2_mag_obs_info_t::bias_cal, DATA_TYPE_F32, 3, {""}, {""}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_5);
}

static void PopulateMapInl2States(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<inl2_states_t> mapper(data_set, did);
    int flags = DATA_FLAGS_FIXED_DECIMAL_4;
    mapper.AddMember("timeOfWeek", &inl2_states_t::timeOfWeek, DATA_TYPE_F64, "s", "Time of week since Sunday morning, GMT", flags);
    mapper.AddArray("qe2b", &inl2_states_t::qe2b, DATA_TYPE_F32, 4, {""}, {"Quaternion rotation from ECEF to body frame"}, flags);
    mapper.AddArray("ve", &inl2_states_t::ve, DATA_TYPE_F32, 3, {"m/s"}, {"Velocity in ECEF frame"}, flags);
    mapper.AddArray("ecef", &inl2_states_t::ecef, DATA_TYPE_F64, 3, {"m"}, {"Position in ECEF frame"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3);
    mapper.AddArray("biasPqr", &inl2_states_t::biasPqr, DATA_TYPE_F32, 3, {SYM_DEG_PER_S}, {"Gyro bias"}, DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_3, C_RAD2DEG);
    mapper.AddArray("biasAcc", &inl2_states_t::biasAcc, DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Accelerometer bias"}, flags);
    mapper.AddMember("biasBaro", &inl2_states_t::biasBaro, DATA_TYPE_F32, "m", "Barometer bias", flags);
    mapper.AddMember("magDec", &inl2_states_t::magDec, DATA_TYPE_F32, SYM_DEG, "Magnetic declination", flags, C_RAD2DEG);
    mapper.AddMember("magInc", &inl2_states_t::magInc, DATA_TYPE_F32, SYM_DEG, "Magnetic inclination", flags, C_RAD2DEG);
}

static void PopulateMapInl2NedSigma(data_set_t data_set[DID_COUNT], uint32_t did)
{
    DataMapper<inl2_ned_sigma_t> mapper(data_set, did);
    int flags = DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_5;
    mapper.AddMember("timeOfWeekMs", &inl2_ned_sigma_t::timeOfWeekMs, DATA_TYPE_UINT32, "ms", "Time of week since Sunday morning, GMT", DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_4);
    mapper.AddArray("StdAttNed", &inl2_ned_sigma_t::StdAttNed, DATA_TYPE_F32, 3, {SYM_DEG}, {"Roll, pitch, yaw error standard deviation of the body attitude in NED"}, flags, C_RAD2DEG);
    mapper.AddArray("StdVelNed", &inl2_ned_sigma_t::StdVelNed, DATA_TYPE_F32, 3, {"m/s"}, {"NED velocity error standard deviation"}, flags);
    mapper.AddArray("StdPosNed", &inl2_ned_sigma_t::StdPosNed, DATA_TYPE_F32, 3, {"m"}, {"NED position error standard deviation"}, flags);
    mapper.AddArray("StdAccBias", &inl2_ned_sigma_t::StdAccBias, DATA_TYPE_F32, 3, {SYM_M_PER_S_2}, {"Acceleration bias error standard deviation"}, flags);
    mapper.AddArray("StdGyrBias", &inl2_ned_sigma_t::StdGyrBias, DATA_TYPE_F32, 3, {SYM_DEG}, {"Angular rate bias error standard deviation"}, flags, C_RAD2DEG);
    mapper.AddMember("StdBarBias", &inl2_ned_sigma_t::StdBarBias, DATA_TYPE_F32, "m", "Barometric altitude bias error standard deviation", flags);
    mapper.AddMember("StdMagDeclination", &inl2_ned_sigma_t::StdMagDeclination, DATA_TYPE_F32, SYM_DEG, "Mag declination error standard deviation", flags, C_RAD2DEG);
}

static void PopulateMapRosCovariancePoseTwist(data_set_t data_set[DID_COUNT], uint32_t did)
{
#define COV_POSE_UNITS      "rad², m²"
#define COV_TWIST_UNITS     "(m/s)², (rad/s)²"

    DataMapper<ros_covariance_pose_twist_t> mapper(data_set, did);
    int flags = DATA_FLAGS_READ_ONLY | DATA_FLAGS_FIXED_DECIMAL_5;
    mapper.AddMember("timeOfWeek", &ros_covariance_pose_twist_t::timeOfWeek, DATA_TYPE_F64, "s", "Time of week since Sunday morning, GMT", flags);
    mapper.AddArray("covPoseLD", &ros_covariance_pose_twist_t::covPoseLD, DATA_TYPE_F32, 21, {COV_POSE_UNITS}, {"EKF attitude and position error covariance matrix lower diagonal in body (attitude) and ECEF (position) frames"}, flags);
    mapper.AddArray("covTwistLD", &ros_covariance_pose_twist_t::covTwistLD, DATA_TYPE_F32, 21, {COV_TWIST_UNITS}, {"EKF velocity and angular rate error covariance matrix lower diagonal in ECEF (velocity) and body (attitude) frames"}, flags);
}

#if PLATFORM_IS_EMBEDDED
cISDataMappings* cISDataMappings::s_map;
#else
cISDataMappings* cISDataMappings::s_map = nullptr;
#endif

const char* const cISDataMappings::m_dataIdNames[] =
{   // Matches data identifier list (eDataIDs) in data_sets.h
    "DID_NULL",                         // 0
    "DID_DEV_INFO",                     // 1
    "DID_SYS_FAULT",                    // 2
    "DID_PIMU",                         // 3
    "DID_INS_1",                        // 4
    "DID_INS_2",                        // 5
    "DID_GNSS1_RCVR_POS",               // 6
    "DID_SYS_CMD",                      // 7
    "DID_NMEA_BCAST_PERIOD",            // 8
    "DID_RMC",                          // 9
    "DID_SYS_PARAMS",                   // 10
    "DID_SYS_SENSORS",                  // 11
    "DID_FLASH_CONFIG",                 // 12
    "DID_GNSS1_POS",                    // 13
    "DID_GNSS2_POS",                    // 14
    "DID_GNSS1_SAT",                    // 15
    "DID_GNSS2_SAT",                    // 16
    "DID_GNSS1_VERSION",                // 17
    "DID_GNSS2_VERSION",                // 18
    "DID_MAG_CAL",                      // 19
    "DID_IMUS",                         // 20
    "DID_GNSS1_RTK_POS_REL",            // 21
    "DID_GNSS1_RTK_POS_MISC",           // 22
    "DID_FEATURE_BITS",                 // 23
    "DID_SENSORS_UCAL",                 // 24
    "DID_SENSORS_TCAL",                 // 25
    "DID_SENSORS_TC_BIAS",              // 26
    "DID_GNSS2_TIMESYNC",               // 27
    "DID_SENSORS_ADC",                  // 28
    "DID_SCOMP",                        // 29
    "DID_GNSS1_VEL",                    // 30
    "DID_GNSS2_VEL",                    // 31
    "DID_HDW_PARAMS",                   // 32
    "DID_NVR_MANAGE_USERPAGE",          // 33
    "DID_NVR_USERPAGE_SN",              // 34
    "DID_NVR_USERPAGE_G0",              // 35
    "DID_NVR_USERPAGE_G1",              // 36
    "DID_DEBUG_STRING",                 // 37
    "DID_RTOS_INFO",                    // 38
    "DID_DEBUG_ARRAY",                  // 39
    "DID_SENSORS_MCAL",                 // 40
    "DID_GNSS1_TIMESYNC",               // 41
    "DID_CAL_SC",                       // 42
    "DID_TIMEPULSE",                    // 43
    "DID_CANFD_CONFIG",                 // 44
    "DID_GNSS1_SIG",                    // 45
    "DID_SENSORS_ADC_SIGMA",            // 46
    "DID_REFERENCE_MAGNETOMETER",       // 47
    "DID_INL2_STATES",                  // 48
    "DID_INL2_COVARIANCE_LD",           // 49
    "DID_INL2_STATUS",                  // 50
    "DID_INL2_MISC",                    // 51
    "DID_MAGNETOMETER",                 // 52
    "DID_BAROMETER",                    // 53
    "DID_GNSS1_RTK_POS",                // 54
    "DID_ROS_COVARIANCE_POSE_TWIST",    // 55
    "DID_COMMUNICATIONS_LOOPBACK",      // 56
    "DID_IMUS_UNCAL",                   // 57
    "DID_IMU",                          // 58
    "DID_INL2_MAG_OBS_INFO",            // 59
    "DID_GNSS_BASE_RAW",                // 60
    "DID_GNSS_RTK_OPT",                 // 61
    "DID_REFERENCE_PIMU",               // 62
    "DID_MANUFACTURING_INFO",           // 63
    "DID_BIT",                          // 64
    "DID_INS_3",                        // 65
    "DID_INS_4",                        // 66
    "DID_INL2_NED_SIGMA",               // 67
    "DID_STROBE_IN_TIME",               // 68
    "DID_GNSS1_RAW",                    // 69
    "DID_GNSS2_RAW",                    // 70
    "DID_WHEEL_ENCODER",                // 71
    "DID_DIAGNOSTIC_MESSAGE",           // 72
    "DID_SURVEY_IN",                    // 73
    "DID_UNUSED_74",                    // 74
    "DID_PORT_MONITOR",                 // 75
    "DID_RTK_STATE",                    // 76
    "DID_RTK_PHASE_RESIDUAL",           // 77
    "DID_RTK_CODE_RESIDUAL",            // 78
    "DID_RTK_DEBUG",                    // 79
    "DID_EVB_STATUS",                   // 80
    "DID_EVB_FLASH_CFG",                // 81
    "DID_EVB_DEBUG_ARRAY",              // 82
    "DID_EVB_RTOS_INFO",                // 83
    "DID_GNSS2_SIG",                    // 84
    "DID_IMU_MAG",                      // 85
    "DID_PIMU_MAG",                     // 86
    "DID_GROUND_VEHICLE",               // 87
    "DID_POSITION_MEASUREMENT",         // 88
    "DID_RTK_DEBUG_2",                  // 89
    "DID_CAN_CONFIG",                   // 90
    "DID_GNSS2_RTK_CMP_REL",            // 91
    "DID_GNSS2_RTK_CMP_MISC",           // 92
    "DID_EVB_DEV_INFO",                 // 93
    "DID_INFIELD_CAL",                  // 94 
    "DID_REFERENCE_IMU",                // 95 
    "DID_IMUS_RAW",                     // 96 
    "DID_IMU_RAW",                      // 97 
    "DID_FIRMWARE_UPDATE",              // 98 
    "DID_RUNTIME_PROFILER",             // 99 
    "DID_CAL_TEMP_COMP_GYR",            // 100
    "DID_CAL_TEMP_COMP_ACC",            // 101
    "DID_CAL_TEMP_COMP_MAG",            // 102
    "DID_CAL_MOTION_GYR",               // 103
    "DID_CAL_MOTION_ACC",               // 104
    "DID_CAL_MOTION_MAG",               // 105
    "DID_EXT_AIDING_POS",               // 106
    "DID_EXT_AIDING_VEL",               // 107
    "DID_EXT_AIDING_SPEED",             // 108
    "DID_EXT_AIDING_DIR_SPEED",         // 109
    "DID_EXT_AIDING_HEADING",           // 110
    "DID_EXT_AIDING_ATTITUDE",          // 111
    "DID_EXT_IMU",                      // 112
    "DID_EXT_AIDING_PIMU",              // 113
    "UNUSED_114",                       // 114
    "UNUSED_115",                       // 115
    "DID_MAG_CAL_COVERAGE",             // 116
    "DID_GNSS1_STATUS",                 // 117
    "DID_GNSS2_STATUS",                 // 118
    "DID_EVENT",                        // 119
    "DID_GPX_DEV_INFO",                 // 120
    "DID_GPX_FLASH_CFG",                // 121
    "DID_GPX_RTOS_INFO",                // 122
    "DID_GPX_STATUS",                   // 123
    "DID_GPX_DEBUG_ARRAY",              // 124
    "DID_GPX_BIT",                      // 125
    "DID_GPX_RMC",                      // 126
    "DID_GPX_PORT_MONITOR",             // 127
    "DID_GPX_SYS_FAULT",                // 128
    "DID_CBOR",                         // 129
    "",                                 // 130
    ""                                  // 131
};

namespace
{

/** A field whose value is not in its stored units in a YAML or JSON document that carries no units marker. */
struct UnmarkedUnit
{
    uint32_t did;       //!< data set ID
    const char* field;  //!< field name
    double conversion;  //!< factor from the stored value to the document's number
};

/**
 * The units of unmarked input: existing YAML and JSON documents and "-set" strings. This table is fixed. A later change to
 * a field's display units does not change it, so that such input keeps its meaning. A field added later is not listed and
 * is read in its stored units.
 */
const UnmarkedUnit UNMARKED_UNITS[] = {
    {DID_PIMU, "theta", C_RAD2DEG},
    {DID_INS_1, "theta", C_RAD2DEG},
    {DID_SYS_PARAMS, "sensorTruePeriod", 1000000.0},
    {DID_SYS_SENSORS, "pqr", C_RAD2DEG},
    {DID_FLASH_CONFIG, "gnssMinimumElevation", C_RAD2DEG},
    {DID_FLASH_CONFIG, "insRotation", C_RAD2DEG},
    {DID_FLASH_CONFIG, "magDeclination", C_RAD2DEG},
    {DID_FLASH_CONFIG, "zeroVelRotation", C_RAD2DEG},
    {DID_MAG_CAL, "declination", C_RAD2DEG},
    {DID_IMUS, "I0.pqr", C_RAD2DEG},
    {DID_IMUS, "I1.pqr", C_RAD2DEG},
    {DID_IMUS, "I2.pqr", C_RAD2DEG},
    {DID_IMUS, "I3.pqr", C_RAD2DEG},
    {DID_IMUS, "I4.pqr", C_RAD2DEG},
    {DID_GNSS1_RTK_POS_REL, "baseToRoverHeading", C_RAD2DEG},
    {DID_GNSS1_RTK_POS_REL, "baseToRoverHeadingAcc", C_RAD2DEG},
    {DID_SENSORS_UCAL, "imu0.pqr", C_RAD2DEG},
    {DID_SENSORS_UCAL, "imu1.pqr", C_RAD2DEG},
    {DID_SENSORS_UCAL, "imu2.pqr", C_RAD2DEG},
    {DID_SENSORS_UCAL, "imu3.pqr", C_RAD2DEG},
    {DID_SENSORS_UCAL, "imu4.pqr", C_RAD2DEG},
    {DID_SENSORS_TCAL, "imu0.pqr", C_RAD2DEG},
    {DID_SENSORS_TCAL, "imu1.pqr", C_RAD2DEG},
    {DID_SENSORS_TCAL, "imu2.pqr", C_RAD2DEG},
    {DID_SENSORS_TCAL, "imu3.pqr", C_RAD2DEG},
    {DID_SENSORS_TCAL, "imu4.pqr", C_RAD2DEG},
    {DID_SCOMP, "pqr0.k", C_RAD2DEG},
    {DID_SCOMP, "pqr0.lpfLsb", C_RAD2DEG},
    {DID_SCOMP, "pqr1.k", C_RAD2DEG},
    {DID_SCOMP, "pqr1.lpfLsb", C_RAD2DEG},
    {DID_SCOMP, "pqr2.k", C_RAD2DEG},
    {DID_SCOMP, "pqr2.lpfLsb", C_RAD2DEG},
    {DID_SCOMP, "pqr3.k", C_RAD2DEG},
    {DID_SCOMP, "pqr3.lpfLsb", C_RAD2DEG},
    {DID_SCOMP, "pqr4.k", C_RAD2DEG},
    {DID_SCOMP, "pqr4.lpfLsb", C_RAD2DEG},
    {DID_SCOMP, "referenceImu.pqr", C_RAD2DEG},
    {DID_SENSORS_MCAL, "imu0.pqr", C_RAD2DEG},
    {DID_SENSORS_MCAL, "imu1.pqr", C_RAD2DEG},
    {DID_SENSORS_MCAL, "imu2.pqr", C_RAD2DEG},
    {DID_SENSORS_MCAL, "imu3.pqr", C_RAD2DEG},
    {DID_SENSORS_MCAL, "imu4.pqr", C_RAD2DEG},
    {DID_INL2_STATES, "biasPqr", C_RAD2DEG},
    {DID_INL2_STATES, "magDec", C_RAD2DEG},
    {DID_INL2_STATES, "magInc", C_RAD2DEG},
    {DID_IMUS_UNCAL, "I0.pqr", C_RAD2DEG},
    {DID_IMUS_UNCAL, "I1.pqr", C_RAD2DEG},
    {DID_IMUS_UNCAL, "I2.pqr", C_RAD2DEG},
    {DID_IMUS_UNCAL, "I3.pqr", C_RAD2DEG},
    {DID_IMUS_UNCAL, "I4.pqr", C_RAD2DEG},
    {DID_IMU, "pqr", C_RAD2DEG},
    {DID_INL2_MAG_OBS_INFO, "insHdg", C_RAD2DEG},
    {DID_INL2_MAG_OBS_INFO, "magHdg", C_RAD2DEG},
    {DID_INL2_MAG_OBS_INFO, "magHdgOffset", C_RAD2DEG},
    {DID_INL2_MAG_OBS_INFO, "magInsHdgDelta", C_RAD2DEG},
    {DID_REFERENCE_PIMU, "theta", C_RAD2DEG},
    {DID_BIT, "pqr", C_RAD2DEG},
    {DID_BIT, "pqrSigma", C_RAD2DEG},
    {DID_BIT, "tcPqrBias", C_RAD2DEG},
    {DID_BIT, "tcPqrLinearity", C_RAD2DEG},
    {DID_BIT, "tcPqrSlope", C_RAD2DEG},
    {DID_INL2_NED_SIGMA, "StdAttNed", C_RAD2DEG},
    {DID_INL2_NED_SIGMA, "StdGyrBias", C_RAD2DEG},
    {DID_INL2_NED_SIGMA, "StdMagDeclination", C_RAD2DEG},
    {DID_WHEEL_ENCODER, "omega_l", C_RAD2DEG},
    {DID_WHEEL_ENCODER, "omega_r", C_RAD2DEG},
    {DID_WHEEL_ENCODER, "theta_l", C_RAD2DEG},
    {DID_WHEEL_ENCODER, "theta_r", C_RAD2DEG},
    {DID_IMU_MAG, "pqr", C_RAD2DEG},
    {DID_PIMU_MAG, "theta", C_RAD2DEG},
    {DID_GNSS2_RTK_CMP_REL, "baseToRoverHeading", C_RAD2DEG},
    {DID_GNSS2_RTK_CMP_REL, "baseToRoverHeadingAcc", C_RAD2DEG},
    {DID_INFIELD_CAL, "calData0.down.yaw", C_RAD2DEG},
    {DID_INFIELD_CAL, "calData0.up.yaw", C_RAD2DEG},
    {DID_INFIELD_CAL, "calData1.down.yaw", C_RAD2DEG},
    {DID_INFIELD_CAL, "calData1.up.yaw", C_RAD2DEG},
    {DID_INFIELD_CAL, "calData2.down.yaw", C_RAD2DEG},
    {DID_INFIELD_CAL, "calData2.up.yaw", C_RAD2DEG},
    {DID_INFIELD_CAL, "imu0.pqr", C_RAD2DEG},
    {DID_INFIELD_CAL, "imu1.pqr", C_RAD2DEG},
    {DID_INFIELD_CAL, "imu2.pqr", C_RAD2DEG},
    {DID_INFIELD_CAL, "imu3.pqr", C_RAD2DEG},
    {DID_INFIELD_CAL, "imu4.pqr", C_RAD2DEG},
    {DID_REFERENCE_IMU, "pqr", C_RAD2DEG},
    {DID_IMUS_RAW, "I0.pqr", C_RAD2DEG},
    {DID_IMUS_RAW, "I1.pqr", C_RAD2DEG},
    {DID_IMUS_RAW, "I2.pqr", C_RAD2DEG},
    {DID_IMUS_RAW, "I3.pqr", C_RAD2DEG},
    {DID_IMUS_RAW, "I4.pqr", C_RAD2DEG},
    {DID_IMU_RAW, "pqr", C_RAD2DEG},
    {DID_EXT_AIDING_HEADING, "heading", C_RAD2DEG},
    {DID_EXT_IMU, "pqr", C_RAD2DEG},
    {DID_EXT_AIDING_PIMU, "theta", C_RAD2DEG},
    {DID_GPX_FLASH_CFG, "gnssMinimumElevation", C_RAD2DEG},
};

/**
 * @brief The quantity a unit measures, for the units a preference can convert between.
 * @param units  unit name as the registry writes it
 * @return "angle" or "angular rate", or an empty string for a unit no preference converts
 */
std::string unitQuantity(const std::string& units)
{
    if (units == "rad" || units == "deg") return "angle";
    if (units == "rad/s" || units == "deg/s") return "angular rate";
    return "";
}

/**
 * @brief The factor that converts a stored value to the units it is shown in.
 * @param from  stored units
 * @param to    shown units, of the same quantity
 * @return the factor, 1 when the units are the same
 */
double unitConversion(const std::string& from, const std::string& to)
{
    if (from == to) return 1.0;
    bool fromRadians = from.compare(0, 3, "rad") == 0;
    return fromRadians ? C_RAD2DEG : C_DEG2RAD;
}

/**
 * @brief The units a value is shown in when the registry names none: angles and angular rates in degrees.
 * @param wireUnits  stored units
 * @return the display units
 */
std::string defaultDisplayUnits(const std::string& wireUnits)
{
    if (wireUnits == "rad") return "deg";
    if (wireUnits == "rad/s") return "deg/s";
    return wireUnits;
}

/**
 * @brief The text that labels a unit.
 * @param units  unit name as the registry writes it
 * @return the label, which differs from the name only for degrees
 */
std::string unitLabel(const std::string& units) { return units == "deg" ? std::string(SYM_DEG) : units; }

/**
 * @brief The data set IDs the registry describes members of.
 */
constexpr uint32_t REGISTRY_DIDS[] = {DID_FLASH_CONFIG, DID_GPX_FLASH_CFG, DID_CAN_CONFIG};

/**
 * @brief The presentation of a key a struct member holds.
 * @param key  the key, as the member table names it
 * @return its metadata, or nullptr if the registry has no such key
 */
const cbor_field_meta_t* keyMeta(const cbor_member_key_t& key)
{
    const cbor_domain_meta_t* domain = cbor_registry_domain_meta(key.domain);
    return (domain && key.field < domain->fieldCount) ? &domain->fields[key.field] : nullptr;
}

/**
 * @brief Gives one field the description, units, conversion and display flags of the keys it holds.
 *
 * A member held by one key, or by one key per element, is presented as its keys are. A member that has text of its own,
 * such as a packed bit field, is presented with that text instead.
 *
 * @param info    the field
 * @param member  the struct member the field is
 */
void applyMemberMetadata(data_info_t& info, const cbor_member_t& member)
{
    size_t elements = info.arraySize ? info.arraySize : 1;
    std::vector<std::string> docs, units;
    const cbor_field_meta_t* first = nullptr;

    for (size_t e = 0; e < elements; e++)
    {
        const cbor_field_meta_t* meta = member.text;
        if (!meta && member.keyCount) meta = keyMeta(member.keys[e < member.keyCount ? e : member.keyCount - 1u]);
        if (!meta) return;
        if (!first) first = meta;

        const cbor_meta_elements_t* each = meta->elements;
        auto element = [e](const char* const* list, size_t count) { return std::string(list[e < count ? e : count - 1u]); };
        std::string doc = (each && each->docCount) ? element(each->docs, each->docCount) : std::string(meta->doc ? meta->doc : "");
        if (each && each->prefixCount) doc = element(each->prefixes, each->prefixCount) + " " + doc;
        if (each && each->suffixCount) doc += " " + element(each->suffixes, each->suffixCount);
        docs.push_back(doc);
        if (each && each->unitCount)
            units.push_back(element(each->units, each->unitCount));
        else if (meta->units)
            units.push_back(meta->units);
    }

    info.description = docs;
    if (!units.empty())
    {
        info.wireUnits = units.front();
        info.registryDisplayUnits = first->displayUnits ? first->displayUnits : defaultDisplayUnits(info.wireUnits);
        info.conversion = unitConversion(info.wireUnits, info.registryDisplayUnits);
        info.units.clear();
        for (const std::string& unit : units) info.units.push_back(unitLabel(unit == info.wireUnits ? info.registryDisplayUnits : unit));
    }

    uint32_t flags = 0;
    if (first->flags & CBOR_FIELD_HEX) flags |= DATA_FLAGS_DISPLAY_HEX;
    if (first->flags & CBOR_FIELD_READ_ONLY) flags |= DATA_FLAGS_READ_ONLY;
    if (first->decimals >= 0) flags |= static_cast<uint32_t>(first->decimals + 1);  // DATA_FLAGS_FIXED_DECIMAL_n is n + 1
    info.flags = static_cast<eDataFlags>(flags);
    info.lockUnits = (first->flags & CBOR_FIELD_LOCK_UNITS) != 0;
}

/**
 * @brief Presents each field of a data set that holds CBOR keys as those keys are presented. A field that holds none keeps
 *        what its mapping declares.
 * @param dataSet  the populated data set
 * @param did      its data set ID
 */
void applyRegistryMetadata(data_set_t& dataSet, uint32_t did)
{
    size_t count = 0;
    const cbor_member_t* members = cbor_registry_members(did, &count);

    for (auto& entry : dataSet.nameToInfo)
    {
        data_info_t& info = entry.second;
        for (size_t i = 0; i < count; i++)
        {
            if (members[i].offset != info.offset || members[i].size != info.size) continue;
            applyMemberMetadata(info, members[i]);
            break;
        }
    }
}

/**
 * @brief Shows one field in the given units, or in the registry's units.
 * @param info       a field whose stored units the registry records, and whose units no lock holds
 * @param preferred  preferred units of the field's quantity, or an empty string for none
 */
void applyUnitPreference(data_info_t& info, const std::string& preferred)
{
    std::string shown = preferred.empty() ? info.registryDisplayUnits : preferred;
    info.conversion = unitConversion(info.wireUnits, shown);
    for (std::string& label : info.units) label = unitLabel(shown);
}

}  // namespace

cISDataMappings::cISDataMappings()
{
    for (eDataIDs i=0; i<DID_COUNT; i++)
    {   // Init to zero
        m_data_set[i] = {};
    }

    // CONFIG
    PopulateMapNvmFlashCfg(m_data_set, DID_FLASH_CONFIG);
    PopulateMapGpxFlashCfg(m_data_set, DID_GPX_FLASH_CFG);

    // DEBUG
    PopulateMapDebugString(m_data_set, DID_DEBUG_STRING);
    PopulateMapDebugArray(m_data_set, DID_DEBUG_ARRAY);
    PopulateMapDebugArray(m_data_set, DID_GPX_DEBUG_ARRAY);
    // PopulateMapDiagMsg(m_data_set, DID_DIAGNOSTIC_MESSAGE);

    // SOLUTION
    PopulateMapIns1(m_data_set, DID_INS_1);
    PopulateMapIns2(m_data_set, DID_INS_2);
    PopulateMapIns3(m_data_set, DID_INS_3);
    PopulateMapIns4(m_data_set, DID_INS_4);
    PopulateMapSysParams(m_data_set, DID_SYS_PARAMS);

    // EKF
    PopulateMapInl2States(m_data_set, DID_INL2_STATES);
    PopulateMapInl2NedSigma(m_data_set, DID_INL2_NED_SIGMA);
    PopulateMapInl2MagObsInfo(m_data_set, DID_INL2_MAG_OBS_INFO);
    PopulateMapRosCovariancePoseTwist(m_data_set, DID_ROS_COVARIANCE_POSE_TWIST);
    
    // SENSORS
    PopulateMapPimu(m_data_set, DID_PIMU, "Preintegrated IMU.");
    PopulateMapImu(m_data_set, DID_IMU, "IMU data down-sampled from IMU rate to navigation rate.");
    PopulateMapImu(m_data_set, DID_IMU_RAW, "IMU data averaged from DID_IMUS_RAW.");
    PopulateMapImus(m_data_set, DID_IMUS_RAW, "5 IMU data calibrated from DID_IMUS_UNCAL.");
    PopulateMapImus(m_data_set, DID_IMUS_UNCAL, "5 IMU data directly from sensor (uncalibrated).");

    PopulateMapImus(m_data_set, DID_IMUS, "5 IMU data down-sampled from IMU rate to navigation rate.");

    PopulateMapImu(m_data_set, DID_REFERENCE_IMU, "Reference IMU.");
    PopulateMapPimu(m_data_set, DID_REFERENCE_PIMU, "Reference PIMU.");
    PopulateMapMagnetometer(m_data_set, DID_REFERENCE_MAGNETOMETER);

    PopulateMapMagnetometer(m_data_set, DID_MAGNETOMETER);
    PopulateMapBarometer(m_data_set, DID_BAROMETER);
    PopulateMapWheelEncoder(m_data_set, DID_WHEEL_ENCODER);
    PopulateMapExtAidingPos(m_data_set, DID_EXT_AIDING_POS);
    PopulateMapExtAidingVel(m_data_set, DID_EXT_AIDING_VEL);
    PopulateMapExtAidingSpeed(m_data_set, DID_EXT_AIDING_SPEED);
    PopulateMapExtAidingDirSpeed(m_data_set, DID_EXT_AIDING_DIR_SPEED);
    PopulateMapExtAidingHeading(m_data_set, DID_EXT_AIDING_HEADING);
    PopulateMapExtAidingAttitude(m_data_set, DID_EXT_AIDING_ATTITUDE);
    PopulateMapImu(m_data_set, DID_EXT_IMU, "External IMU.");
    PopulateMapPimu(m_data_set, DID_EXT_AIDING_PIMU, "External preintegrated IMU. Not implemented: the INS/EKF does not use it.");

    PopulateMapGnssPos(m_data_set, DID_GNSS1_RTK_POS);
    PopulateMapGnssRtkRel(m_data_set, DID_GNSS1_RTK_POS_REL);
    PopulateMapGnssRtkMisc(m_data_set, DID_GNSS1_RTK_POS_MISC);
    PopulateMapGnssRtkRel(m_data_set, DID_GNSS2_RTK_CMP_REL);
    PopulateMapGnssRtkMisc(m_data_set, DID_GNSS2_RTK_CMP_MISC);

    PopulateMapGnssPos(m_data_set, DID_GNSS1_POS);
    PopulateMapGnssPos(m_data_set, DID_GNSS2_POS);
    PopulateMapGnssVel(m_data_set, DID_GNSS1_VEL);
    PopulateMapGnssVel(m_data_set, DID_GNSS2_VEL);
    PopulateMapGnssPos(m_data_set, DID_GNSS1_RCVR_POS);

    // SN-8068: SAT/SIG are array-of-struct DIDs. Previously disabled ("too much data") because
    // the old flat model emitted ~300/600 entries per DID; the array-of-struct model exposes
    // each inner field once as "sat.<field>"/"sig.<field>" (6 entries/DID) and fans out across
    // satellites at plot time, keyed by PRN identity.
    PopulateMapGnssSat(m_data_set, DID_GNSS1_SAT);
    PopulateMapGnssSat(m_data_set, DID_GNSS2_SAT);
    PopulateMapGnssSig(m_data_set, DID_GNSS1_SIG);
    PopulateMapGnssSig(m_data_set, DID_GNSS2_SIG);

    PopulateMapGnssVersion(m_data_set, DID_GNSS1_VERSION);
    PopulateMapGnssVersion(m_data_set, DID_GNSS2_VERSION);
    PopulateMapGnssStatus(m_data_set, DID_GNSS1_STATUS);
    PopulateMapGnssStatus(m_data_set, DID_GNSS2_STATUS);
    PopulateMapGnssTimepulse(m_data_set, DID_GNSS1_TIMESYNC);
    PopulateMapGnssTimepulse(m_data_set, DID_GNSS2_TIMESYNC);

    PopulateMapGnssRaw(m_data_set, DID_GNSS1_RAW);
    PopulateMapGnssRaw(m_data_set, DID_GNSS2_RAW);
    PopulateMapGnssRaw(m_data_set, DID_GNSS_BASE_RAW);

    PopulateMapStrobeInTime(m_data_set, DID_STROBE_IN_TIME);
    PopulateMapSysSensors(m_data_set, DID_SYS_SENSORS);
    PopulateMapSensorsADC(m_data_set, DID_SENSORS_ADC);
    PopulateMapSensorsADC(m_data_set, DID_SENSORS_ADC_SIGMA);

    PopulateMapPimuMag(m_data_set, DID_PIMU_MAG);
    PopulateMapImuMag(m_data_set, DID_IMU_MAG);

    // CALIBRATION
    PopulateMapMagCal(m_data_set, DID_MAG_CAL);
    PopulateMapMagCalCoverage(m_data_set, DID_MAG_CAL_COVERAGE);
    PopulateMapInfieldCal(m_data_set, DID_INFIELD_CAL);
    PopulateMapGroundVehicle(m_data_set, DID_GROUND_VEHICLE);
    
    // SYSTEM
    PopulateMapDeviceInfo(m_data_set, DID_DEV_INFO);
    PopulateMapDeviceInfo(m_data_set, DID_GPX_DEV_INFO);

    PopulateMapSystemCommand(       m_data_set, DID_SYS_CMD);
    PopulateMapBit(                 m_data_set, DID_BIT);
    PopulateMapGpxBit(              m_data_set, DID_GPX_BIT);
    PopulateMapGpxStatus(           m_data_set, DID_GPX_STATUS);
    PopulateMapSurveyIn(            m_data_set, DID_SURVEY_IN);
    PopulateMapRtosInfo(            m_data_set, DID_RTOS_INFO);
    PopulateMapGpxRtosInfo(         m_data_set, DID_GPX_RTOS_INFO);
    PopulateMapSystemFault(         m_data_set, DID_SYS_FAULT);
    PopulateMapGpxSystemFault(      m_data_set, DID_GPX_SYS_FAULT);
    PopulateMapCbor(                m_data_set, DID_CBOR);
    PopulateMapISBTimepulse(        m_data_set, DID_TIMEPULSE);

    // COMMUNICATIONS
    PopulateMapPortMonitor(m_data_set, DID_PORT_MONITOR);
    PopulateMapPortMonitor(m_data_set, DID_GPX_PORT_MONITOR);
    PopulateMapNmeaMsgs(m_data_set, DID_NMEA_BCAST_PERIOD);
    PopulateMapCanConfig(m_data_set, DID_CAN_CONFIG);
    PopulateMapCanFdConfig(m_data_set, DID_CANFD_CONFIG);
    PopulateMapRmc(m_data_set, DID_RMC);
    PopulateMapRmc(m_data_set, DID_GPX_RMC);
    PopulateMapISEvent(m_data_set, DID_EVENT);

    // EVB
    PopulateMapEvbStatus(m_data_set, DID_EVB_STATUS);
    PopulateMapEvbFlashCfg(m_data_set, DID_EVB_FLASH_CFG);
    PopulateMapDebugArray(m_data_set, DID_EVB_DEBUG_ARRAY);
    // PopulateMapEvbRtosInfo(m_data_set, DID_EVB_RTOS_INFO);
    PopulateMapDeviceInfo(m_data_set, DID_EVB_DEV_INFO);

    // MANUFACTURING
    PopulateMapManufacturingInfo(   m_data_set, DID_MANUFACTURING_INFO);
    PopulateMapSensorsWTemp(        m_data_set, DID_SENSORS_UCAL);
    PopulateMapSensorsWTemp(        m_data_set, DID_SENSORS_TCAL);
    PopulateMapSensorsWTemp(        m_data_set, DID_SENSORS_MCAL);
    PopulateMapSensors(             m_data_set, DID_SENSORS_TC_BIAS);
    PopulateMapSensorSCalInfo(       m_data_set, DID_CAL_SC);
    PopulateMapSensorTCalGyrGroup(   m_data_set, DID_CAL_TEMP_COMP_GYR);
    PopulateMapSensorTCalAccGroup(   m_data_set, DID_CAL_TEMP_COMP_ACC);
    PopulateMapSensorTCalMagGroup(   m_data_set, DID_CAL_TEMP_COMP_MAG);
    PopulateMapSensorMCalGyrGroup(   m_data_set, DID_CAL_MOTION_GYR);
    PopulateMapSensorMCalAccGroup(   m_data_set, DID_CAL_MOTION_ACC);
    PopulateMapSensorMCalMagGroup(   m_data_set, DID_CAL_MOTION_MAG);
    PopulateMapSensorCompensation(   m_data_set, DID_SCOMP);

    // This must come last
    for (uint32_t did = 0; did < DID_COUNT; did++)
    {
        PopulateMapTimestampField(m_data_set, did);
    }

    for (uint32_t did : REGISTRY_DIDS) applyRegistryMetadata(m_data_set[did], did);
}

data_set_t* cISDataMappings::DataSet(uint32_t did)
{
    if (did >= DID_COUNT)
    {
        return NULL;
    }

#if PLATFORM_IS_EMBEDDED
    if (s_map == NULLPTR)
    {
        s_map = new cISDataMappings();
    }
#else
    if (s_map == nullptr)
    {
        s_map = new cISDataMappings();
    }
#endif

    return &(s_map->m_data_set[did]);
}

const char* cISDataMappings::DataName(uint32_t did)
{
    STATIC_ASSERT(_ARRAY_ELEMENT_COUNT(m_dataIdNames) == DID_COUNT);
    if (did >= DID_COUNT)
    {
        return "unknown";
    }

    return m_dataIdNames[did];
}

uint32_t cISDataMappings::Did(string s)
{
    // Try to use DID numbers
    uint32_t did = strtol(s.c_str(), NULL, 10);

    if (did <= DID_NULL || did >= DID_COUNT)
    {   // Number is invalid.  Use DID name.
        string name = s;
        std::string::size_type pos = s.find('=');
        if (pos != std::string::npos)
        {   // Remove equal sign
            name = s.substr(0, pos);
        }
        did = cISDataMappings::NameToDid(name);
        return did;
    }

    if (did > DID_NULL && did < DID_COUNT)
    {
        return did;         // Valid DID
    }
    else
    {
        return DID_NULL;    // Invalid DID
    }
}

uint32_t cISDataMappings::NameToDid(string name)
{
    for (eDataIDs did = 0; did < DID_COUNT; did++)
    {
        if (strcmp(name.c_str(), m_dataIdNames[did]) == 0)
        {   // Found match
            return did;
        }
    }

    return 0;
}

uint32_t cISDataMappings::DataSize(uint32_t did)
{
    data_set_t* ds = DataSet(did);
    if (!ds) { return 0; }
    return ds->size;
}

const map_name_to_info_t* cISDataMappings::NameToInfoMap(uint32_t did)
{
    data_set_t* ds = DataSet(did);
    if (!ds) { return NULLPTR; }
    return &(ds->nameToInfo);
}

namespace
{
/** A field renamed without changing its meaning, so saved data under the former name maps onto it */
struct FormerFieldName
{
    uint32_t    did;
    const char* former;
    const char* current;
};

const FormerFieldName FORMER_FIELD_NAMES[] =
{
    { DID_SYS_PARAMS, "imuSamplePeriodMs", "sampleTaskPeriodMs" },
};
}

std::string cISDataMappings::CurrentFieldName(uint32_t did, const std::string& name)
{
    const sCaseInsensitiveCompare less;
    for (const FormerFieldName& f : FORMER_FIELD_NAMES)
    {
        if (f.did == did && !less(name, f.former) && !less(f.former, name))
        {
            return f.current;
        }
    }
    return name;
}

const map_index_to_info_t* cISDataMappings::IndexToInfoMap(uint32_t did)
{
    data_set_t* ds = DataSet(did);
    if (!ds) { return NULLPTR; }
    return &(ds->indexToInfo);
}

const data_info_t* cISDataMappings::ElementToInfo(uint32_t did, uint32_t element, uint32_t &arrayIndex)
{
    data_set_t* ds = DataSet(did);
    if (!ds) { return NULLPTR; }
    if (ds->elementToInfo.find(element) == ds->elementToInfo.end()) { return NULLPTR; }
    arrayIndex = ds->elementToArraySize[element];
    return ds->elementToInfo[element];
}

uint32_t cISDataMappings::ElementCount(uint32_t did)
{
    data_set_t* ds = DataSet(did);
    if (!ds) { return 0; }
    return ds->elementCount;
}

uint32_t cISDataMappings::DefaultPeriodMultiple(uint32_t did)
{
    switch (did)
    {
    case DID_DEV_INFO:
    case DID_GNSS1_VERSION:
    case DID_GNSS2_VERSION:
    case DID_GNSS1_STATUS:
    case DID_GNSS2_STATUS:
    case DID_GNSS1_TIMESYNC:
    case DID_GNSS2_TIMESYNC:
    case DID_SYS_SENSORS:
    case DID_SENSORS_ADC:
    case DID_SENSORS_ADC_SIGMA:
    case DID_SENSORS_TC_BIAS:
    case DID_SENSORS_UCAL:
    case DID_SENSORS_TCAL:
    case DID_SENSORS_MCAL:
    case DID_SCOMP:
    case DID_HDW_PARAMS:
    case DID_SYS_PARAMS:
    case DID_NVR_MANAGE_USERPAGE:
    case DID_NVR_USERPAGE_SN:
    case DID_NVR_USERPAGE_G0:
    case DID_NVR_USERPAGE_G1:
    case DID_FLASH_CONFIG:
    case DID_CAL_SC:
    case DID_CAL_TEMP_COMP_GYR:
    case DID_CAL_TEMP_COMP_ACC:
    case DID_CAL_TEMP_COMP_MAG:
    case DID_CAL_MOTION_GYR:
    case DID_CAL_MOTION_ACC:
    case DID_CAL_MOTION_MAG:
    case DID_RTOS_INFO:
    case DID_SYS_CMD:
    case DID_NMEA_BCAST_PERIOD:
    case DID_RMC:
    case DID_DEBUG_STRING:
    case DID_DEBUG_ARRAY:
    case DID_MAG_CAL:
    case DID_COMMUNICATIONS_LOOPBACK:
    case DID_BIT:
    case DID_WHEEL_ENCODER:
    case DID_SYS_FAULT:
    case DID_SURVEY_IN:
    case DID_PORT_MONITOR:
    case DID_CAN_CONFIG:
    case DID_CANFD_CONFIG:
    case DID_INFIELD_CAL:
    case DID_REFERENCE_IMU:
    case DID_REFERENCE_PIMU:
    case DID_REFERENCE_MAGNETOMETER:
    case DID_RUNTIME_PROFILER:
    case DID_INL2_COVARIANCE_LD:
    case DID_INL2_STATUS:
    case DID_INL2_MISC:
    case DID_INL2_STATES:
    case DID_ROS_COVARIANCE_POSE_TWIST:
    case DID_INL2_MAG_OBS_INFO:
    case DID_GPX_DEV_INFO:
    case DID_GPX_FLASH_CFG:
    case DID_GPX_RTOS_INFO:
    case DID_GPX_STATUS:
    case DID_GPX_DEBUG_ARRAY:
    case DID_GPX_BIT:
    case DID_GPX_RMC:
    case DID_GPX_PORT_MONITOR:
        return 100;     // (100ms, 10 Hz)

    default:    // DIDs not listed above should be 1.  This includes DIDs that use RMC.
        return 1;
    }
}


bool cISDataMappings::StringToData(const char* stringBuffer, int stringLength, const p_data_hdr_t* hdr, uint8_t* datasetBuffer, const data_info_t& info, unsigned int arrayIndex, bool json, bool useConversion)
{
    const uint8_t* ptr = FieldData(info, arrayIndex, hdr, datasetBuffer);
    if (ptr == NULL)
    {
        return false;
    }

#if 1   // Use display type
    int radix = (info.flags&DATA_FLAGS_DISPLAY_HEX ? 16 : 10);
#else   // Hex if first two characters are 0x
    int radix = ((stringBuffer[0] == '0' && stringBuffer[1] == 'x') == 0 ? 16 : 10);
#endif

    double conversion = useConversion ? info.conversion : 1.0;      // When useConversion is false, don't convert units.  Used for CSV logs. (WHJ)

    return StringToVariable(stringBuffer, stringLength, ptr, info.type, info.size, radix, conversion, json);
}

bool cISDataMappings::StringToVariable(const char* stringBuffer, int stringLength, const uint8_t* dataBuffer, eDataType dataType, uint32_t dataSize, int radix, double conversion, bool json)
{
    // Reset errno before calling strtol/strtoul/strtod.  There are cases in which it only gets set and not reset.
    errno = 0;

    float valuef32;
    double valuef64;
    switch (dataType)
    {
    case DATA_TYPE_INT8:
        protectUnalignedAssign<int8_t>((void*)dataBuffer, (int8_t)strtol(stringBuffer, NULL, radix));
        break;

    case DATA_TYPE_INT16:
        protectUnalignedAssign<int16_t>((void*)dataBuffer, (int16_t)strtol(stringBuffer, NULL, radix));
        break;

    case DATA_TYPE_INT32:
        protectUnalignedAssign<int32_t>((void*)dataBuffer, (int32_t)strtol(stringBuffer, NULL, radix));
        break;

    case DATA_TYPE_UINT8:
        protectUnalignedAssign<uint8_t>((void*)dataBuffer, (uint8_t)strtoul(stringBuffer, NULL, radix));
        break;

    case DATA_TYPE_UINT16:
        protectUnalignedAssign<uint16_t>((void*)dataBuffer, (uint16_t)strtoul(stringBuffer, NULL, radix));
        break;

    case DATA_TYPE_UINT32:
        protectUnalignedAssign<uint32_t>((void*)dataBuffer, (uint32_t)strtoul(stringBuffer, NULL, radix));
        break;

    case DATA_TYPE_INT64:
        protectUnalignedAssign<int64_t>((void*)dataBuffer, (int64_t)strtoll(stringBuffer, NULL, radix));
        break;

    case DATA_TYPE_UINT64:
        protectUnalignedAssign<uint64_t>((void*)dataBuffer, (uint64_t)strtoull(stringBuffer, NULL, radix));
        break;

    case DATA_TYPE_F32:
        protectUnalignedAssign<float>(&valuef32, (float)strtod(stringBuffer, NULL));
        (*(float*)dataBuffer) = static_cast<float>(valuef32 / conversion);
        break;

    case DATA_TYPE_F64:
        protectUnalignedAssign<double>(&valuef64, (double)strtod(stringBuffer, NULL));
        (*(double*)dataBuffer) = valuef64 / conversion;
        break;

    case DATA_TYPE_STRING:
    {
        string s2(stringBuffer);
        if (json)
        {
            char c;
            bool escaped = false;
            for (size_t i = 0; i < s2.size(); i++)
            {
                c = s2[i];
                if (c == '\\')
                {
                    if (!escaped)
                    {
                        escaped = true;
                        s2.erase(i);
                        continue;
                    }
                }
                escaped = false;
            }
            s2 = stringBuffer;
        }
        else
        {
            s2.erase(std::remove(s2.begin(), s2.end(), '"'), s2.end());
        }
        // ensure string fits with null terminator
        s2.resize(dataSize - 1);
        memcpy((void*)dataBuffer, s2.data(), s2.length());
        memset((uint8_t*)dataBuffer + s2.length(), 0, dataSize - s2.length());
    } break;

    case DATA_TYPE_BINARY:
    {
        // convert hex data back to binary
        size_t len = _MIN(1020, stringLength);
        len -= (len % 2);
        uint8_t* ptr2 = (uint8_t*)dataBuffer;
        for (size_t i = 0; i != len; i += 2)
        {
            *ptr2 = (getHexValue(stringBuffer[i + 1]) << 4) | getHexValue(stringBuffer[i + 2]);
        }
    } break;

    default:
        return false;
    }

    return true;
}


bool cISDataMappings::DataToString(const data_info_t& info, const p_data_hdr_t* hdr, const uint8_t* datasetBuffer, data_mapping_string_t stringBuffer, unsigned int arrayIndex, bool json, bool useConversion)
{
    const uint8_t* ptr = FieldData(info, arrayIndex, hdr, datasetBuffer);
    if (ptr == NULL)
    {
        // pick a default string
        if (info.type == DATA_TYPE_STRING)
        {
            stringBuffer[0] = '"';
            stringBuffer[1] = '"';
            stringBuffer[2] = '\0';
        }
        else if (info.type == DATA_TYPE_BINARY)
        {
            if (json)
            {
                stringBuffer[0] = '"';
                stringBuffer[1] = '"';
                stringBuffer[2] = '\0';
            }
            else
            {
                stringBuffer[0] = '\0';
            }
        }
        else
        {
            stringBuffer[0] = '0';
            stringBuffer[1] = '\0';
        }
        return false;
    }

    double conversion = info.conversion;
    uint32_t flags = (uint32_t)info.flags;
    if (!useConversion)
    {   // Don't convert units or reduce precision.  Used for CSV logs. (WHJ)
        conversion = 1.0;
        flags &= (~DATA_FLAGS_FIXED_DECIMAL_MASK);
    }

    return VariableToString(info.type, (eDataFlags)flags, ptr, info.size, stringBuffer, conversion, json);
}


bool cISDataMappings::VariableToString(eDataType dataType, eDataFlags dataFlags, const uint8_t* dataBuffer, uint32_t dataSize, data_mapping_string_t stringBuffer, double conversion, bool json)
{
    int precision;
    float valuef32;
    double valuef64;
    switch (dataType)
    {
    case DATA_TYPE_INT8:
        if (dataFlags & DATA_FLAGS_DISPLAY_HEX) SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "0x%02X", *(int8_t*)dataBuffer);
        else                                    SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%d", (int)*(int8_t*)dataBuffer);
        break;
    case DATA_TYPE_UINT8:
        if (dataFlags & DATA_FLAGS_DISPLAY_HEX) SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "0x%02X", *(uint8_t*)dataBuffer);
        else                                    SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%u", (unsigned int)*(uint8_t*)dataBuffer);
        break;
    case DATA_TYPE_INT16:
        if (dataFlags & DATA_FLAGS_DISPLAY_HEX) SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "0x%04X", *(int16_t*)dataBuffer);
        else                                    SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%d", (int)*(int16_t*)dataBuffer);
        break;
    case DATA_TYPE_UINT16:
        if (dataFlags & DATA_FLAGS_DISPLAY_HEX) SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "0x%04X", *(uint16_t*)dataBuffer);
        else                                    SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%u", (unsigned int)*(uint16_t*)dataBuffer);
        break;
    case DATA_TYPE_INT32:
        if (dataFlags & DATA_FLAGS_DISPLAY_HEX) SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "0x%08X", *(int32_t*)dataBuffer);
        else                                    SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%d", (int)*(int32_t*)dataBuffer);
        break;
    case DATA_TYPE_UINT32:
        if (dataFlags & DATA_FLAGS_DISPLAY_HEX) SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "0x%08X", *(uint32_t*)dataBuffer);
        else                                    SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%u", (unsigned int)*(uint32_t*)dataBuffer);
        break;
    case DATA_TYPE_INT64:
        if (dataFlags & DATA_FLAGS_DISPLAY_HEX) SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "0x%016llX", (long long)*(uint64_t*)dataBuffer);
        else                                    SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%lld", (long long)*(int64_t*)dataBuffer);
        break;
    case DATA_TYPE_UINT64:
        if (dataFlags & DATA_FLAGS_DISPLAY_HEX) SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "0x%016llX", (unsigned long long)*(uint64_t*)dataBuffer);
        else                                    SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%llu", (unsigned long long)*(uint64_t*)dataBuffer);
        break;
    case DATA_TYPE_F32:
        precision = (dataFlags&DATA_FLAGS_FIXED_DECIMAL_MASK);
        #if (defined(CPU_IS_ARM) && (CPU_ARM_VERSION <= 7))
            memcpy(&valuef32, dataBuffer, sizeof(float));
            valuef32 *= conversion;
        #else
            valuef32 = static_cast<float>((*(float *) dataBuffer) * conversion);
        #endif
        if (precision)
        {
            precision -= 1;
            SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%.*f", precision, valuef32);
        }
        else
        {
            precision -= 1;
            SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%.8g", valuef32);
        }
        break;
    case DATA_TYPE_F64:                             
        precision = (dataFlags&DATA_FLAGS_FIXED_DECIMAL_MASK);
        #if (defined(CPU_IS_ARM) && (CPU_ARM_VERSION <= 7))
            memcpy(&valuef64, dataBuffer, sizeof(double));
            valuef64 *= conversion;
        #else
            valuef64 = (*(double*)dataBuffer) * conversion;
        #endif
        if (precision)
        {   // Fixed precision
            SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%.*f", precision, valuef64);
        }
        else
        {   // Variable precision
            SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%.8g", valuef64);
        }
        break;

    case DATA_TYPE_STRING:
    {
        int n = 0;
        char* bufPtr2 = (char*)(dataBuffer);
        char* bufPtrEnd = bufPtr2 + _MIN(IS_DATA_MAPPING_MAX_STRING_LENGTH, dataSize) - 1;
        for (; bufPtr2 < bufPtrEnd && *bufPtr2 != '\0'; bufPtr2++)
        {
            if (json)
            {
                if (IS_JSON_ESCAPE_CHAR(*bufPtr2))
                {
                    if (bufPtr2 < bufPtrEnd - 1)
                    {
                        stringBuffer[n++] = '\\';
                    }
                    else
                    {
                        break;
                    }
                }
            }
            stringBuffer[n++] = *bufPtr2;
        }
        stringBuffer[n++] = '\0';
    } break;

    case DATA_TYPE_BINARY:
    {
        size_t hexIndex = 1;
        if (json)
        {
            stringBuffer[0] = '"';
        }
        // convert to hex
        const unsigned char* hexTable = getHexLookupTable();
        for (size_t i = 0; i < dataSize; i++)
        {
            stringBuffer[hexIndex++] = hexTable[0x0F & (dataBuffer[i] >> 4)];
            stringBuffer[hexIndex++] = hexTable[0x0F & dataBuffer[i]];
        }
        if (json)
        {
            stringBuffer[hexIndex++] = '"';
        }
        stringBuffer[hexIndex] = '\0';
    } break;

    default:
        stringBuffer[0] = '\0';
        return false;
    }
    return true;
}

/**
 * @brief Shows every angle, or every angular rate, in the given units wherever a field's units are not locked.
 *
 * The preference applies to fields whose stored units the CBOR registry records, and overrides the units the registry
 * names for them; text is formatted and parsed in the preferred units from then on. Fixed decimal places are dropped
 * where the preference changes a field's units, so that no precision is lost. Call it at startup, before other threads
 * read the data mappings. YAML and JSON documents are not affected.
 *
 * @param units  "rad", "deg", "rad/s" or "deg/s"
 * @return true if the units can be preferred
 */
bool cISDataMappings::SetUnitPreference(const std::string& units)
{
    std::string quantity = unitQuantity(units);
    if (quantity.empty()) return false;

    for (uint32_t did : REGISTRY_DIDS)
    {
        for (auto& entry : DataSet(did)->nameToInfo)
        {
            data_info_t& info = entry.second;
            if (info.lockUnits || info.wireUnits.empty() || unitQuantity(info.wireUnits) != quantity) continue;
            uint32_t decimals = info.flags & DATA_FLAGS_FIXED_DECIMAL_MASK;
            applyUnitPreference(info, units);
            if (units != info.registryDisplayUnits && decimals) info.flags = static_cast<eDataFlags>(info.flags & ~DATA_FLAGS_FIXED_DECIMAL_MASK);
        }
    }
    return true;
}

/**
 * @brief Returns every field to the units and decimal places the CBOR registry gives it.
 */
void cISDataMappings::ClearUnitPreferences()
{
    for (uint32_t did : REGISTRY_DIDS)
    {
        applyRegistryMetadata(*DataSet(did), did);
    }
}

/**
 * @brief Formats a field's stored value, unconverted and at the precision that reads back to the same bits.
 *
 * Used for exported documents. Floating-point values take the fewest significant digits that reproduce the value;
 * other types format as DataToString() does without conversion.
 *
 * @param info           metadata of the field
 * @param hdr            packet header, NULL when datasetBuffer is the whole struct
 * @param datasetBuffer  the data
 * @param stringBuffer   receives the text
 * @param arrayIndex     element of an array field
 * @return true if success, false if the element is not in the buffer
 */
bool cISDataMappings::WireToString(const data_info_t& info, const p_data_hdr_t* hdr, const uint8_t* datasetBuffer, data_mapping_string_t stringBuffer, unsigned int arrayIndex)
{
    const uint8_t* ptr = FieldData(info, arrayIndex, hdr, datasetBuffer);
    if (ptr != NULL && info.type == DATA_TYPE_F32)
    {
        float value;
        memcpy(&value, ptr, sizeof(value));
        for (int digits = 6; digits <= 9; digits++)
        {
            SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%.*g", digits, value);
            if (strtof(stringBuffer, nullptr) == value) break;
        }
        return true;
    }
    if (ptr != NULL && info.type == DATA_TYPE_F64)
    {
        double value;
        memcpy(&value, ptr, sizeof(value));
        for (int digits = 15; digits <= 17; digits++)
        {
            SNPRINTF(stringBuffer, IS_DATA_MAPPING_MAX_STRING_LENGTH, "%.*g", digits, value);
            if (strtod(stringBuffer, nullptr) == value) break;
        }
        return true;
    }
    return DataToString(info, hdr, datasetBuffer, stringBuffer, arrayIndex, false, false);
}

/**
 * @brief The metadata to parse a value from input that carries no units marker: the field with its fixed conversion.
 * @param did   data set ID
 * @param info  metadata of the field
 * @return a copy of info whose conversion is the one unmarked input is written in
 */
data_info_t cISDataMappings::UnmarkedInputInfo(uint32_t did, const data_info_t& info)
{
    data_info_t unmarked = info;
    unmarked.conversion = 1.0;
    for (const UnmarkedUnit& unit : UNMARKED_UNITS)
    {
        if (unit.did == did && info.name == unit.field)
        {
            unmarked.conversion = unit.conversion;
            break;
        }
    }
    return unmarked;
}

#if defined(YAML_CPP_API)
bool cISDataMappings::DataToYaml(int did, const uint8_t* dataPtr, YAML::Node& output)
{
    return DataToYaml(did, dataPtr, output, YAML::Node());
}

bool cISDataMappings::DataToYaml(int did, const uint8_t* dataPtr, YAML::Node& output, const YAML::Node& filter)
{
    const auto& dataSetMap = *NameToInfoMap(did);
    data_mapping_string_t stringBuffer;
    const std::string didName = cISDataMappings::DataName(did);
    const YAML::Node didFilter = filter[didName];

    bool showAll = !filter || filter.IsNull() || !didFilter || didFilter.IsNull();
    std::set<std::string> requestedFields;

    if (!showAll && didFilter.IsMap())
    {
        for (const auto& entry : didFilter)
        {
            requestedFields.insert(entry.first.as<std::string>());
        }
    }

    YAML::Node map(YAML::NodeType::Map);

    for (const auto& entry : dataSetMap)
    {
        const data_info_t& info = entry.second;

        if (!showAll && requestedFields.find(info.name) == requestedFields.end())
        {
            continue;
        }

        if (info.arraySize > 0)
        {
            YAML::Node arr(YAML::NodeType::Sequence);
            arr.SetStyle(YAML::EmitterStyle::Flow);     // Make array display on one line
            for (unsigned int i = 0; i < info.arraySize; ++i)
            {
                if (!WireToString(info, nullptr, dataPtr, stringBuffer, i))
                {
                    return false;
                }
                arr.push_back(stringBuffer);
            }
            if (arr.size() > 0)
            {
                map[info.name] = arr;
            }
        }
        else
        {
            if (!WireToString(info, nullptr, dataPtr, stringBuffer))
            {
                return false;
            }

            map[info.name] = stringBuffer;
        }
    }

    if (map.size() > 0)
    {
        output[didName] = map;
        output[WIRE_UNITS_KEY] = WIRE_UNITS_VALUE;
        return true;
    }

    return false;
}

bool cISDataMappings::YamlToData(int did, const YAML::Node& yaml, uint8_t* dataPtr, std::vector<MemoryUsage>* usageVec)
{
    const std::string didName = std::string(cISDataMappings::DataName(did));
    const auto& dataSetMap = *NameToInfoMap(did);
    const YAML::Node& map = yaml[didName];
    bool success = false;

    if (!map || !map.IsMap()) {
        return false;
    }

    if (usageVec)
    {
        usageVec->clear();
    }

    // A marked document holds stored values; an unmarked one holds the units UnmarkedInputInfo() gives
    const YAML::Node marker = yaml[WIRE_UNITS_KEY];
    const bool wireUnits = marker.IsDefined() && !marker.IsNull();
    if (wireUnits && marker.as<std::string>() != WIRE_UNITS_VALUE)
    {
        return false;
    }

    for (const auto& kv : map)
    {
        const std::string name = kv.first.as<std::string>();
        const YAML::Node& valueNode = kv.second;

        auto it = dataSetMap.find(name);
        if (it == dataSetMap.end()) continue;

        const data_info_t info = wireUnits ? it->second : UnmarkedInputInfo(did, it->second);

        if (info.arraySize > 0)
        {
            if (!valueNode.IsSequence()) continue;

            size_t count = _MIN(static_cast<size_t>(info.arraySize), valueNode.size());
            for (size_t i = 0; i < count; ++i)
            {
                if (valueNode[i].IsNull()) continue;
                std::string valStr = valueNode[i].as<std::string>();
                // std::cout << "Parsing array " << name << "[" << i << "]: " << valStr << std::endl;
                if (!StringToData(valStr.c_str(), static_cast<int>(valStr.length()), nullptr, dataPtr, info, static_cast<unsigned int>(i), false, !wireUnits))
                {
                    return false;
                }
                if (usageVec)
                {
                    AppendMemoryUsage(*usageVec, dataPtr + info.offset + i * info.elementSize, info.elementSize);
                }
                success = true;
            }
        }
        else
        {
            std::string valStr = valueNode.as<std::string>();
            // std::cout << "Parsing " << name << ": " << valStr << std::endl;
            if (!StringToData(valStr.c_str(), static_cast<int>(valStr.length()), nullptr, dataPtr, info, 0, false, !wireUnits))
            {
                return false;
            }
            if (usageVec)
            {
                AppendMemoryUsage(*usageVec, dataPtr + info.offset, info.size);
            }
            success = true;
        }
    }

    return success;
}
#endif

void cISDataMappings::AppendMemoryUsage(std::vector<MemoryUsage>& usageVec, void* newPtr, size_t newSize)
{
    uint8_t* newPtr8 = static_cast<uint8_t*>(newPtr);
    uint8_t* newEnd = newPtr8 + newSize;

    // First, try to merge with any existing overlapping or contiguous region
    for (size_t i = 0; i < usageVec.size(); ++i)
    {
        MemoryUsage& existing = usageVec[i];
        uint8_t* existingEnd = existing.end();

        // Check for overlap or contiguous range
        if (!(newEnd < existing.ptr || newPtr8 > existingEnd))
        {
            // Expand existing range to include new range
            uint8_t* newStart = _MIN(existing.ptr, newPtr8);
            uint8_t* mergedEnd = _MAX(existingEnd, newEnd);

            existing.ptr = newStart;
            existing.size = mergedEnd - newStart;

            // Now check for any other blocks that may overlap with the new merged one
            for (size_t j = 0; j < usageVec.size(); )
            {
                if (j != i)
                {
                    MemoryUsage& other = usageVec[j];
                    if (!(existing.end() < other.ptr || existing.ptr > other.end()))
                    {
                        // Merge this block too
                        uint8_t* mergedStart = _MIN(existing.ptr, other.ptr);
                        uint8_t* mergedEnd = _MAX(existing.end(), other.end());

                        existing.ptr = mergedStart;
                        existing.size = mergedEnd - mergedStart;

                        usageVec.erase(usageVec.begin() + j);
                        if (j < i) --i;  // Adjust i if we removed an earlier element
                        continue;
                    }
                }
                ++j;
            }

            return;  // Done: merged successfully
        }
    }

    // No overlap, add as new entry
    usageVec.push_back({ newPtr8, newSize });
}

void splitStringMulti(const std::string& input, const std::string& delimiters, std::vector<std::string>& output)
{
    size_t start = input.find_first_not_of(delimiters), end = 0;
    while ((end = input.find_first_of(delimiters, start)) != std::string::npos)
    {
        output.push_back(input.substr(start, end - start));
        start = input.find_first_not_of(delimiters, end);
    }
    if (start != std::string::npos)
        output.push_back(input.substr(start));
}

bool cISDataMappings::DidBufferToString(int did, const uint8_t* dataPtr, string &output, std::string fields)
{
    std::ostringstream oss, ossHdr;
    const map_name_to_info_t& dataSetMap = *NameToInfoMap(did);
    data_mapping_string_t stringBuffer;

    // Build a map: baseFieldName → list of requested indices (-1 = entire array)
    std::map<std::string, std::set<int>> requested;
    bool showAll = fields.empty();

    if (!showAll)
    {
        std::vector<std::string> splitFields;
        splitStringMulti(fields, "\n,|", splitFields);

        for (std::string f : splitFields)
        {
            std::string base = f;
            int index = ExtractArrayIndex(base);    // base is mutated to strip [n]
            if (index >= 0)
            {
                requested[base].insert(index);      // Request specific element
            }
            else
            {
                requested[base].insert(-1);         // Special marker: request full array or scalar
            }
        }
    }

    for (const auto& entry : dataSetMap)
    {
        const data_info_t& info = entry.second;

        if (!showAll)
        {
            auto it = requested.find(info.name);
            if (it == requested.end())
            {
                continue;  // Not requested
            }

            const std::set<int>& indices = it->second;

            if (info.arraySize > 0)
            {
                if (indices.count(-1))  // Full array requested
                {
                    for (int i = 0; i < int(info.arraySize); i++)
                    {
                        if (DataToString(info, nullptr, dataPtr, stringBuffer, i))
                        {
                            oss << info.name << "[" << i << "] = " << stringBuffer << std::endl;
                        }
                    }
                }
                else
                {
                    for (int idx : indices)
                    {
                        if (idx < 0 || idx >= int(info.arraySize))
                        {
                            oss << info.name << "[" << idx << "] = <invalid index>" << std::endl;
                            continue;
                        }

                        if (DataToString(info, nullptr, dataPtr, stringBuffer, idx))
                        {
                            oss << info.name << "[" << idx << "] = " << stringBuffer << std::endl;
                        }
                    }
                }
            }
            else
            {
                if (DataToString(info, nullptr, dataPtr, stringBuffer))
                {
                    oss << info.name << " = " << stringBuffer << std::endl;
                }
            }
        }
        else
        {
            // No filtering, dump all
            if (info.arraySize > 0)
            {
                for (int i = 0; i < int(info.arraySize); i++)
                {
                    if (DataToString(info, nullptr, dataPtr, stringBuffer, i))
                    {
                        oss << info.name << "[" << i << "] = " << stringBuffer << std::endl;
                    }
                }
            }
            else
            {
                if (DataToString(info, nullptr, dataPtr, stringBuffer))
                {
                    oss << info.name << " = " << stringBuffer << std::endl;
                }
            }
        }
    }

    if (!oss.str().empty())
    {
        ossHdr << DataName(did) << " (" << did << ")" << std::endl;
        output = ossHdr.str() + oss.str();
        return true;
    }

    return false;
}

bool cISDataMappings::StringToDidBuffer(int did, const std::string& fields, uint8_t* dataPtr)
{
    const map_name_to_info_t& dataSetMap = *NameToInfoMap(did);
    if (!dataPtr || dataSetMap.empty())
    {
        return false;
    }

    bool success = false;
    std::vector<std::string> keyValues;
    splitStringMulti(fields, "\n,|", keyValues);

    for (const std::string& keyValue : keyValues)
    {
        std::vector<std::string> pair;
        splitString(keyValue, '=', pair);
        if (pair.size() != 2)
        {
            continue; // Invalid format, skip
        }

        std::string fieldName = pair[0];
        std::string value = pair[1];

        // Remove all trailing whitespace
        fieldName.erase(fieldName.find_last_not_of(" \t\n\r\f\v") + 1);
        value.erase(value.find_last_not_of(" \t\n\r\f\v") + 1);

        // Extract array index if specified (e.g. theta[1])
        int arrayIndex = ExtractArrayIndex(fieldName);

        auto it = dataSetMap.find(fieldName);
        if (it == dataSetMap.end())
        {
            // Unknown field
            continue;
        }

        const data_info_t& info = it->second;

        // Check array bounds if applicable
        if (arrayIndex >= int(info.arraySize))
        {
            if (info.arraySize > 0)
            {   // Array index out of bounds
                // cout << "Invalid array index for " << info.name << ": " << arrayIndex << std::endl;
                return false;
            }
            else
            {   // If no array size specified, default to 0
                arrayIndex = 0; 
            }
        }

        // Clean up value (optional: remove "0x" if present)
        if (value.size() > 2 && value[0] == '0' && (value[1] == 'x' || value[1] == 'X'))
        {
            value = value.substr(2);
        }

        // Write to field
        bool fieldSuccess = StringToData(
            value.c_str(), int(value.length()),
            nullptr,
            dataPtr,
            info,
            _MAX(0, arrayIndex)
        );

        success |= fieldSuccess;
    }

    return success;
}


// Return the index into an array if specified and remove from string.  i.e. `insOffset[2]` returns 2 and str is reduced to `insOffset`.
int cISDataMappings::ExtractArrayIndex(std::string& str)
{
    int arrayIndex = -1;
    size_t openBracketPos  = str.find('[');
    size_t closeBracketPos = str.find(']');

    if (openBracketPos != std::string::npos && closeBracketPos != std::string::npos && openBracketPos < closeBracketPos)
    {
        std::string indexStr = str.substr(openBracketPos + 1, closeBracketPos - openBracketPos - 1);
        arrayIndex = std::stoi(indexStr);
        str = str.substr(0, openBracketPos);  // Strip the "[n]" part from the name
    }

    return arrayIndex;
}


cISDataMappings::eTimestampDomain cISDataMappings::TimestampDomain(uint32_t did)
{
    // Built once, then a flat lookup: callers hit this once per RECORD on a log scan
    // (millions of times), so it must not do a string compare per call.
    static const std::vector<eTimestampDomain> domains = []
    {
        std::vector<eTimestampDomain> t(DID_COUNT, eTimestampDomain::TIMESTAMP_DOMAIN_NONE);
        for (uint32_t d = 0; d < DID_COUNT; d++)
        {
            data_set_t* ds = DataSet(d);
            if (ds == NULLPTR || ds->timestampFields == NULLPTR)
            {
                continue;
            }
            const std::string& name = ds->timestampFields->name;
            t[d] = (name == "timeOfWeek" || name == "timeOfWeekMs")
                       ? eTimestampDomain::TIMESTAMP_DOMAIN_GPS_TOW
                       : eTimestampDomain::TIMESTAMP_DOMAIN_UPTIME;
        }
        return t;
    }();

    if (did >= domains.size())
    {
        return eTimestampDomain::TIMESTAMP_DOMAIN_NONE;
    }

    // Timestamp() deliberately returns 0 for the raw-passthrough DIDs (gnss_raw_t carries an
    // absolute observation time in a different domain entirely), so they have no usable
    // timestamp domain either -- see the note in Timestamp().
    if (did == DID_GNSS1_RAW || did == DID_GNSS2_RAW || did == DID_GNSS_BASE_RAW)
    {
        return eTimestampDomain::TIMESTAMP_DOMAIN_NONE;
    }

    return domains[did];
}

double cISDataMappings::Timestamp(const p_data_hdr_t* hdr, const uint8_t* buf)
{
    if (hdr == NULL || buf == NULL || hdr->id == 0 || hdr->id >= DID_COUNT || hdr->size == 0)
    {
        return 0.0;
    }
    
    // SN-8328: gnss_raw_t carries a raw GNSS *observation* time (gtime_t —
    // absolute seconds since epoch), which is a DIFFERENT time domain from the
    // device's time-of-week / uptime timeline that ISTimeResolver anchors on.
    // Emitting obs.time here poisons the resolved span: on some logs it evaluates
    // to ~1980, which the resolver anchors to GPS week 0, splitting the log's
    // resolved bounds across ~45 years (a D0066 violation surfaced by the
    // goldenlogs RL tests on combined GPX+IMX compassing logs). Raw-passthrough
    // records have no device ToW, so return 0 — they get positioned by host
    // uptime and bridged to the durable week like every other non-ToW record.
    // (Supersedes SN-8004, which tried to tolerate the obs.time downstream via a
    // poison-sweep exemption instead of not emitting it.)
    if (hdr->id == DID_GNSS1_RAW || hdr->id == DID_GNSS2_RAW || hdr->id == DID_GNSS_BASE_RAW)
    {
        return 0.0;
    }

    data_set_t* ds = DataSet(hdr->id);
    if (!ds) { return 0; }
    if (ds->timestampFields != NULLPTR)
    {
        const uint8_t* ptr = FieldData(*ds->timestampFields, 0, hdr, (uint8_t*)buf);
        if (ptr)
        {
            if (ds->timestampFields->type == DATA_TYPE_F64)
            {   // field is seconds, use as is
                return protectUnalignedAssign<double>((void *)ptr);
            }
            else if (ds->timestampFields->type == DATA_TYPE_UINT32)
            {   // field is milliseconds, convert to seconds
                return 0.001 * (*(uint32_t*)ptr);
            }
        }
    }
    return 0.0;
}

// WARNING (SN-8323): the current-time fallback below substitutes the CALLER's
// (reader's) wall clock. That is ONLY valid on a live WRITE/capture path, where
// "now" IS the capture time. It must NEVER be called on a log-READ / parse /
// load path — a read-time anchor changes every load and can never be a valid
// timestamp. Reader code must call Timestamp() (0 sentinel) and route through
// ISTimeResolver instead. See D0060 / D0069.
double cISDataMappings::TimestampOrCurrentTime(const p_data_hdr_t* hdr, const uint8_t* buf)
{
    double timestamp = Timestamp(hdr, buf);
    if (timestamp==0.0) { timestamp = current_timeSecD(); }
    return timestamp;
}

const uint8_t* cISDataMappings::FieldData(const data_info_t& info, uint32_t arrayIndex, const p_data_hdr_t* hdr, const uint8_t* buf)
{
    if (info.arraySize && arrayIndex >= info.arraySize)
    {
        return NULL;
    }

    if (buf == NULL)
    {
        return NULL;
    }

    if (hdr == NULL)
    {   // Assume buf is large enough for the full data structure
        return buf + info.offset + arrayIndex*info.elementSize;
    }

    int32_t fullSize = (hdr->size == 0 ? DataSize(hdr->id) : hdr->size);
    int32_t offset = (int32_t)info.offset + arrayIndex*info.elementSize - (int32_t)hdr->offset;
    if ((offset >= 0) && (offset < fullSize))
    {
        return buf + offset;
    }

    return NULL;
}

/**
 * returns the data_info_t of a field into DataSets by its offset into the data buffer,
 * @param did the Data ID the field belongs to
 * @param offset the offset from the start of the struct where the field belongs
 * @return a pointer to the nearest data_info_t which addresses this offset, without exceeding the offset,
 *   or NULL if there is no field info to covers the specified offset
 */
const data_info_t* cISDataMappings::FieldInfoByOffset(uint32_t did, uint16_t offset)
{
    data_info_t* fieldInfo = NULL;
    auto infoMap = IndexToInfoMap(did);
    for (auto [index, info] : *infoMap) {
        if ((offset >= info->offset) && (offset <= (info->offset + info->size - 1)))
            fieldInfo = info;
    }
    return fieldInfo;
}
