/**
 * @file util.cpp
 * @brief General utility functions: string formatting, hardware and serial-number names, UUIDs, and time conversions.
 *
 * Implements the utils namespace declared in util.h, including the dev_info_t helpers that parse, format and compare
 * firmware versions (such as compareFirmwareVersions(), which the firmware updater and the device manager use to decide
 * whether an image is newer than a device's firmware).
 *
 * @author Kyle Mallory on 3/14/24.
 * @copyright Copyright (c) 2025-2026 Inertial Sense, Inc. All rights reserved.
 */

#include "util.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstring>
#include <memory>
#include <mutex>
#include <random>
#include <regex>
#include <stdexcept>
// #include <acc_prof.h>

#include "ISDataMappings.h"
#include "imx_defaults.h"
#include "util/md5.h"
#include "util/uri.hpp"


#ifdef PLATFORM_IS_WINDOWS
#include <time.h>
#include <iomanip>
#include <sstream>

extern "C" char* strptime(const char* s,
                          const char* f,
                          struct tm* tm) {
    // Isn't the C++ standard lib nice? std::get_time is defined such that its
    // format parameters are the exact same as strptime. Of course, we have to
    // create a string stream first, and imbue it with the current C locale, and
    // we also have to make sure we return the right things if it fails, or
    // if it succeeds, but this is still far simpler an implementation than any
    // of the versions in any of the C standard libraries.
    std::istringstream input(s);
    input.imbue(std::locale(setlocale(LC_ALL, nullptr)));
    input >> std::get_time(tm, f);
    if (input.fail()) {
        return nullptr;
    }
    return (char*)(s + input.tellg());
}
#endif

/**
 * @brief Trims left-side/leading characters (whitespace by default) from the passed string; this modifies the string, in place.
 * Locates the first characters which are not within the set of ws, and removes all characters from the start upto that first
 * non-matching character.
 *
 * @param s the string to be trimmed
 * @param t a set of characters, which will be removed if they exists
 * @return a reference to the input string.
 */
std::string& utils::ltrim(std::string& s, const char* t) { s.erase(0, s.find_first_not_of(t)); return s; };

/**
 * @brief Trims right-side/trailing characters (whitespace by default) from the passed string; this modifies the string, in place.
 * Locates the last characters of the string which are not within the set of ws, and removes all characters from that position
 * until the end of the string non-matching character.
 *
 * @param s the string to be trimmed
 * @param t a set of characters, which will be removed if they exists
 * @return a reference to the input string.
 */
std::string& utils::rtrim(std::string& s, const char* t) { s.erase(s.find_last_not_of(t) + 1); return s; };

/**
 * @brief Trims left-size/leading and right-side/trailing characters (whitespace by default) from the passed string; this modifies
 * the string, in place. Call both rtrim() and ltrim() in a single call.
 *
 * @param s the string to be trimmed
 * @param t a set of characters, which will be removed if they exists
 * @return a reference to the input string.
 */
std::string& utils::trim(std::string& s, const char* t) { return ltrim(rtrim(s, t), t); };


/**
 * ltrim() equivalent which makes a new copy, and does not modify the original
 * @param s the string to be trimmed
 * @param t a set of characters, which will be removed if they exists
 * @return the modified/trimmed copy of the original input string.
 */
std::string utils::ltrim_copy(std::string s, const char* t) { return ltrim(s, t); };

/**
 * rtrim() equivalent which makes a new copy, and does not modify the original
 * @param s the string to be trimmed
 * @param t a set of characters, which will be removed if they exists
 * @return the modified/trimmed copy of the original input string.
 */
std::string utils::rtrim_copy(std::string s, const char* t) { return rtrim(s, t); };

/**
 * trim() equivalent which makes a new copy, and does not modify the original
 * @param s the string to be trimmed
 * @param t a set of characters, which will be removed if they exists
 * @return the modified/trimmed copy of the original input string.
 */
std::string utils::trim_copy(std::string s, const char* t) { return trim(s, t); };



/**
 * Splits the passed string into a vector of strings, delimited by delimiter.
 * @param str the string to be split
 * @param delimiter the substring to use as a delimiter
 * @return a vector of strings
 */
std::vector<std::string> utils::split_string(const std::string& str, const std::string& delimiter) {
    std::vector<std::string> strings;

    std::string::size_type pos = 0;
    std::string::size_type prev = 0;
    while ((pos = str.find(delimiter, prev)) != std::string::npos)
    {
        strings.push_back(str.substr(prev, pos - prev));
        prev = pos + delimiter.size();
    }

    // To get the last substring (or only, if delimiter is not found)
    strings.push_back(str.substr(prev));

    return strings;
}

/**
 * @param opts an eTimestampOpts bitmask selecting which parts to render
 * @return the current system clock as a string, by default "YYYY-MM-DD HH:MM:SS.mmm"
 */
std::string utils::getCurrentTimestamp(uint32_t opts) {
    const auto currentTime = std::chrono::system_clock::now();
    const auto usecs = std::chrono::duration_cast<std::chrono::microseconds>(
                           currentTime.time_since_epoch()).count() % 1000000;

    // Into a caller-owned tm: localtime() returns a pointer to shared static storage, and this is
    // called from comms threads. Same guard and argument order as the SDK's other two uses of this
    // (core/msg_logger.c, message_stats.cpp) -- note Windows takes (dest, src) and POSIX (src, dest).
    const std::time_t tt = std::chrono::system_clock::to_time_t(currentTime);
    struct tm tm_buf;
#ifdef _WIN32
    localtime_s(&tm_buf, &tt);
#else
    localtime_r(&tt, &tm_buf);
#endif

    // The date needs a separator only when a time follows it, so the parts are assembled rather
    // than taken from one strftime() format.
    char buffer[80];
    size_t len = 0;
    if (opts & TIMESTAMP_DATE)
        len += strftime(buffer + len, sizeof(buffer) - len, (opts & TIMESTAMP_TIME) ? "%F " : "%F", &tm_buf);
    if (opts & TIMESTAMP_TIME)
        len += strftime(buffer + len, sizeof(buffer) - len, "%H:%M:%S", &tm_buf);

    // Fractional seconds mean nothing without the seconds they are a fraction of.
    if ((opts & TIMESTAMP_TIME) && (opts & (TIMESTAMP_MICROS | TIMESTAMP_MILLIS))) {
        if (opts & TIMESTAMP_MICROS)
            SNPRINTF(buffer + len, sizeof(buffer) - len, ".%06d", (int)usecs);
        else
            SNPRINTF(buffer + len, sizeof(buffer) - len, ".%03d", (int)(usecs / 1000));
    } else {
        buffer[len] = '\0';
    }

    return std::string(buffer);
}

/**
 * Formats the passed raw data as a "hexadecimal view". This can be used with any data.
 * @param raw_data a pointer to the raw byte stream
 * @param bytesLen the number of bytes following raw_data to output
 * @param bytesPerLine the number of hexadecimal bytes to print per line.
 * @return returns a fully formatted string
 */

std::string utils::raw_hexdump(const char* raw_data, int bytesLen, int bytesPerLine) {
    if ((raw_data == nullptr) || (bytesLen <= 0) || (bytesPerLine <= 0))
        return std::string();

    // Accumulated into the returned string rather than a fixed buffer: the output length is a
    // function of bytesLen, which the caller chooses, so any fixed size is a cap this signature
    // gives no way to report. Callers dump whole packets and comparison windows, which routinely
    // run to hundreds of bytes.
    std::string out;
    const size_t uBytesLen = static_cast<size_t>(bytesLen);
    const size_t uBytesPerLine = static_cast<size_t>(bytesPerLine);
    const size_t lineCount = (uBytesLen + uBytesPerLine - 1) / uBytesPerLine;
    out.reserve(lineCount * 5 + uBytesLen * 3 + 1);

    for (int i = 0; i < bytesLen; i += bytesPerLine) {
        // Length of THIS line, so a bytesLen that is an exact multiple of bytesPerLine still emits
        // its final full line.
        const int lineLen = ((bytesLen - i) < bytesPerLine) ? (bytesLen - i) : bytesPerLine;
        char hex[4];    //!< "ff " plus the terminator

        out += "    ";
        for (int j = 0; j < lineLen; j++) {
            SNPRINTF(hex, sizeof(hex), "%02x ", (uint8_t)raw_data[i + j]);
            out += hex;
        }
        out += "\n";
    }

    return out;
}

/**
 * Formats the specified DID's raw data as a "hexadecimal view". This can be used with any DID that is not
 * otherwise supported.
 * @param raw_data a pointer to the raw DID byte stream
 * @param hdr the DID header
 * @param bytesPerLine the number of hexadecimal bytes to print per line.
 * @return returns a fully formatted string
 */
std::string utils::did_hexdump(const char *raw_data, const p_data_hdr_t& hdr, int bytesPerLine)
{
    (void)hdr;
    char buf[2048];
    char* ptrEnd = buf + 2048;
    char* ptr = buf;

    ptr += SNPRINTF(ptr, ptrEnd - ptr, "(%d) %s (RAW):", hdr.id, cISDataMappings::DataName(hdr.id));

#if DISPLAY_DELTA_TIME==1
    static double lastTime[2] = { 0 };
    double dtMs = 1000.0*(wheel.timeOfWeek - lastTime[i]);
    lastTime[i] = wheel.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
#endif
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    int lines = hdr.size / bytesPerLine;
    for (int j = 0; j < lines; j++) {
        int linelen = (j == lines-1) ? hdr.size % bytesPerLine : bytesPerLine;
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t");
        for (int i = 0; i < linelen; i++) {
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "%02x ", (uint8_t)raw_data[(j * bytesPerLine) + i]);
        }
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    }

    return std::string(buf);
}

namespace {

// Canonical type-name lookup for a hardware-type byte. Sourced from the
// tables in data_sets.c (g_isHardwareTypeNames + g_isGnssHardwareNames)
// so any new hardware type added there flows through automatically.
// Type 0 (UNKNOWN) renders as "???" rather than the table's "UNKNOWN"
// to preserve the legacy display string used by hdwIdToString.
const char* hardwareTypeName(uint8_t type) {
    if (type > 0 && type < IS_HARDWARE_TYPE_COUNT) {
        return g_isHardwareTypeNames[type];
    }
    if (type > IS_HDW_TYPE_PERIPHERAL) {
        const int peripheralIdx = static_cast<int>(type) - IS_HDW_TYPE_PERIPHERAL - 1;
        if (peripheralIdx >= 0 && peripheralIdx < IS_HDW_GNSS_TYPE_COUNT) {
            return g_isGnssHardwareNames[peripheralIdx];
        }
    }
    return "\?\?\?";
}

} // namespace

std::string utils::hdwIdToString(uint16_t hdwId) {
    return utils::string_format("%s-%u.%u",
                                hardwareTypeName(static_cast<uint8_t>(DECODE_HDW_TYPE(hdwId))),
                                static_cast<unsigned>(DECODE_HDW_MAJOR(hdwId)),
                                static_cast<unsigned>(DECODE_HDW_MINOR(hdwId)));
}

std::string utils::deviceIdString(uint16_t hdwId, uint64_t serial) {
    return utils::hdwIdToString(hdwId) + "::SN" + std::to_string(serial);
}

std::string utils::serialNumberToString(uint32_t serialNumber, int minDigits) {
    if (!serialNumberIsSet(serialNumber))
        return "SN-unset";
    return utils::string_format("SN%0*u", minDigits < 0 ? 0 : minDigits, static_cast<unsigned>(serialNumber));
}

bool utils::parseSerialNumber(const std::string& str, uint32_t& serialNumber) {
    if (str.empty() || str.size() > 10 || str.find_first_not_of("0123456789") != std::string::npos)
        return false;
    unsigned long long v = strtoull(str.c_str(), nullptr, 10);
    if (v > SERIAL_NUMBER_UNSET)
        return false;
    serialNumber = static_cast<uint32_t>(v);
    return true;
}

std::string utils::getHardwareAsString(const dev_info_t& devInfo, uint16_t flags) {
    // Type-major-minor portion comes from the canonical packed-id renderer.
    // The dev_info_t carries two extra sub-rev bytes (hardwareVer[2..3]) that
    // the uint16 hdwId form can't represent — append them here when present.
    std::string out = utils::hdwIdToString(ENCODE_DEV_INFO_TO_HDW_ID(devInfo));
    if ((devInfo.hardwareVer[2] != 0) && (flags & DV_BIT_HARDWARE_REV))
        out += utils::string_format(".%u", devInfo.hardwareVer[2]);
    if ((devInfo.hardwareVariant != 0) && (flags & DV_BIT_HARDWARE_VARIANT))
        out += utils::string_format(" (v%u)", devInfo.hardwareVariant);

    return out;
}

// Type-major-minor only — the hdwId form doesn't carry hardwareVer[2..3].
// Kept as an alias for callers that prefer the historical name; the
// canonical builder is hdwIdToString.
std::string utils::getHardwareAsString(is_hardware_t hdwId) {
    return hdwIdToString(static_cast<uint16_t>(hdwId));
}

bool utils::parseHardwareFromString(const std::string& s, dev_info_t& devInfo) {
    auto dash = s.find('-');
    if (dash == std::string::npos || dash == 0) return false;

    const std::string typeName = s.substr(0, dash);
    uint8_t type = 0;
    bool matched = false;
    // Skip index 0 ("UNKNOWN") — it's a placeholder, not a real hardware type.
    for (int i = 1; i < IS_HARDWARE_TYPE_COUNT; ++i) {
        if (typeName == g_isHardwareTypeNames[i]) {
            type = static_cast<uint8_t>(i);
            matched = true;
            break;
        }
    }
    if (!matched) {
        for (int i = 0; i < IS_HDW_GNSS_TYPE_COUNT; ++i) {
            if (typeName == g_isGnssHardwareNames[i]) {
                type = static_cast<uint8_t>(IS_HDW_TYPE_PERIPHERAL + 1 + i);
                matched = true;
                break;
            }
        }
    }
    if (!matched) return false;

    uint8_t ver[4] = {0, 0, 0, 0};
    size_t pos = dash + 1;
    for (int idx = 0; idx < 4 && pos < s.size(); ++idx) {
        size_t dot = s.find('.', pos);
        if (dot == std::string::npos) dot = s.size();
        const std::string part = s.substr(pos, dot - pos);
        if (!part.empty()) {
            try { ver[idx] = static_cast<uint8_t>(std::stoi(part)); } catch (...) { return false; }
        }
        pos = dot + 1;
    }

    devInfo.hardwareType = type;
    for (int i = 0; i < 3; ++i) devInfo.hardwareVer[i] = ver[i];
    devInfo.hardwareVariant = ver[3];   // TODO: confirm that all "to-string" rendering of hardware version+variant is z.y.x.w
    return true;
}

//! Case-insensitive lookup of a hardware type name against the same tables parseHardwareFromString()
//! uses. @return the type value, or 0 (IS_HARDWARE_TYPE_UNKNOWN) when unrecognized.
static uint8_t lookupHardwareTypeName(const std::string& typeName) {
    // Skip index 0 ("UNKNOWN") -- it's a placeholder, not a real hardware type.
    for (int i = 1; i < IS_HARDWARE_TYPE_COUNT; ++i) {
        if (strcasecmp(typeName.c_str(), g_isHardwareTypeNames[i]) == 0)
            return (uint8_t)i;
    }
    for (int i = 0; i < IS_HDW_GNSS_TYPE_COUNT; ++i) {
        if (strcasecmp(typeName.c_str(), g_isGnssHardwareNames[i]) == 0)
            return (uint8_t)(IS_HDW_TYPE_PERIPHERAL + 1 + i);
    }
    return IS_HARDWARE_TYPE_UNKNOWN;
}

bool utils::parseHardwareIdMask(const std::string& s, uint16_t& hdwId) {
    if (s.empty())
        return false;

    // -1 encodes a field as all-1s, which is the wildcard DEV_INFO_MATCHES_HDW_ID() looks for. Both
    // version fields start wild, so a bare family name ("IMX") matches every version of that type.
    int major = -1, minor = -1;

    const size_t dash = s.find('-');
    const std::string typeName = (dash == std::string::npos) ? s : s.substr(0, dash);
    if (typeName.empty())
        return false;

    const uint8_t type = lookupHardwareTypeName(typeName);
    if (type == IS_HARDWARE_TYPE_UNKNOWN)
        return false;

    if (dash != std::string::npos) {
        // "<major>[.<minor>[...]]" -- a field left off stays wild, so "IMX-5" is any IMX-5.x. Trailing
        // version components beyond minor are not part of the packed id and are ignored.
        const std::string verStr = s.substr(dash + 1);
        if (verStr.empty())
            return false;
        const size_t dot = verStr.find('.');
        const std::string majorStr = verStr.substr(0, dot);
        if (majorStr.empty() || (majorStr.find_first_not_of("0123456789") != std::string::npos))
            return false;
        major = atoi(majorStr.c_str());

        if (dot != std::string::npos) {
            const std::string rest = verStr.substr(dot + 1);
            const std::string minorStr = rest.substr(0, rest.find('.'));
            if (!minorStr.empty()) {
                if (minorStr.find_first_not_of("0123456789") != std::string::npos)
                    return false;
                minor = atoi(minorStr.c_str());
            }
        }
    }

    hdwId = ENCODE_HDW_ID(type, major, minor);
    return true;
}

bool utils::parseDeviceIdMask(const std::string& s, uint64_t& idMask) {
    if (s.empty())
        return false;

    is_hardware_t hdwId = IS_HARDWARE_ANY;   // wildcard until a hardware identity says otherwise
    uint32_t serialNo = 0;                   // 0 means "any serial"

    // Accept both "::" (canonical) and ":" (shorthand), matching ISDevice::parseDeviceIdString().
    std::string hdwPart, snPart;
    size_t sep = s.find("::");
    size_t sepLen = 2;
    if (sep == std::string::npos) {
        sep = s.find(':');
        sepLen = 1;
    }

    if (sep != std::string::npos) {
        hdwPart = s.substr(0, sep);
        snPart = s.substr(sep + sepLen);
    } else {
        // No separator, so the whole string is one part or the other. A leading digit, or an "SN" prefix
        // followed by digits, is a serial number; anything else is a hardware identity.
        const bool looksLikeSerial = isdigit((unsigned char)s[0]) ||
            ((s.size() > 2) && (strncasecmp(s.c_str(), "SN", 2) == 0) && isdigit((unsigned char)s[2]));
        if (looksLikeSerial)    snPart = s;
        else                    hdwPart = s;
    }

    if (!hdwPart.empty() && !parseHardwareIdMask(hdwPart, hdwId))
        return false;

    if (!snPart.empty()) {
        if (strncasecmp(snPart.c_str(), "SN", 2) == 0)
            snPart = snPart.substr(2);
        if (snPart.empty() || (snPart.find_first_not_of("0123456789") != std::string::npos))
            return false;
        serialNo = (uint32_t)strtoul(snPart.c_str(), nullptr, 10);
    }

    if (hdwPart.empty() && (serialNo == 0))
        return false;       // nothing was actually specified

    idMask = ((uint64_t)hdwId << 48) | serialNo;
    return true;
}

bool utils::devInfoMatchesIdMask(const dev_info_t& devInfo, uint64_t idMask) {
    const uint16_t hdwId = DECODE_UNIQUE_ID_TO_HDW_ID(idMask);
    const uint32_t serialNo = DECODE_UNIQUE_ID_TO_SERIALNO(idMask);
    return DEV_INFO_MATCHES_HDW_ID(devInfo, hdwId) &&
           ((serialNo == 0) || (serialNo == devInfo.serialNumber));
}

bool utils::parseFirmwareFromString(const std::string& s, dev_info_t& devInfo) {
    // Strip optional "fw" prefix.
    std::string w = s;
    if (w.size() >= 2 && (w[0] == 'f' || w[0] == 'F') && (w[1] == 'w' || w[1] == 'W'))
        w = w.substr(2);
    if (w.empty()) return false;

    // Split at the first '-' (build-type suffix); everything before is "<M>.<m>.<p>".
    const size_t dash = w.find('-');
    const std::string head = (dash == std::string::npos) ? w : w.substr(0, dash);
    const std::string tail = (dash == std::string::npos) ? ""  : w.substr(dash + 1);

    uint8_t fv[4] = {0, 0, 0, 0};
    size_t pos = 0;
    for (int idx = 0; idx < 3 && pos < head.size(); ++idx) {
        const size_t dot = head.find('.', pos);
        const size_t end = (dot == std::string::npos) ? head.size() : dot;
        const std::string part = head.substr(pos, end - pos);
        if (!part.empty()) {
            try { fv[idx] = static_cast<uint8_t>(std::stoi(part)); } catch (...) { return false; }
        }
        if (dot == std::string::npos) break;
        pos = dot + 1;
    }

    // Decode build-type suffix and optional ".<build>" trailing number.
    char buildType = 0;
    if (!tail.empty()) {
        const size_t trailDot = tail.find('.');
        const std::string label = (trailDot == std::string::npos) ? tail : tail.substr(0, trailDot);
        if      (label == "alpha") buildType = 'a';
        else if (label == "beta")  buildType = 'b';
        else if (label == "rc")    buildType = 'c';
        else if (label == "devel") buildType = 'd';
        else if (label == "snap")  buildType = 's';
        else if (label == "r")     buildType = 0;  // legacy production suffix
        else buildType = 0; // unknown label — treat as production
        if (trailDot != std::string::npos) {
            try { fv[3] = static_cast<uint8_t>(std::stoi(tail.substr(trailDot + 1))); } catch (...) {}
        }
    }

    for (int i = 0; i < 4; ++i) devInfo.firmwareVer[i] = fv[i];
    devInfo.buildType = buildType;
    return true;
}

std::string utils::getFirmwareAsString(const dev_info_t& devInfo, const std::string& prefix) {
    std::string out = utils::string_format("%s%u.%u.%u", prefix.c_str(), devInfo.firmwareVer[0], devInfo.firmwareVer[1], devInfo.firmwareVer[2]);
    switch(devInfo.buildType) {
        case 'a': out +="-alpha";       break;
        case 'b': out +="-beta";        break;
        case 'c': out +="-rc";          break;
        case 'd': out +="-devel";       break;
        case 's': out +="-snap";        break;
        case '^': out +="-snap";        break;
        default : out +="";             break;
    }
    if (devInfo.firmwareVer[3] != 0)
        out += utils::string_format(".%u", devInfo.firmwareVer[3]);

    return out;
}

std::string utils::getFirmwareInfoAsString(const dev_info_t& devInfo, uint16_t flags) {
    std::string out;

    if (devInfo.hdwRunState == eHdwRunStates::HDW_STATE_BOOTLOADER) {
        // Deliberately "unless known to be a peripheral", not "if known to be a main MCU". A device
        // in ISbl frequently cannot report its type -- queryDeviceInfoISbl() assigns
        // IS_HARDWARE_TYPE_UNKNOWN outright for a reply it cannot attribute -- and rendering those as
        // anything other than ISbl would change long-standing output for a real, reachable case.
        // Only a positively identified peripheral takes the other branch.
        if (devInfo.hardwareType < IS_HDW_TYPE_PERIPHERAL) {
            // firmwareVer[1] is a letter suffix ('g', 'j', ...) and is zero whenever the ISbl version
            // is not known -- a discovery hint carries no parsable one (see ISBFirmwareUpdater.cpp,
            // which notes that "ISbl.v6j **BOOTLOADER**" yields 0). A zero rendered through "%c" puts
            // a NUL *inside* the returned string, which string_format() preserves; any consumer that
            // then prints it as a C string drops everything past the NUL, this text and the caller's
            // own line ending included. Emit the suffix only when it is a real character.
            const unsigned char suffix = static_cast<unsigned char>(devInfo.firmwareVer[1]);
            if (std::isprint(suffix))       // already unsigned char, so always in isprint's valid domain
                return utils::string_format("ISbl.v%u%c **BOOTLOADER**", devInfo.firmwareVer[0], suffix);
            return utils::string_format("ISbl.v%u **BOOTLOADER**", devInfo.firmwareVer[0]);
        }

        // A peripheral in this state is in its OWN loader and reports that loader's version. Spell it
        // the way every other version is spelled, so it stays parsable by devInfoFromString() -- the
        // ISbl form does not parse (see ISBFirmwareUpdater.cpp, which notes it yields 0).
        return utils::getFirmwareAsString(devInfo) + " **BOOTLOADER**";
    }

    // Version, spelled once, in getFirmwareAsString(). The compact form is this renderer's own.
    if (!(flags & FWI_COMPACT_BUILD_TYPE)) {
        out += utils::getFirmwareAsString(devInfo);
    } else {
        out += utils::string_format("fw%u.%u.%u", devInfo.firmwareVer[0], devInfo.firmwareVer[1], devInfo.firmwareVer[2]);
        out += (char)devInfo.buildType;
        if (devInfo.firmwareVer[3] != 0)
            out += utils::string_format(".%u", devInfo.firmwareVer[3]);
    }

    if (devInfo.buildFlags & BUILD_FLAGS_DEBUG)
        out += "-debug";

    if (devInfo.repoRevision && !(flags & FWI_OMIT_COMMIT_HASH)) {
        out += utils::string_format(" %08x", devInfo.repoRevision);
        if (devInfo.buildType == '^')
            out += "^";
    }

    if (devInfo.buildNumber && !(flags & FWI_OMIT_BUILD_KEY))
        out += utils::string_format(" b%05x.%d", ((devInfo.buildNumber >> 12) & 0xFFFFF), (devInfo.buildNumber & 0xFFF));

    if (!(flags & FWI_OMIT_BUILD_DATE)) {
        out += utils::string_format(" %04u-%02u-%02u", devInfo.buildYear + 2000, devInfo.buildMonth, devInfo.buildDay);

        if (!(flags & FWI_OMIT_BUILD_TIME)) {
            out += utils::string_format(" %02u:%02u:%02u", devInfo.buildHour, devInfo.buildMinute, devInfo.buildSecond);
            if (devInfo.buildMillisecond && !(flags & FWI_OMIT_BUILD_MILLIS))
                out += utils::string_format(".%03u", devInfo.buildMillisecond);
        }
    }

    return out;
}

std::string utils::getBuildAsString(const dev_info_t &devInfo, uint16_t flags, const std::string& sep) {
    std::string out;

    if ((flags & DV_BIT_BUILD_COMMIT) && devInfo.repoRevision) {
        out += utils::string_format("%08x", devInfo.repoRevision);
        if (devInfo.buildType == '^') {
            out += "^";
        }
    }

    if (flags & DV_BIT_BUILD_KEY) {  // include build key/number
        // build number/type
        if (!out.empty()) out += sep;
        if (((devInfo.buildNumber >> 12) & 0xFFFFF) > 0) {
            out += utils::string_format("%05x.%d", ((devInfo.buildNumber >> 12) & 0xFFFFF), (devInfo.buildNumber & 0xFFF));
        } else {
            if (devInfo.buildNumber & 0xFFF) {
                out += utils::string_format("b%d", (devInfo.buildNumber & 0xFFF));
            }
        }
    }

    if (flags & DV_BIT_BUILD_DATE) {
        out += (out.empty() ? "" : sep) + utils::string_format( (flags & DV_BIT_COMPACT_DATE ? "%04u%02u%02u" : "%04u-%02u-%02u"), devInfo.buildYear + 2000, devInfo.buildMonth, devInfo.buildDay);
    }

    if (flags & DV_BIT_BUILD_TIME) {
        out += (out.empty() ? "" : sep) + utils::string_format( (flags & DV_BIT_COMPACT_TIME ?  "%02u%02u%02u" : "%02u:%02u:%02u"), devInfo.buildHour, devInfo.buildMinute, devInfo.buildSecond);

        if (devInfo.buildMillisecond)
            out += utils::string_format(".%03u", devInfo.buildMillisecond);
    }

    return out;
}

/**
 * This is a utility function that attempts to generate a potential/expected firmware filename
 * based on the devInfo provided.  Ie, if given a devInfo that describes and IMX-5.0 running
 * firmware version 2.5.1, which was built on 2025-05-31 at 20:10:07, this function should
 * return something like "IS_IMX-5_v2.5.1+2025-05-31-201007.hex" which would typically be
 * the firmware file that was used to load that firmware.
 * @param devInfo
 * @return
 */
std::string utils::firmwareFileFromDevInfo(dev_info_t devInfo) {
    devInfo.buildMillisecond = 0;   // this is never in a Firmware file, so zero it out.
    std::string filename = "IS_" + getHardwareAsString(devInfo) + "_" + getFirmwareAsString(devInfo, "v") + "+" + getBuildAsString(devInfo, DV_BIT_BUILD_DATE | DV_BIT_BUILD_TIME | DV_BIT_COMPACT_TIME, "-");

    if (DEV_INFO_MATCHES_HDW_ID(devInfo, IS_HARDWARE_IMX_5_0))
        return filename + ".hex";
    else if (DEV_INFO_MATCHES_HDW_ID(devInfo, IS_HARDWARE_GPX_1_0))
        return filename + ".encrypted.bin";
    else
        return filename;
}

/**
 * A convenience function to format and return a string representation
 * of (in a very specific format, that matching devInfoFromString())
 * the contents of dev_info_t devInfo. Note that this does not format/
 * print all dev_info_t fields, but it does handle the majority of them.
 *
 * SN[serialNo]: [hdwType]-[hdwVer], fw[fwVersion] b[buildNum][buildType] [buildDate] [buildTime] (addlInfo)
 * SN102934: IMX-5.0, fw2.1.7 b83c 2024-09-18 15:35:43 (p12 cmp)
 *
 * @param devInfo the dev_info_t struct that provides the values to print
 * @return a std::string of the resulting devInfo;
 */
std::string utils::devInfoToString(const dev_info_t& devInfo, uint16_t flags) {
    std::string out;

    // device serial no

    if (flags & DV_BIT_SERIALNO)
        out += utils::serialNumberToString(devInfo.serialNumber, 6) + ":";
    if (flags & DV_BIT_HARDWARE_INFO)
        out += (out.empty() ? "" : " ") + utils::getHardwareAsString(devInfo, flags);
    if (flags & DV_BIT_FIRMWARE_VER)
        out += (out.empty() ? "" : " ") + utils::getFirmwareAsString(devInfo);
    if (flags & (DV_BIT_BUILD_DATE | DV_BIT_BUILD_TIME | DV_BIT_BUILD_KEY | DV_BIT_BUILD_COMMIT))
        out += (out.empty() ? "" : " ") + utils::getBuildAsString(devInfo, flags);
    if ((flags & DV_BIT_ADDITIONAL_INFO) && devInfo.addInfo[0])
        out += (out.empty() ? "" : " ") + utils::string_format("(%s)", devInfo.addInfo);

    return out;
}

/**
 * @brief A convenience function to parse and populate a dev_info_t struct from an input string.
 * This function works by attempting to parse a series of "components" from the input string,
 * removing each successfully parsed component from the string, and then trying again until
 * the string is fully consumed, or the string fails to match any component patterns.
 *
 * @param str the string to parse
 * @param devInfo the dev_info_t struct to parse into
 * @return a bitmask of which components were parsed from the input string
 */
uint16_t utils::devInfoFromString(const std::string& str, dev_info_t& devInfo) {
    // first, see what we can derive from the filename
    // REGEX Patterns:
    // SN[serialNo]: [hdwType]-[hdwVer], fw[fwVersion] b[buildNum][buildType] [buildDate] [buildTime] (addlInfo)
    // SN102934: IMX-5.0 fw2.1.7-rc.83 1739c.5 2024-09-18 15:35:43 (p12 cmp)
    // SN102934: IMX-5.0 fw2.1.7 b83c 2024-09-18 15:35:43 (p12 cmp)
    // SN23914: GPX-1.0 fw0.1.12 b0b 2023-11-03 9:09:13 (Some Info)

    // These are a list of Regex patterns that match different components of a firmware string;
    // these MUST be in order of the most restrictive first, and least restrictive last, otherwise the least restrictive will consume everything.
    static const std::vector<std::regex> componentPatterns = {
        std::regex(R"(SN(\d+)[:]?)"),                           //!< 0, serial number
        std::regex(R"((fw|v)([\d.]+)(-([\w]+)\.([\d]+))?)"),    //!< 1, firmware version w/ optional release type
        std::regex(R"((\d){4}-(\d){1,2}-(\d){1,2})"),           //!< 2, build date
        std::regex(R"((\d){1,2}:(\d){2}:(\d){2}|[_-](\d{6}))"), //!< 3, build time
        std::regex(R"((IS_)?([\w]+)-([\d\.]+)[,]?)"),           //!< 4, hdw type & version
        std::regex(R"(([0-9A-Fa-f]{5})(\.(\d+)))"),                //!< 5, build key and build number
        std::regex(R"(b(\d{1}[\d.]*)([a-z]?))"),                //!< 6, legacy build number and type -- note that this MUST be tested before 5, because 5 CAN catch it...
        std::regex(R"(\(([^\)]*)\))"),                          //!< 7, additional info
        std::regex(R"(([0-9a-f]{6,8})(\*)?)"),                  //!< 8, repo hash & build status (dirty)
    };

    int ii = 0;
    std::tm tm = {};
    uint16_t componentsParsed = 0;
    std::string local_str = str;    // make a copy that we can destroy
    bool making_progress = true;      // we'll keep trying, as long as we keep making progress..
    devInfo = {};                   // reinitialize dev_info_t
    uint8_t parsedHardwareVer[4] = {};

    while (!local_str.empty() && making_progress) {
        making_progress = false;

        for ( int i = 0, nc = componentPatterns.size(); i < nc; i++ ) {
            std::smatch match;
            if (std::regex_search(local_str, match, componentPatterns[i])) {
                making_progress = true;         // we've matched and consumed something, let's make note of it.
                switch (i) {
                    case 0: // parse SN
                        // serial number
                        devInfo.serialNumber = stoul(match[1].str());
                        componentsParsed |= DV_BIT_SERIALNO;
                        break;
                    case 1: // firmware version w/ optional release type
                        // firmware version - typically 3 digits, but could be 4, seperated by decimal
                        devInfo.buildType = 0;
                        for (auto& e : devInfo.firmwareVer) e = 0;
                        split_from_string<uint8_t, 4>(match[2].str(), devInfo.firmwareVer);
                        if (match[3].matched) {
                            if (match[4].str() == "alpha") devInfo.buildType = 'a';
                            else if (match[4].str() == "beta") devInfo.buildType = 'b';
                            else if (match[4].str() == "rc") devInfo.buildType = 'c';
                            else if (match[4].str() == "devel") devInfo.buildType = 'd';
                            else if (match[4].str() == "snap") devInfo.buildType = 's';

                            if (match[5].matched) {
                                devInfo.firmwareVer[3] = static_cast<uint8_t>(std::stoul(match[5].str()));
                            }
                        }
                        componentsParsed |= DV_BIT_FIRMWARE_VER;
                        break;
                    case 2: // build date
                        strptime(match[0].str().c_str(), "%Y-%m-%d", &tm);
                        devInfo.buildYear = tm.tm_year - 100;
                        devInfo.buildMonth = tm.tm_mon + 1;
                        devInfo.buildDay = tm.tm_mday;
                        componentsParsed |= DV_BIT_BUILD_DATE;
                        break;
                    case 3: // build time
                        if (match[4].matched) strptime(match[4].str().c_str(), "%H%M%S", &tm);
                        else strptime(match[0].str().c_str(), "%H:%M:%S", &tm);
                        devInfo.buildHour = tm.tm_hour;
                        devInfo.buildMinute = tm.tm_min;
                        devInfo.buildSecond = tm.tm_sec;
                        devInfo.buildMillisecond = 0;
                        componentsParsed |= DV_BIT_BUILD_TIME;
                        break;
                    case 4: // parse HDW type & version
                        {
                            // hardware type
                            for (ii = 0; ii < IS_HARDWARE_TYPE_COUNT; ii++) {
                                if (match[2].str() == g_isHardwareTypeNames[ii]) {
                                    devInfo.hardwareType = ii;
                                    break;
                                }
                                if ((str.find("bootloader") != std::string::npos) || (str.find("mcuboot") != std::string::npos)) {
                                    devInfo.hdwRunState = 1;    // Bootloader firmware?
                                } else {
                                    devInfo.hdwRunState = 2;    // APP firmware??
                                }
                            }
                            // hardware version
                            split_from_string<uint8_t, 4>(match[3].str(), parsedHardwareVer);
                            for (int i = 0; i < 3; ++i) devInfo.hardwareVer[i] = parsedHardwareVer[i];
                            devInfo.hardwareVariant = parsedHardwareVer[3];
                        }
                        if (devInfo.hardwareVer[2]) componentsParsed |= DV_BIT_HARDWARE_REV;
                        if (devInfo.hardwareVariant) componentsParsed |= DV_BIT_HARDWARE_VARIANT;
                        componentsParsed |= DV_BIT_HARDWARE_INFO;
                        break;
                    case 5: // build key and build number
                        {
                            unsigned long long build_key = std::stoull(match[1].str(), NULL, 16);
                            unsigned long long build_num = std::stoull(match[3].str());
                            devInfo.buildNumber = ((build_key << 12) & 0xFFFFF000) | (build_num & 0xFFF);
                        }
                        componentsParsed |= DV_BIT_BUILD_KEY;
                        break;
                    case 6:  // legacy build number and type
                        devInfo.buildNumber = std::stoul(match[1].str());
                        devInfo.buildType = match[2].str()[0];
                        componentsParsed |= DV_BIT_BUILD_KEY;
                        break;
                    case 7: // additional info
                        strncpy(devInfo.addInfo, trim_copy(match[1].str(), "() ").c_str(), DEVINFO_ADDINFO_STRLEN-1);
                        devInfo.addInfo[DEVINFO_ADDINFO_STRLEN-1] = 0;
                        componentsParsed |= DV_BIT_ADDITIONAL_INFO;
                        break;
                    case 8:  // repo hash & build status
                        devInfo.repoRevision = static_cast<uint32_t>(std::stoull(match[1].str(), NULL, 16));
                        if (match[2].matched && (match[2].str()[0] == '^')) {
                            devInfo.buildType = '^';
                        }
                        componentsParsed |= DV_BIT_BUILD_COMMIT;
                        break;
                }

                // don't remove the match string from the local_str until AFTER we parse it-- match[]es are an iterator into the searched string.
                int pos = match.position(0);
                int len = match.length(0);
                local_str.erase(pos, len);
                utils::trim(local_str);
            }
        }
    }

    return componentsParsed;
}

/**
 * simple check if two dev_info_t structs indicate equivelent/compatible hardware
 * Used primarily to determine if a firmware is compatible with a target device.
 * @param a
 * @param b
 * @return true if the two dev_info_t structs are "compatible", otherwise false
 */
bool utils::isDevInfoCompatible(const dev_info_t& a, const dev_info_t& b) {
    if (a.hardwareType != b.hardwareType)
        return false;
    if (a.hardwareVer[0] != b.hardwareVer[0])
        return false;
    if (a.hardwareVer[1] != b.hardwareVer[1])
        return false;
    if (a.hdwRunState != b.hdwRunState)         // don't forget to also confirm the run state - APP firmware is NOT THE SAME as Bootloader Firmware
        return false;
    return true;
}

/**
 * A simple convenience function converts the dev_info_t build date/time into a single uint64_t
 * that is still human-readable, but numerically significant, and suitable for sorting.
 * ie "[2024, 05, 01, 23, 18, 35]" = (uint64_t) 20240501231835
 * @param a the input dev_info_t from which the build date/time will be used
 * @return
 */
uint64_t utils::intDateTimeFromDevInfo(const dev_info_t& a, bool useMillis) {
    uint64_t aDateTime = 0;
    aDateTime = (a.buildYear < 100 ? 2000 : 1900) + a.buildYear;
    aDateTime = (aDateTime * 100) + a.buildMonth;
    aDateTime = (aDateTime * 100) + a.buildDay;
    aDateTime = (aDateTime * 100) + a.buildHour;
    aDateTime = (aDateTime * 100) + a.buildMinute;
    aDateTime = (aDateTime * 100) + a.buildSecond;
    if (useMillis)
        aDateTime = (aDateTime * 10000) + a.buildMillisecond;
    return aDateTime;
}


bool utils::devInfoHdwMatch(const dev_info_t &info1, const dev_info_t &info2)
{
    if (info1.serialNumber != info2.serialNumber)
    {
        return false;
    }

    for (int i = 0; i < 3; i++)
    {
        if (info1.hardwareVer[i] != info2.hardwareVer[i])
        {
            return false;
        }
    }

    if (info1.hardwareVariant != info2.hardwareVariant)
    {
        return false;
    }

    return true;
}

/**
 * Performs a series of tests, based on the flags bitmask, to determine if two dev_info_t structs are effective matches.
 * This is not a byte-for-byte match, but rather a filter of specific sets of fields within the dev_info_t struct to
 * make a determination of equality. For example, we can test is the main firmware version matches (major, minor, patch),
 * but disregard whether the build date/time matches, etc.
 * @param info1 the first dev_info_t to compare
 * @param info2 the second dev_info_t to compare with
 * @param flags a bitmask identifying the various fields to test, and other related comparison flags
 * @return true if the two match the specified flags, otherwise false.
 */
bool utils::devInfoVersionMatch(const dev_info_t &info1, const dev_info_t &info2, int flags) {
    bool match = (info1.buildType == info2.buildType);              // release type

    match = match && (info1.firmwareVer[0] == info2.firmwareVer[0]) && (info1.firmwareVer[1] == info2.firmwareVer[1]) && (info1.firmwareVer[2] == info2.firmwareVer[2]);
    match = (flags & DV_BIT_EXACT_MATCH) ? match && (info1.firmwareVer[3] == info2.firmwareVer[3]) : match;

    match = (flags & DV_BIT_BUILD_COMMIT) ? match && (info1.repoRevision == info2.repoRevision) : match;
    match = (flags & DV_BIT_BUILD_KEY) ? match && (info1.buildNumber == info2.buildNumber) : match;

    if (match && (flags & DV_BIT_PROTOCOL_VER)) {
        match = (info1.protocolVer[0] == info2.protocolVer[0]) && (info1.protocolVer[1] == info2.protocolVer[1]) && (info1.protocolVer[2] == info2.protocolVer[2]);
        match = (flags & DV_BIT_EXACT_MATCH) ? match && (info1.protocolVer[3] == info2.protocolVer[3]) : match;
    }

    if (match && (flags & DV_BIT_BUILD_DATE)) {
        uint64_t aDateTime = intDateTimeFromDevInfo(info1);
        uint64_t bDateTime = intDateTimeFromDevInfo(info2);

        if (!(flags & DV_BIT_BUILD_TIME)) {
            dev_info_t tmpInfo = info2; // make a copy we can modify
            // then set the time equal to the time of info1, so the times match
            tmpInfo.buildHour = info1.buildHour;
            tmpInfo.buildMinute = info1.buildMinute;
            tmpInfo.buildSecond = info1.buildSecond;
            bDateTime = intDateTimeFromDevInfo(tmpInfo);
        }

        // if NOT exact match, we'll allow upto a 5-minute difference between timestamps
        double delta = abs((double)bDateTime - (double)aDateTime);
        match = (delta <= ((flags & DV_BIT_EXACT_MATCH) ? 0 : 300.0));
    }

    return match;
}

/**
 * Compares the full firmware version (firmwareVer[0..3], build date/time, build key and build type) of
 * two dev_info_t structs. Equivalent to compareFirmwareVersions(a, b, 0xFFFF).
 * @param a dev_info_t representing a particular firmware version
 * @param b dev_info_t representing a particular firmware version
 * @return 0 if a and b are equal, >0 if a > b, and <0 if a < b. Only the sign is a reliable ordering.
 */
int64_t utils::compareFirmwareVersions(const dev_info_t& a, const dev_info_t& b) {
    return compareFirmwareVersions(a, b, 0xFFFF);
}

namespace {
/**
 * Scores one component of a version comparison as its sign placed at a bit position.
 * @param a the component value from the first version
 * @param b the component value from the second version
 * @param shift the bit position of this component in the combined result; each component must use a
 *   higher position than the sum of all lower ones, so that the highest differing component decides the sign
 * @return 0 if a == b, +(1 << shift) if a > b, and -(1 << shift) if a < b
 */
int64_t compareComponent(uint64_t a, uint64_t b, int shift) {
    if (a == b) return 0;
    return (a > b) ? ((int64_t)1 << shift) : -((int64_t)1 << shift);
}
}  // namespace

int64_t utils::compareFirmwareVersions(const dev_info_t& a, const dev_info_t& b, uint16_t fields) {
    int64_t result = 0;

    if (fields & DV_BIT_FIRMWARE_VER) {
        result += compareComponent(a.firmwareVer[0], b.firmwareVer[0], 56);
        result += compareComponent(a.firmwareVer[1], b.firmwareVer[1], 48);
        result += compareComponent(a.firmwareVer[2], b.firmwareVer[2], 32);
        result += compareComponent(a.firmwareVer[3], b.firmwareVer[3], 24);

        if (a.buildType && b.buildType) result += compareComponent(a.buildType, b.buildType, 0);
    }

    if (fields & (DV_BIT_BUILD_DATE | DV_BIT_BUILD_TIME)) result += compareComponent(intDateTimeFromDevInfo(a), intDateTimeFromDevInfo(b), 16);

    if (fields & DV_BIT_BUILD_KEY) result += compareComponent(a.buildNumber, b.buildNumber, 8);

    return result;
}

/**
 * Generates a detailed comparison, field-by-field, of two pointers of a particular DID.
 * @param did the Data ID of the data buffers to compare (A & B)
 * @param A a pointer to the first data buffer to compare
 * @param B a pointer to the second data buffer to compare
 * @param printDiff if true, print a detailed list of which fields were different, comparing their values.
 *   if false, no output it printed
 * @return true if the two data buffers match, otherwise false
 */
bool utils::compareDataIDs(uint32_t did, const uint8_t* A, const uint8_t* B, bool printDiff) {
    const data_set_t& dataInfo = *(cISDataMappings::DataSet(did));
    bool match = true;

    for (uint32_t i = 0; i < dataInfo.size; i++) {
        if (A[i] != B[i]) {
            // get the field Info given the current position; we should be able to determine the start and end of this field
            const data_info_t* fieldInfo = cISDataMappings::FieldInfoByOffset(did, i);
            if (fieldInfo) {
                if (printDiff) {
                    char valueBuff[32] = {};
                    std::string valueA = "<\?\?>", valueB = "<\?\?>";
                    std::string fieldName = (fieldInfo ? fieldInfo->name.c_str() : "<UNKNOWN>");
                    if (fieldInfo) {
                        cISDataMappings::DataToString(*fieldInfo, NULL, A, valueBuff, 0, false);
                        valueA = std::string(valueBuff);

                        cISDataMappings::DataToString(*fieldInfo, NULL, B, valueBuff, 0, false);
                        valueB = std::string(valueBuff);
                    }
                    printf("%s field '%s' mismatch: %s (A) != %s (B) (offset %d, size %d)\n",cISDataMappings::DataName(did), fieldName.c_str(), valueA.c_str(), valueB.c_str(), fieldInfo->offset, fieldInfo->size);
                    match = false;
                }
                i = fieldInfo->offset + fieldInfo->size;
            }
        }
    }
    return match;
}

std::string utils::getPortMonitorDescription(uint8_t portInfo) {
    static std::vector<std::string> portTypeNames = { "???", "SER", "USB", "SPI", "I2C", "CAN" };
    return utils::string_format("%s.%d", portTypeNames[(portInfo >> 4) & 0x0F].c_str(), portInfo & 0x0F);
}


/**
 * Compared two dev_info_t structs, and returns an bitmap indicating which fields match
 * @param info1
 * @param info2
 * @return a uint32_t with each bit indicating a match of a specific field in the struct
 */
uint32_t utils::compareDevInfo(const dev_info_t& info1, const dev_info_t& info2) {
    uint32_t match = 0;

    match |= (((info1.reserved          == info2.reserved)          & 1) << 0);

    match |= (((info1.hardwareType      == info2.hardwareType)      & 1) << 1);
    match |= (((info1.hdwRunState       == info2.hdwRunState)       & 1) << 2);

    match |= (((info1.serialNumber      == info2.serialNumber)      & 1) << 3);

    match |= (((info1.hardwareVer[0]    == info2.hardwareVer[0])    & 1) << 4);
    match |= (((info1.hardwareVer[1]    == info2.hardwareVer[1])    & 1) << 5);
    match |= (((info1.hardwareVer[2]    == info2.hardwareVer[2])    & 1) << 6);
    match |= (((info1.hardwareVariant   == info2.hardwareVariant)   & 1) << 7);

    match |= (((info1.firmwareVer[0]    == info2.firmwareVer[0])    & 1) << 8);
    match |= (((info1.firmwareVer[1]    == info2.firmwareVer[1])    & 1) << 9);
    match |= (((info1.firmwareVer[2]    == info2.firmwareVer[2])    & 1) << 10);
    match |= (((info1.firmwareVer[3]    == info2.firmwareVer[3])    & 1) << 11);

    match |= (((info1.buildNumber       == info2.buildNumber)       & 1) << 12);

    match |= (((info1.protocolVer[0]    == info2.protocolVer[0])    & 1) << 13);
    match |= (((info1.protocolVer[1]    == info2.protocolVer[1])    & 1) << 14);
    match |= (((info1.protocolVer[2]    == info2.protocolVer[2])    & 1) << 15);
    match |= (((info1.protocolVer[3]    == info2.protocolVer[3])    & 1) << 16);

    match |= (((!strncmp(info1.manufacturer, info2.manufacturer, DEVINFO_MANUFACTURER_STRLEN))    & 1) << 17);

    match |= (((info1.buildType         == info2.buildType)         & 1) << 18);

    match |= (((info1.buildYear         == info2.buildYear)         & 1) << 19);
    match |= (((info1.buildMonth        == info2.buildMonth)        & 1) << 20);
    match |= (((info1.buildDay          == info2.buildDay)          & 1) << 21);

    match |= (((info1.buildHour         == info2.buildHour)         & 1) << 22);
    match |= (((info1.buildMinute       == info2.buildMinute)       & 1) << 23);
    match |= (((info1.buildSecond       == info2.buildSecond)       & 1) << 24);
    match |= (((info1.buildMillisecond  == info2.buildMillisecond)  & 1) << 25);

    match |= (((!strncmp(info1.addInfo, info2.addInfo, DEVINFO_ADDINFO_STRLEN))    & 1) << 26);

    return match;
}

bool utils::validDomainName(const std::string& domainName) {
    static const std::regex regexp(R"(^(((?!-))(xn--|_)?[a-z0-9-]{0,61}[a-z0-9]{1,1}\.)*(xn--)?([a-z0-9][a-z0-9\-]{0,60}|[a-z0-9-]{1,30}\.[a-z]{2,})$)");
    std::smatch match;
    return (domainName.length() < 255) && std::regex_match(domainName, match, regexp);
}

std::string utils::percentDecode(const std::string& s) {
    auto hexVal = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };

    std::string out;
    out.reserve(s.size());
    for (size_t i = 0; i < s.size(); i++) {
        if (s[i] == '%' && i + 2 < s.size()) {
            const int hi = hexVal(s[i + 1]);
            const int lo = hexVal(s[i + 2]);
            if (hi >= 0 && lo >= 0) {
                out += static_cast<char>((hi << 4) | lo);
                i += 2;
                continue;
            }
        }
        out += s[i];
    }
    return out;
}

utils::UriParts utils::parseUri(const std::string& uriStr) {
    UriParts out;
    const FIX8::uri uri{uriStr};

    if (uri.has_scheme())
        out.scheme.assign(uri.get_scheme());

    if (uri.has_host()) {
        std::string host{uri.get_host()};
        // IPv6 literals are returned wrapped in brackets (e.g. "[::1]") - strip them
        if (host.size() > 1 && host.front() == '[' && host.back() == ']')
            host = host.substr(1, host.size() - 2);
        out.host = std::move(host);
    }

    if (uri.has_port()) {
        // FIX8::uri does not validate that the port is numeric, so guard against a
        // malformed/out-of-range value (which would otherwise throw out of std::stoi).
        try {
            int parsed = std::stoi(std::string{uri.get_port()}, nullptr, 10);
            if (parsed > 0 && parsed <= 65535)
                out.port = parsed;
        } catch (const std::exception&) {
            // leaves out.port == -1
        }
    }

    // Userinfo must be percent-encoded in a URI (e.g. a password containing '@', ':' or '/'), but callers
    // need the actual credentials (e.g. for HTTP Basic auth), so decode it here.
    if (uri.has_user())
        out.user = percentDecode(std::string{uri.get_user()});
    if (uri.has_password())
        out.password = percentDecode(std::string{uri.get_password()});
    if (uri.has_path())
        out.path.assign(uri.get_path());
    if (uri.has_query())
        out.query.assign(uri.get_query());

    return out;
}

utils::UriParts utils::parseUri(const std::string& uriStr, const std::string& defaultsUri) {
    UriParts out = parseUri(uriStr);
    const UriParts def = parseUri(defaultsUri);

    if (!out.hasScheme())       out.scheme = def.scheme;
    if (!out.hasHost())         out.host = def.host;
    if (!out.hasPort())         out.port = def.port;
    if (out.user.empty())       out.user = def.user;
    if (out.password.empty())   out.password = def.password;
    if (out.path.empty())       out.path = def.path;
    if (out.query.empty())      out.query = def.query;

    return out;
}

std::string utils::encodeSTM32UID(const uint32_t uid[3]) {
    // STM32 UID is 3x 32-bit registers stored as little-endian.
    // UUID encoding:
    //   Field 1 (8 hex): uid[0] bytes in LE order, swapped to BE
    //   Field 2 (4 hex): first 2 bytes of uid[1] in LE order, swapped to BE
    //   Field 3 (4 hex): constant 0x8EF4
    //   Field 4 (4 hex): constant 0x996B
    //   Field 5 (12 hex): remaining bytes from uid[1] and uid[2]

    uint8_t bytes[12];
    // Write uid registers as little-endian bytes
    for (int i = 0; i < 3; i++) {
        bytes[i * 4 + 0] = (uint8_t)(uid[i] >> 0);
        bytes[i * 4 + 1] = (uint8_t)(uid[i] >> 8);
        bytes[i * 4 + 2] = (uint8_t)(uid[i] >> 16);
        bytes[i * 4 + 3] = (uint8_t)(uid[i] >> 24);
    }

    // Field 1: uid[0] bytes swapped to big-endian (reverse the 4 LE bytes)
    // Field 2: first 2 bytes of uid[1] swapped to big-endian (reverse the 2 LE bytes)
    char buf[48];
    snprintf(buf, sizeof(buf),
             "%02x%02x%02x%02x-%02x%02x-8EF4-996B-%02x%02x%02x%02x%02x%02x",
             bytes[3], bytes[2], bytes[1], bytes[0],    // uid[0] BE
             bytes[5], bytes[4],                          // uid[1] first 2 bytes BE
             bytes[6], bytes[7],                          // uid[1] last 2 bytes (remaining)
             bytes[8], bytes[9], bytes[10], bytes[11]);   // uid[2] all 4 bytes

    return std::string(buf);
}

std::string utils::generateUUIDv4() {
    // Simple UUID v4 generator using rand()
    static bool seeded = false;
    if (!seeded) {
        srand((unsigned int)time(nullptr));
        seeded = true;
    }

    auto randByte = []() -> uint8_t { return (uint8_t)(rand() & 0xFF); };

    uint8_t bytes[16];
    for (auto& b : bytes)
        b = randByte();

    // Set version (4) and variant (10xx)
    bytes[6] = (bytes[6] & 0x0F) | 0x40;  // version 4
    bytes[8] = (bytes[8] & 0x3F) | 0x80;  // variant 10xx

    char buf[48];
    snprintf(buf, sizeof(buf),
             "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
             bytes[0], bytes[1], bytes[2], bytes[3],
             bytes[4], bytes[5],
             bytes[6], bytes[7],
             bytes[8], bytes[9],
             bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15]);

    return std::string(buf);
}

std::string utils::generateUUIDv7(uint64_t unixTimeMs) {
    static std::mt19937_64 rng{std::random_device{}()};
    static std::mutex rngMutex;

    uint8_t bytes[16];
    {
        std::lock_guard<std::mutex> lock(rngMutex);
        uint64_t r0 = rng(), r1 = rng();
        for (int i = 0; i < 8; i++) {
            bytes[8 + i] = (uint8_t)(r0 >> (8 * i));
        }
        bytes[6] = (uint8_t)(r1);
        bytes[7] = (uint8_t)(r1 >> 8);
    }

    // 48-bit big-endian millisecond timestamp
    for (int i = 0; i < 6; i++)
        bytes[i] = (uint8_t)(unixTimeMs >> (8 * (5 - i)));

    bytes[6] = (bytes[6] & 0x0F) | 0x70;  // version 7
    bytes[8] = (bytes[8] & 0x3F) | 0x80;  // variant 10xx

    char buf[48];
    snprintf(buf, sizeof(buf),
             "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
             bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
             bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15]);
    return std::string(buf);
}

std::string utils::deterministicCalUuid(int64_t unixTimeMs, const std::string& hwType, uint32_t serialNumber, const std::string& manfUid) {
    std::string name = hwType + ":" + std::to_string(serialNumber) + ":" + manfUid + ":" + std::to_string(unixTimeMs);
    md5hash_t d;
    md5_hash(d, (uint32_t)name.size(), reinterpret_cast<uint8_t*>(&name[0]));

    uint8_t bytes[16];
    for (int i = 0; i < 6; i++) bytes[i] = (uint8_t)((uint64_t)unixTimeMs >> (8 * (5 - i)));  // 48-bit big-endian millisecond timestamp
    bytes[6] = (uint8_t)(0x70 | (d.bytes[0] & 0x0F));                                         // version 7
    bytes[7] = d.bytes[1];
    bytes[8] = (uint8_t)(0x80 | (d.bytes[2] & 0x3F));  // variant 10xx
    memcpy(bytes + 9, d.bytes + 3, 7);

    char buf[48];
    snprintf(buf, sizeof(buf), "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x", bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7], bytes[8],
             bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15]);
    return std::string(buf);
}

/**
 * Days from 1970-01-01 to a date in the proleptic Gregorian calendar (Howard Hinnant's days_from_civil).
 * @param year four-digit year
 * @param month 1 to 12
 * @param day day of the month
 * @return the day count, negative before 1970
 */
static int64_t daysFromCivil(int year, int month, int day) {
    year -= (month <= 2) ? 1 : 0;
    const int64_t era = (year >= 0 ? year : year - 399) / 400;
    const int64_t yearOfEra = year - era * 400;
    const int64_t dayOfYear = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
    const int64_t dayOfEra = yearOfEra * 365 + yearOfEra / 4 - yearOfEra / 100 + dayOfYear;
    return era * 146097 + dayOfEra - 719468;
}

/**
 * The number of days in a month.
 * @param year four-digit year
 * @param month 1 to 12
 */
static int daysInMonth(int year, int month) {
    static const int DAYS[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    const bool leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
    return (month == 2 && leap) ? 29 : DAYS[month - 1];
}

/**
 * The day of the month of a month's n-th Sunday, or of its last Sunday.
 * @param year four-digit year
 * @param month 1 to 12
 * @param n 1 for the first Sunday, 2 for the second, ...; 0 for the last
 */
static int sundayOfMonth(int year, int month, int n) {
    auto weekday = [](int64_t days) { return (int)(((days % 7) + 11) % 7); };  // 0 = Sunday; 1970-01-01 was a Thursday
    if (n > 0) return 1 + (7 - weekday(daysFromCivil(year, month, 1))) % 7 + 7 * (n - 1);
    const int last = daysInMonth(year, month);
    return last - weekday(daysFromCivil(year, month, last));
}

bool utils::usMountainTimeToUnixMs(int year, int month, int day, int hour, int minute, int second, int64_t& unixMs) {
    if (month < 1 || month > 12 || day < 1 || day > daysInMonth(year, month) || hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59) return false;

    const bool rules2007 = (year >= 2007);
    const int startMonth = rules2007 ? 3 : 4;
    const int endMonth = rules2007 ? 11 : 10;
    const int start = startMonth * 100 + sundayOfMonth(year, startMonth, rules2007 ? 2 : 1);
    const int end = endMonth * 100 + sundayOfMonth(year, endMonth, rules2007 ? 1 : 0);
    const int date = month * 100 + day;

    bool daylight;
    if (date == start) {
        if (hour == 2) return false;  // 02:00 jumps to 03:00
        daylight = (hour >= 3);
    } else if (date == end) {
        daylight = (hour < 2);  // 01:00-01:59 happens twice; the first time is daylight time
    } else {
        daylight = (date > start && date < end);
    }

    const int64_t utcOffsetSeconds = (daylight ? -6 : -7) * 3600;
    const int64_t localSeconds = daysFromCivil(year, month, day) * 86400 + hour * 3600 + minute * 60 + second;
    unixMs = (localSeconds - utcOffsetSeconds) * 1000;
    return true;
}

std::string utils::unixMsToRfc3339(int64_t unixMs) {
    constexpr int64_t MS_PER_DAY = 86400000;
    constexpr int64_t MS_PER_HOUR = 3600000;
    constexpr int64_t MS_PER_MINUTE = 60000;
    constexpr int64_t MS_PER_SECOND = 1000;
    constexpr int64_t DAYS_FROM_0000_03_01_TO_1970_01_01 = 719468;  // the civil calendar below counts from 0000-03-01

    // Whole days since 1970-01-01 and the time within the day, rounded toward negative infinity so that times before 1970 work.
    int64_t days = unixMs / MS_PER_DAY;
    int64_t msOfDay = unixMs % MS_PER_DAY;
    if (msOfDay < 0) {
        msOfDay += MS_PER_DAY;
        days -= 1;
    }

    // Calendar date from the day count (Howard Hinnant's civil_from_days). It does not use gmtime_s, which rejects negative times
    // on Windows, so every platform gives the same answer.
    days += DAYS_FROM_0000_03_01_TO_1970_01_01;
    const int64_t era = (days >= 0 ? days : days - 146096) / 146097;
    const int64_t dayOfEra = days - era * 146097;                                                         // [0, 146096]
    const int64_t yearOfEra = (dayOfEra - dayOfEra / 1460 + dayOfEra / 36524 - dayOfEra / 146096) / 365;  // [0, 399]
    const int64_t dayOfYear = dayOfEra - (365 * yearOfEra + yearOfEra / 4 - yearOfEra / 100);             // [0, 365], from March 1st
    const int64_t monthIndex = (5 * dayOfYear + 2) / 153;                                                 // [0, 11], March is 0
    const int day = (int)(dayOfYear - (153 * monthIndex + 2) / 5 + 1);
    const int month = (int)(monthIndex < 10 ? monthIndex + 3 : monthIndex - 9);
    const int year = (int)(yearOfEra + era * 400 + (month <= 2 ? 1 : 0));

    const int hour = (int)(msOfDay / MS_PER_HOUR);
    const int minute = (int)(msOfDay % MS_PER_HOUR / MS_PER_MINUTE);
    const int second = (int)(msOfDay % MS_PER_MINUTE / MS_PER_SECOND);
    const int ms = (int)(msOfDay % MS_PER_SECOND);
    return utils::string_format("%04d-%02d-%02dT%02d:%02d:%02d.%03dZ", year, month, day, hour, minute, second, ms);
}

std::string utils::manfUidToString(const uint32_t uid[4]) {
    static const char hex[] = "0123456789abcdef";
    std::string out;
    out.reserve(32);
    for (int w = 0; w < 4; w++) {
        for (int b = 0; b < 4; b++) {      // little-endian: least significant byte first
            uint8_t v = (uint8_t)(uid[w] >> (8 * b));
            out.push_back(hex[v >> 4]);
            out.push_back(hex[v & 0x0F]);
        }
    }
    return out;
}

bool utils::manfUidIsSet(const uint32_t uid[4]) {
    bool anyNonZero = false, anyNotOnes = false;
    for (int w = 0; w < 4; w++) {
        anyNonZero |= (uid[w] != 0);
        anyNotOnes |= (uid[w] != 0xFFFFFFFFu);
    }
    return anyNonZero && anyNotOnes;
}

bool utils::manfDateToRfc3339(const char date[16], std::string& rfc3339) {
    // "YYYYMMDDHHMMSSZ": 14 digits, then 'Z', then NUL padding
    for (int i = 0; i < 14; i++)
        if (date[i] < '0' || date[i] > '9')
            return false;
    if (date[14] != 'Z' || (date[15] != '\0'))
        return false;

    auto num = [&](int pos, int len) { int v = 0; for (int i = 0; i < len; i++) v = v * 10 + (date[pos + i] - '0'); return v; };
    int year = num(0, 4), month = num(4, 2), day = num(6, 2), hour = num(8, 2), minute = num(10, 2), second = num(12, 2);
    if (year < 2000 || month < 1 || month > 12 || day < 1 || day > 31 || hour > 23 || minute > 59 || second > 59)
        return false;

    char buf[24];
    snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ", year, month, day, hour, minute, second);
    rfc3339 = buf;
    return true;
}

std::string utils::globToRegex(const std::string& globs) {
    if (globs.empty())
        return "(.+)";      // match everything, matching PortManager::discoverPorts()'s own default

    // Split on ',' locally rather than pulling ISUtilities.h in here just for splitString().
    std::vector<std::string> parts;
    for (size_t start = 0; start <= globs.size(); ) {
        size_t comma = globs.find(',', start);
        if (comma == std::string::npos) {
            parts.push_back(globs.substr(start));
            break;
        }
        parts.push_back(globs.substr(start, comma - start));
        start = comma + 1;
    }

    std::string pattern;
    for (const std::string& glob : parts) {
        if (glob.empty())
            continue;
        if (!pattern.empty())
            pattern += "|";
        for (char c : glob) {
            switch (c) {
                case '*': pattern += ".*"; break;
                case '?': pattern += '.';  break;
                default:
                    if (strchr("\\^$.|+()[]{}", c))
                        pattern += '\\';    // literal: these are names, not expressions
                    pattern += c;
                    break;
            }
        }
    }

    return pattern.empty() ? "(.+)" : pattern;
}

/** Bit groups of ioConfig/ioConfig2 that render as a single token, so a changed subfield renders its whole group. */
#define IOCFG_GNSS1_GROUP  ((uint32_t)((IO_CONFIG_GNSS_TYPE_MASK << IO_CONFIG_GNSS1_TYPE_OFFSET) | (IO_CONFIG_GNSS_SOURCE_MASK << IO_CONFIG_GNSS1_SOURCE_OFFSET) | IO_CFG_GNSS1_PPS_SOURCE_BITMASK | IO_CONFIG_GNSS1_NO_INIT))
#define IOCFG_GNSS2_GROUP  ((uint32_t)((IO_CONFIG_GNSS_TYPE_MASK << IO_CONFIG_GNSS2_TYPE_OFFSET) | (IO_CONFIG_GNSS_SOURCE_MASK << IO_CONFIG_GNSS2_SOURCE_OFFSET) | IO_CONFIG_GNSS2_NO_INIT))
#define IOCFG2_GNSS2_GROUP ((uint8_t)(IO_CFG2_GNSS2_PPS_SOURCE_BITMASK | IO_CFG2_USE_GNSS2_AS_SOURCE))

const char* utils::platformTypeName(uint8_t platformType) {
    switch (platformType) {
        case PLATFORM_CFG_TYPE_NONE:                return "none";
        case PLATFORM_CFG_TYPE_BRK_GPX:             return "BRK-GPX";
        case PLATFORM_CFG_TYPE_BRK_2_X20:           return "BRK-X20";
        case PLATFORM_CFG_TYPE_BRK_2_SG5:           return "BRK-SG5";
        case PLATFORM_CFG_TYPE_RUG4_X20:            return "RUG4-X20";
        case PLATFORM_CFG_TYPE_RUG4_SG5:            return "RUG4-SG5";
        case PLATFORM_CFG_TYPE_RUG4_GPX:            return "RUG4-GPX";
        case PLATFORM_CFG_TYPE_RUGn_G0:             return "RUGn-G0";
        case PLATFORM_CFG_TYPE_RUG3_G1:             return "RUG3-G1";
        case PLATFORM_CFG_TYPE_RUG3_G2:             return "RUG3-G2";
        case PLATFORM_CFG_TYPE_EVB2_G2:             return "EVB2-G2";
        case PLATFORM_CFG_TYPE_TBED3:               return "TBED3";
        case PLATFORM_CFG_TYPE_IG1_0_G2:            return "IG1.0-G2";
        case PLATFORM_CFG_TYPE_IG1_G1:              return "IG1.1-G1";
        case PLATFORM_CFG_TYPE_IG1_G2:              return "IG1.1-G2";
        case PLATFORM_CFG_TYPE_IG2:                 return "IG2";
        case PLATFORM_CFG_TYPE_LAMBDA_G1:           return "LAMBDA-G1";
        case PLATFORM_CFG_TYPE_LAMBDA_G2:           return "LAMBDA-G2";
        case PLATFORM_CFG_TYPE_TBED2_G1_W_LAMBDA:   return "TBED2-G1-LAMBDA";
        case PLATFORM_CFG_TYPE_TBED2_G2_W_LAMBDA:   return "TBED2-G2-LAMBDA";
        case PLATFORM_CFG_TYPE_IG2_1:               return "IG2.1";
        default:                                    return nullptr;   // includes 4, an unassigned gap
    }
}

std::string utils::platformDescription(uint32_t platformConfig, int flags) {
    uint8_t type = (uint8_t)(platformConfig & PLATFORM_CFG_TYPE_MASK);
    if (type == PLATFORM_CFG_TYPE_NONE)
        return std::string();

    const char* name = platformTypeName(type);
    std::string out = name ? name : string_format("PT-%u", (unsigned)type);

    if (flags & CFGI_VERBOSE) {
        uint8_t preset = (uint8_t)((platformConfig & PLATFORM_CFG_PRESET_MASK) >> PLATFORM_CFG_PRESET_OFFSET);
        out += string_format(":%u", (unsigned)preset);
        if (platformConfig & PLATFORM_CFG_TYPE_FROM_MANF_OTP)
            out += " (OTP)";
    }
    return out;
}

/**
 * Names an ioConfig GNSS receiver type for display.
 *
 * Used when rendering an ioConfig's GNSS fields. A value the enum does not define is shown as its
 * number, so an unexpected configuration stays visible.
 *
 * @param type  the IO_CONFIG_GNSS_TYPE_* value
 * @return the type's name, or "T<n>" for a value the enum does not define
 */
static std::string gnssTypeName(uint32_t type) {
    switch (type) {
        case IO_CONFIG_GNSS_TYPE_NONE:          return "none";
        case IO_CONFIG_GNSS_TYPE_UBLOX:         return "uBlox";
        case IO_CONFIG_GNSS_TYPE_NMEA:          return "NMEA";
        case IO_CONFIG_GNSS_TYPE_GPX:           return "GPX";
        case IO_CONFIG_GNSS_TYPE_SEPTENTRIO:    return "Septentrio";
        case IO_CONFIG_GNSS_TYPE_ISB:           return "ISB";
        case IO_CONFIG_GNSS_TYPE_NOVATEL:       return "NovAtel";
        default:                                return utils::string_format("T%u", (unsigned)type);
    }
}

/** @return the eIoConfig GNSS source name, or "Sn" for a value the enum does not define (1 and 2 are unassigned) */
static std::string gnssSourceName(uint32_t source) {
    switch (source) {
        case IO_CONFIG_GNSS_SOURCE_DISABLE: return "off";
        case IO_CONFIG_GNSS_SOURCE_SER0:    return "Ser0";
        case IO_CONFIG_GNSS_SOURCE_SER1:    return "Ser1";
        case IO_CONFIG_GNSS_SOURCE_SER2:    return "Ser2";
        default:                            return utils::string_format("S%u", (unsigned)source);
    }
}

/** @return the pin name carrying GNSS1's timepulse, or "Pn" for a value the enum does not define */
static std::string pps1PinName(uint32_t src) {
    switch (src) {
        case IO_CFG_GNSS1_PPS_SOURCE_DISABLED:  return "off";
        case IO_CFG_GNSS1_PPS_SOURCE_G15:       return "G15";
        case IO_CFG_GNSS1_PPS_SOURCE_G2:        return "G2";
        case IO_CFG_GNSS1_PPS_SOURCE_G5:        return "G5";
        case IO_CFG_GNSS1_PPS_SOURCE_G12:       return "G12";
        case IO_CFG_GNSS1_PPS_SOURCE_G9:        return "G9";
        default:                                return utils::string_format("P%u", (unsigned)src);
    }
}

/** @return the pin name carrying GNSS2's timepulse */
static std::string pps2PinName(uint32_t src) {
    switch (src) {
        case IO_CFG2_GNSS2_PPS_SOURCE_DISABLED: return "off";
        case IO_CFG2_GNSS2_PPS_SOURCE_G8:       return "G8";
        case IO_CFG2_GNSS2_PPS_SOURCE_G11:      return "G11";
        case IO_CFG2_GNSS2_PPS_SOURCE_G13:      return "G13";
        default:                                return utils::string_format("P%u", (unsigned)src);
    }
}

std::string utils::ioConfigDescription(uint32_t ioConfig, uint8_t ioConfig2, uint32_t platformConfig, int flags) {
    // The baseline the platform implies. IO_CONFIG_DEFAULT first, because the mapper is an overlay
    // that sets only the platform-derived GNSS fields -- the same order nvm_flash_cfg_defaults()
    // uses. Without the seed, the pin-function fields of a stock board read as deviations.
    uint32_t baseIo = IO_CONFIG_DEFAULT;
    uint8_t baseIo2 = 0;
    imxPlatformConfigToFlashCfgIoConfig(&baseIo, &baseIo2, platformConfig);

    const bool verbose = (flags & CFGI_VERBOSE) != 0;
    const uint32_t deltaIo = ioConfig ^ baseIo;
    const uint8_t deltaIo2 = (uint8_t)(ioConfig2 ^ baseIo2);
    std::vector<std::string> parts;

    const uint32_t g1type = IO_CONFIG_GNSS1_TYPE(ioConfig);
    const uint32_t g2type = IO_CONFIG_GNSS2_TYPE(ioConfig);

    if (verbose && (g1type == IO_CONFIG_GNSS_TYPE_NONE) && (g2type == IO_CONFIG_GNSS_TYPE_NONE))
        parts.push_back("no GNSS");

    if (verbose || (deltaIo & IOCFG_GNSS1_GROUP)) {
        if (verbose || (g1type != IO_CONFIG_GNSS_TYPE_NONE)) {
            std::string s = "GNSS1=" + gnssTypeName(g1type) + "@" + gnssSourceName(IO_CONFIG_GNSS1_SOURCE(ioConfig));
            uint32_t pps = IO_CFG_GNSS1_PPS_SOURCE(ioConfig);
            if (verbose || (pps != IO_CFG_GNSS1_PPS_SOURCE_DISABLED))
                s += " PPS1=" + pps1PinName(pps);
            if (ioConfig & IO_CONFIG_GNSS1_NO_INIT)
                s += " no-init";
            parts.push_back(s);
        }
    }

    if (verbose || (deltaIo & IOCFG_GNSS2_GROUP) || (deltaIo2 & IOCFG2_GNSS2_GROUP)) {
        if (verbose || (g2type != IO_CONFIG_GNSS_TYPE_NONE)) {
            std::string s = "GNSS2=" + gnssTypeName(g2type) + "@" + gnssSourceName(IO_CONFIG_GNSS2_SOURCE(ioConfig));
            uint32_t pps2 = IO_CFG2_GNSS2_PPS_SOURCE(ioConfig2);
            if (verbose || (pps2 != IO_CFG2_GNSS2_PPS_SOURCE_DISABLED))
                s += " PPS2=" + pps2PinName(pps2);
            if (ioConfig & IO_CONFIG_GNSS2_NO_INIT)
                s += " no-init";
            if (ioConfig2 & IO_CFG2_USE_GNSS2_AS_SOURCE)
                s += " nmea-src";
            parts.push_back(s);
        }
    }

    // SPI is selected by a value of the G5,G8 field and overrides G6,G7, so it renders as its own
    // token and suppresses the G6,G7 one rather than printing a contradiction.
    const bool spi = ((ioConfig & IO_CONFIG_G5G8_MASK) == IO_CONFIG_G5G8_G6G7_SPI_ENABLE);
    const bool spiBase = ((baseIo & IO_CONFIG_G5G8_MASK) == IO_CONFIG_G5G8_G6G7_SPI_ENABLE);
    if (verbose || (spi != spiBase)) {
        if (spi)
            parts.push_back("SPI");
    }

    if (verbose || (deltaIo & IO_CONFIG_G1G2_MASK)) {
        const char* fn = "off";
        switch (ioConfig & IO_CONFIG_G1G2_MASK) {
            case IO_CONFIG_G1G2_STROBE_INPUT_G2:    fn = "strobe-G2"; break;
            case IO_CONFIG_G1G2_CAN_BUS:            fn = "CAN";       break;
            case IO_CONFIG_G1G2_COM2:               fn = "COM2";      break;
            case IO_CONFIG_G1G2_I2C:                fn = "I2C";       break;
            default: break;
        }
        parts.push_back(std::string("G1G2=") + fn);
    }

    if (!spi && (verbose || (deltaIo & IO_CONFIG_G6G7_MASK)))
        parts.push_back(std::string("G6G7=") + (((ioConfig & IO_CONFIG_G6G7_MASK) == IO_CONFIG_G6G7_COM1) ? "COM1" : "off"));

    if (verbose || (deltaIo & IO_CONFIG_G9_MASK)) {
        const char* fn = "off";
        switch (ioConfig & IO_CONFIG_G9_MASK) {
            case IO_CONFIG_G9_STROBE_INPUT:         fn = "strobe-in"; break;
            case IO_CONFIG_G9_STROBE_OUTPUT_NAV:    fn = "nav-out";   break;
            case IO_CONFIG_G9_SPI_DRDY:             fn = "SPI-DRDY";  break;
            default: break;
        }
        parts.push_back(std::string("G9=") + fn);
    }

    // Pin-level detail below is VERBOSE-only: a strobe or encoder difference is rarely what a reader
    // of a device description is after, and including it crowds out the GNSS routing that usually is.
    if (verbose) {
        const char* g5g8 = "off";
        switch (ioConfig & IO_CONFIG_G5G8_MASK) {
            case IO_CONFIG_G5G8_STROBE_INPUT_G5:    g5g8 = "strobe-G5";    break;
            case IO_CONFIG_G5G8_STROBE_INPUT_G8:    g5g8 = "strobe-G8";    break;
            case IO_CONFIG_G5G8_STROBE_INPUT_G5_G8: g5g8 = "strobe-G5+G8"; break;
            case IO_CONFIG_G5G8_G6G7_SPI_ENABLE:    g5g8 = "SPI";          break;
            case IO_CONFIG_G5G8_QDEC_INPUT:         g5g8 = "QDEC";         break;
            default: break;
        }
        parts.push_back(std::string("G5G8=") + g5g8);
        parts.push_back(std::string("G15=") + ((ioConfig & IO_CONFIG_G15_STROBE_INPUT) ? "strobe-in" : "off"));
        parts.push_back(std::string("strobe=") + ((ioConfig & IO_CONFIG_STROBE_TRIGGER_HIGH) ? "rising" : "falling"));
        parts.push_back(std::string("G11=") + (((ioConfig2 >> IO_CFG2_G11_OFFSET) & IO_CFG2_G11_MASK) ? "strobe-in" : "SWDIO"));
        parts.push_back(string_format("G12=%u", (unsigned)((ioConfig2 >> IO_CFG2_G12_OFFSET) & IO_CFG2_G12_MASK)));
        parts.push_back(string_format("G13=%u", (unsigned)((ioConfig2 >> IO_CFG2_G13_OFFSET) & IO_CFG2_G13_MASK)));
        // Marked unresolved: this field is an input only when no preset is selected, and nothing
        // keeps it in step with an active preset.
        parts.push_back(string_format("ioexp~0x%02X",
            (unsigned)((platformConfig & PLATFORM_CFG_RUG_IOEXP_BIT_MASK) >> PLATFORM_CFG_RUG_IOEXP_BIT_OFFSET)));
    }

    std::string out;
    for (size_t i = 0; i < parts.size(); i++)
        out += (i ? ", " : "") + parts[i];
    return out;
}

std::string utils::imxConfigDescription(const nvm_flash_cfg_t& cfg, int flags) {
    // An unsynchronised flash config has not been read from the device, so none of its fields
    // describe anything yet.
    if (cfg.checksum == 0xFFFFFFFF)
        return std::string();

    std::string out = platformDescription(cfg.platformConfig, flags);
    std::string io = ioConfigDescription(cfg.ioConfig, cfg.ioConfig2, cfg.platformConfig, flags);
    if (!io.empty()) {
        if (!out.empty())
            out += " ";
        out += "[" + io + "]";
    }
    return out;
}
