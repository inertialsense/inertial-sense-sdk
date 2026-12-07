/**
 * @file ISDeviceCal.cpp
 * @brief This file contains the implementation of the ISDeviceCal class, which provides
 * functionality to load and save device calibration data from/to JSON files. It handles
 * different versions of calibration data formats and provides a structured way to manage
 * sensor calibration information, including orthonormalization, temperature compensation,
 * and motion calibration.
 *
 * The file includes helper functions for string manipulation, file system operations,
 * and matrix/vector conversions, which are essential for parsing and generating the
 * JSON calibration files.
 *
 * @author Inertial Sense, Inc.
 * @copyright Copyright (c) 2025-2026 Inertial Sense, Inc. All rights reserved.
 */

#include "ISDeviceCal.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <cstring>
#include <cstdarg>
#include <regex>
#include <sys/stat.h>
#include <sys/types.h>
#ifdef _WIN32
#include <direct.h>
#define mkdir(dir, mode) _mkdir(dir)
#else
#include <errno.h>
#endif

#include "com_manager.h"
#include "ISDevice.h"
#include "ISLogFile.h"
#include "IS_calibration_convert.h"

using namespace std;
using json = nlohmann::json;

// Macro for checking if a 3-element vector is all zeros
#define VEC3_ALL_ZERO(v) ((v)[0] == 0.0f && (v)[1] == 0.0f && (v)[2] == 0.0f)

// Maximum number of consecutive send failures per step before aborting the upload.
#define MAX_UPLOAD_SEND_RETRIES 50

// Helper function prototypes
static std::vector<std::string> split(const std::string& s, char delimiter);
static std::string getFilename(const std::string& path);
static std::string getParentPath(const std::string& path);
static bool createDirectoryRecursive(const std::string& path);
static bool mat3x3_IsIdentity(const float* mat);

/**
 * @brief Splits a string by a delimiter.
 * @param s The string to split.
 * @param delimiter The character to split the string by.
 * @return A vector of strings.
 */
static std::vector<std::string> split(const std::string& s, char delimiter) {
    std::vector<std::string> tokens;
    std::string token;
    std::istringstream tokenStream(s);
    while (std::getline(tokenStream, token, delimiter)) {
        tokens.push_back(token);
    }
    return tokens;
}

/**
 * @brief Extracts the filename from a file path.
 * @param path The file path.
 * @return The filename.
 */
static std::string getFilename(const std::string& path) {
    size_t pos = path.find_last_of("/\\");
    if (pos != std::string::npos) {
        return path.substr(pos + 1);
    }
    return path;
}

/**
 * @brief Gets the parent directory of a file path.
 * @param path The file path.
 * @return The parent directory path.
 */
static std::string getParentPath(const std::string& path) {
    size_t pos = path.find_last_of("/\\");
    if (pos != std::string::npos) {
        return path.substr(0, pos);
    }
    return ".";
}

/**
 * @brief Recursively creates a directory.
 * @param path The directory path to create.
 * @return True if the directory was created successfully or already exists, false otherwise.
 */
static bool createDirectoryRecursive(const std::string& path) {
    if (path.empty()) return true;
    
    struct stat info;
    if (stat(path.c_str(), &info) == 0 && (info.st_mode & S_IFDIR)) {
        return true; // Directory already exists
    }
    
    // Create parent directory first
    std::string parent = getParentPath(path);
    if (!parent.empty() && parent != "." && parent != path) {
        if (!createDirectoryRecursive(parent)) {
            return false;
        }
    }
    
    // Create this directory
    return mkdir(path.c_str(), 0755) == 0 || errno == EEXIST;
}

/**
 * @brief Checks if a 3x3 matrix is an identity matrix.
 * @param mat Pointer to the 3x3 matrix (row-major).
 * @return True if the matrix is an identity matrix, false otherwise.
 */
static bool mat3x3_IsIdentity(const float* mat) {
    const float epsilon = 1e-6f;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            float expected = (i == j) ? 1.0f : 0.0f;
            if (fabs(mat[i * 3 + j] - expected) > epsilon) {
                return false;
            }
        }
    }
    return true;
}

/**
 * @brief Converts a float vector to a space-delimited string.
 * @param vec Pointer to the float vector.
 * @param len The number of elements in the vector.
 * @return The string representation of the vector.
 */
std::string VectorToString(const float* vec, int len) {
    std::ostringstream oss;
    for (int i = 0; i < len; i++) {
        if (i > 0) oss << " ";
        oss << vec[i];
    }
    return oss.str();
}

/**
 * @brief Converts a space-delimited string to a float vector.
 * @param str The space-delimited string.
 * @param vec Pointer to the float vector to store the result.
 * @param len The number of elements in the vector.
 */
void StringToVector(const std::string& str, float* vec, int len) {
    std::vector<std::string> vals = split(str, ' ');
    for (int i = 0; i < len && i < (int)vals.size(); i++) {
        vec[i] = std::stof(vals[i]);
    }
}

// Default row terminator for matrix string representations. Use '\n' to keep
// each row on its own line; some tools may prefer ';' as a row separator,
// in which case this value can be updated accordingly.
#define MATRIX_ROW_END_CHAR     '\n'

/**
 * @brief Converts a matrix to a string.
 * @param mat Pointer to the matrix (row-major).
 * @param rows The number of rows in the matrix.
 * @param cols The number of columns in the matrix.
 * @return The string representation of the matrix.
 */
std::string MatrixToString(const float* mat, int rows, int cols) {
    std::ostringstream oss;
    for (int i = 0; i < rows; i++) {
        for (int j = 0; j < cols; j++) {
            if (j > 0) oss << " ";
            oss << mat[i * cols + j];
        }
        if (i < rows - 1) oss << MATRIX_ROW_END_CHAR;
    }
    return oss.str();
}

/**
 * @brief Converts a string to a matrix.
 * @param str The string representation of the matrix.
 * @param mat Pointer to the matrix to store the result (row-major).
 * @param rows The number of rows in the matrix.
 * @param cols The number of columns in the matrix.
 */
void StringToMatrix(const std::string& str, float* mat, int rows, int cols) {
    std::string normalized = str;
    // Normalize row separators to ';'
    for (char& ch : normalized) {
        if (ch == '\n') {
            ch = ';';
        }
    }
    std::vector<std::string> rowStrs = split(normalized, ';');
    // Dimension-aware: each source row (as delimited by the string itself) fills exactly one
    // destination row, truncating/zero-padding columns as needed, rather than flattening every
    // value across row boundaries into whatever the destination's rows*cols happens to be. A
    // flat fill corrupts the result whenever the destination is smaller than the string encodes
    // (e.g. loading a legacy wider matrix into a narrower current one): values spill from one
    // source row into the next destination row instead of just being truncated within their own.
    for (int r = 0; r < rows && r < (int)rowStrs.size(); r++) {
        std::vector<std::string> vals = split(rowStrs[r], ' ');
        for (int c = 0; c < cols && c < (int)vals.size(); c++) {
            mat[r * cols + c] = std::stof(vals[c]);
        }
    }
}

/**
 * @brief Converts sensor calibration info version to a string.
 * @param info The sensor calibration info.
 * @return The version string.
 */
static std::string calInfoVersionToString(const sensor_cal_info_t& info) {
    return cISLogFile::formatString("%d.%d.%d %d", info.version[0], info.version[1], info.version[2], info.version[3]);
}

/**
 * @brief Converts sensor calibration info date to a string.
 * @param info The sensor calibration info.
 * @return The date string.
 */
static std::string calInfoDateToString(const sensor_cal_info_t& info) {
    return cISLogFile::formatString("%04d-%02d-%02d %d", info.calDate[0] + 2000, info.calDate[1], info.calDate[2], info.calDate[3]);
}

/**
 * @brief Converts sensor calibration info time to a string.
 * @param info The sensor calibration info.
 * @return The time string.
 */
static std::string calInfoTimeToString(const sensor_cal_info_t& info) {
    return cISLogFile::formatString("%02d:%02d:%02d %d", info.calTime[0], info.calTime[1], info.calTime[2], info.calTime[3]);
}

/**
 * @brief Parses a JSON object and populates a 3-axis temperature calibration data structure.
 * @param jTC The JSON object containing temperature calibration data.
 * @param key The key for the specific sensor data (e.g., "gyr1").
 * @param dev The destination nvm_sensor_tcal_3axis_t structure.
 */
static void JsonObjToTcal3axis(const json& jTC, const std::string& key, nvm_sensor_tcal_3axis_t &dev)
{
    if (jTC.contains(key))
    {
        const json& jPts = jTC[key];

        // Error check that indices match
        for (size_t p = 0; p < jPts.size(); p++)
        {
            const json& jPt = jPts[p];
            if (!jPt.contains("index") || jPt["index"].get<int>() != (int)p)
            {
                log_error(IS_LOG_CALIBRATION, "TC index mismatch.");
                return;
            }
        }

        // Error check number of points
        if (jPts.size() > TCAL_MAX_NUM_POINTS)
        {
            log_error(IS_LOG_CALIBRATION, "TC point index from file too large.");
            return;
        }

        dev.numPts = jPts.size();
        for (size_t p = 0; p < jPts.size(); p++)
        {
            const json& jPt = jPts[p];
            if (!jPt.contains("tmp"))
            {
                log_error(IS_LOG_CALIBRATION, "TC point tmp value missing.");
                return;
            }
            dev.pt[p].temp = jPt["tmp"].get<float>();
            if (!jPt.contains("SS"))
            {
                log_error(IS_LOG_CALIBRATION, "TC point SS array missing.");
                return;
            }
            const json& jSS = jPt["SS"];
            if (jSS.size() != 3)
            {
                log_error(IS_LOG_CALIBRATION, "TC point SS array wrong size.");
                return;
            }
            for (int i = 0; i < 3; i++)
            {
                dev.pt[p].ss[i] = jSS[i].get<float>();
            }
        }
    }
}

/**
 * @brief Parses a JSON object and populates a sensor temperature calibration group.
 * @param jTC The JSON object containing temperature calibration data for multiple sensors.
 * @param tcal The destination sensor_tcal_group_t structure.
 */
static void JsonObjToSensor(const json& jTC, sensor_tcal_group_t& tcal)
{
    for (int d = 0; d < MAX_IMU_DEVICES; d++)
    {
        JsonObjToTcal3axis(jTC, cISLogFile::formatString("gyr%d", d + 1), tcal.gyr[d]);
        JsonObjToTcal3axis(jTC, cISLogFile::formatString("acc%d", d + 1), tcal.acc[d]);
    }
    for (int d = 0; d < MAX_MAG_DEVICES; d++)
    {
        JsonObjToTcal3axis(jTC, cISLogFile::formatString("mag%d", d + 1), tcal.mag[d]);
    }
}

/**
 * @brief Parses a legacy (v1.2) JSON object and populates a sensor temperature calibration group.
 * @param jTC The JSON object containing legacy temperature calibration data.
 * @param device The device index.
 * @param tcal The destination sensor_tcal_group_t structure.
 */
static void JsonObjv1p2ToSensor(const json& jTC, int device, sensor_tcal_group_t &tcal)
{
    // Double check that indices match up
    for (size_t i = 0; i < jTC.size(); i++)
        if (jTC[i]["index"].get<int>() != (int)i)
        {
            log_error(IS_LOG_CALIBRATION, "TC index mismatch.");
            return;
        }

    if (jTC.size() > TCAL_MAX_NUM_POINTS)
    {
        log_error(IS_LOG_CALIBRATION, "TC point index from file too large.");
        return;
    }

    int numPts = jTC.size();
    tcal.gyr[device].numPts = numPts;
    tcal.acc[device].numPts = numPts;
    tcal.mag[device].numPts = numPts;

    for (size_t i = 0; i < jTC.size(); i++)
    {
        // Read tc point
        const json& jPt = jTC[i];

        if (jPt.contains("tmp"))
        {
            float temp = jPt["tmp"].get<float>();
            tcal.gyr[device].pt[i].temp = temp;
            tcal.acc[device].pt[i].temp = temp;
            tcal.mag[device].pt[i].temp = temp;
        }

        // Gyros
        if (jPt.contains("gyrS") && jPt.contains("gyrK"))
        {
            const json& jS = jPt["gyrS"];
            const json& jK = jPt["gyrK"];

            if (jS.size() == 3 || jK.size() == 3)
            {
                for (int j = 0; j < 3; j++)
                {
                    tcal.gyr[device].pt[i].ss[j] = jS[j].get<float>();
                }
            }
        }

        // Accels
        if (jPt.contains("accS") && jPt.contains("accK"))
        {
            const json& jS = jPt["accS"];
            const json& jK = jPt["accK"];

            if (jS.size() == 3 || jK.size() == 3)
            {
                for (int j = 0; j < 3; j++)
                {
                    tcal.acc[device].pt[i].ss[j] = jS[j].get<float>();
                }
            }
        }

        // Magnetometers
        if (jPt.contains("magS") && jPt.contains("magK"))
        {
            const json& jS = jPt["magS"];
            const json& jK = jPt["magK"];

            if (jS.size() == 3 || jK.size() == 3)
            {
                for (int j = 0; j < 3; j++)
                {
                    tcal.mag[device].pt[i].ss[j] = jS[j].get<float>();
                }
            }
        }
    }
}

/**
 * @class ISDeviceCal
 * @brief Provides methods to handle device calibration data.
 *
 * This class includes functions to load calibration data from JSON objects, strings,
 * and files, and to save calibration data back to JSON format. It supports various
 * calibration types, including orthonormalization, temperature compensation, and
 * motion calibration.
 */

/**
 * @brief Loads calibration data from a JSON object.
 * @param jObj The JSON object containing the calibration data.
 * @param ocal Pointer to sOrthoCal structure to store orthonormalization calibration data. Can be nullptr.
 * @param info Pointer to sensor_cal_info_t structure to store calibration info. Can be nullptr.
 * @param dinfo Pointer to sensor_data_info_t structure to store data info. Can be nullptr.
 * @param tcal Pointer to sensor_tcal_group_t structure to store temperature calibration data. Can be nullptr.
 * @param mcal Pointer to sensor_mcal_group_t structure to store motion calibration data. Can be nullptr.
 * @param pose Pointer to an integer to store the current pose. Can be nullptr.
 * @param filePath The file path of the JSON file, used for fallback date/time parsing.
 * @return True if loading is successful, false otherwise.
 */
bool ISDeviceCal::loadCalibrationFromJsonObj(const json& jObj, sOrthoCal *ocal, sensor_cal_info_t *info, sensor_data_info_t *dinfo, sensor_tcal_group_t *tcal, sensor_mcal_group_t* mcal, int* pose, const std::string& filePath)
{
    if (jObj.empty())
        return false;

    //  Calibration Info
    if (info)
    {
        if (jObj.contains("info"))
        {
            const json& jInf = jObj["info"];

            if (jInf.contains("version"))
            {
                std::string str = jInf["version"].get<std::string>();
                std::vector<std::string> strl = split(str, '.');
                if (strl.size()>=3)
                {
                    info->version[0] = std::stoi(strl[0]);
                    info->version[1] = std::stoi(strl[1]);
                    std::vector<std::string> parts = split(strl[2], ' ');
                    info->version[2] = std::stoi(parts[0]);
                }
                strl = split(str, ' ');
                if (strl.size()>=2)
                {
                    info->version[3] = std::stoi(strl[1]);
                }
            }
            if (jInf.contains("calDate"))
            {
                std::string str = jInf["calDate"].get<std::string>();
                std::vector<std::string> strl = split(str, '-');
                if (strl.size()>=3)
                {
                    info->calDate[0] = std::stoi(strl[0]) - 2000;
                    info->calDate[1] = std::stoi(strl[1]);
                    std::vector<std::string> parts = split(strl[2], ' ');
                    info->calDate[2] = std::stoi(parts[0]);
                }
                strl = split(str, ' ');
                if (strl.size()>=2)
                {
                    info->calDate[3] = std::stoi(strl[1]);
                }
            }
            if (jInf.contains("calTime"))
            {
                std::string str = jInf["calTime"].get<std::string>();
                std::vector<std::string> strl = split(str, ':');
                if (strl.size()>=3)
                {
                    info->calTime[0] = std::stoi(strl[0]);
                    info->calTime[1] = std::stoi(strl[1]);
                    std::vector<std::string> parts = split(strl[2], ' ');
                    info->calTime[2] = std::stoi(parts[0]);
                }
                strl = split(str, ' ');
                if (strl.size()>=2)
                {
                    info->calTime[3] = std::stoi(strl[1]);
                }
            }
            if (jInf.contains("devSerialNum"))
            {
                // Serials are uint32 (SN-8985). Files written before this fix hold serials >= 2^31 as negative numbers, so those wrap back.
                const json& jSn = jInf["devSerialNum"];
                if (jSn.is_number_unsigned())
                    info->devSerialNum = jSn.get<uint32_t>();
                else if (jSn.is_number_integer())
                    info->devSerialNum = (uint32_t)jSn.get<int64_t>();
            }
        }
        else if (!filePath.empty())
        {   // Fallback: Get date and time from filename if "info" block is missing
            memset(info, 0, sizeof(sensor_cal_info_t));

            info->version[0] = SENSOR_CAL_VER0;
            info->version[1] = SENSOR_CAL_VER1;
            info->version[2] = SENSOR_CAL_VER2;

            std::string fileName = getFilename(filePath);

            // Serial number - pattern: "SN(\d+)"
            std::regex rx("SN(\\d+)");
            std::smatch match;
            if (std::regex_search(fileName, match, rx) && match.size() > 1)
            {
                // Serial numbers are uint32; out-of-range digits leave devSerialNum unset rather than throwing (stoi) or wrapping.
                uint32_t sn = 0;
                if (utils::parseSerialNumber(match[1].str(), sn))
                    info->devSerialNum = sn;
            }

            // Date from filename (e.g., ..._YYYYMMDD_...)
            std::vector<std::string> parts = split(fileName, '_');
            if (parts.size() > 2)
            {
                std::string str = parts[2];
                if (str.length() >= 8)
                {
                    info->calDate[0] = std::stoi(str.substr(0, 4)) - 2000;    // year
                    info->calDate[1] = std::stoi(str.substr(4, 2));           // month
                    info->calDate[2] = std::stoi(str.substr(6, 2));           // day
                    info->calDate[3] = 0;
                }
            }

            // Time from filename (e.g., ..._HHMM_...)
            if (parts.size() > 3)
            {
                std::string str = parts[3];
                if (str.length() >= 4)
                {
                    info->calTime[0] = std::stoi(str.substr(0, 2));        // hour
                    info->calTime[1] = std::stoi(str.substr(2, 2));        // minute
                    info->calTime[2] = 0;
                    info->calTime[3] = 0;
                }
            }
        }

        // Update info size and checksum
        info->size = sizeof(sensor_cal_info_t);
        info->checksum = flashChecksum32(info, info->size);
    }

    //  Orthonormalization and Motion Calibration
    if (ocal || mcal)
    {
        if (jObj.contains("calibration"))
        {
            loadMcFromJsonObj(jObj["calibration"], pose, ocal, mcal);
        }
    }

    //  Temperature Compensation
    if (tcal)
    {
        if (jObj.contains("tempComp"))
        {   // New file format
            JsonObjToSensor(jObj["tempComp"], *tcal);
        }
        else
        {   // Old file format (v1.2)
            if (jObj.contains("tempComp1"))
                JsonObjv1p2ToSensor(jObj["tempComp1"], 0, *tcal);

            if (jObj.contains("tempComp2"))
                JsonObjv1p2ToSensor(jObj["tempComp2"], 1, *tcal);
        }
    }

    if (info)
    {   // Update info size and checksum
        info->size = sizeof(sensor_cal_info_t);
        info->checksum = flashChecksum32(info, info->size);
    }
    if (dinfo)
    {   // Recompute data info size and checksum
        // The checksum covers the whole payload (dinfo, tcal, mcal laid out back to back), but the caller passes the three as independent pointers and
        // dinfo is only the 8-byte header. Checksumming sizeof(sensor_cal_data_t) bytes from dinfo would read past it, and for any caller whose tcal/mcal
        // do not happen to follow dinfo it would checksum unrelated memory. So build the contiguous payload from what was supplied; a group the
        // caller did not supply contributes zeros.
        sensor_cal_data_t payload = {};
        if (tcal)
            payload.tcal = *tcal;
        if (mcal)
            payload.mcal = *mcal;
        dinfo->size = sizeof(sensor_cal_data_t);
        dinfo->checksum = flashChecksum32(&payload, dinfo->size);
    }

    return true;
}

/**
 * @brief Loads calibration data from a JSON string.
 * @param jsonString The JSON string containing the calibration data.
 * @param ocal Pointer to sOrthoCal structure to store orthonormalization calibration data. Can be nullptr.
 * @param info Pointer to sensor_cal_info_t structure to store calibration info. Can be nullptr.
 * @param dinfo Pointer to sensor_data_info_t structure to store data info. Can be nullptr.
 * @param tcal Pointer to sensor_tcal_group_t structure to store temperature calibration data. Can be nullptr.
 * @param mcal Pointer to sensor_mcal_group_t structure to store motion calibration data. Can be nullptr.
 * @param pose Pointer to an integer to store the current pose. Can be nullptr.
 * @return True if loading is successful, false otherwise.
 */
bool ISDeviceCal::loadCalibrationFromJsonString(const std::string& jsonString, sOrthoCal *ocal, sensor_cal_info_t *info, sensor_data_info_t *dinfo, sensor_tcal_group_t *tcal, sensor_mcal_group_t* mcal, int* pose)
{
    json jObj;
    try {
        jObj = json::parse(jsonString);
    } catch (const json::parse_error& e) {
        log_error(IS_LOG_CALIBRATION, "Error parsing calibration data: %s", e.what());
        return false;
    }

    if (jObj.empty())
        return false;

    return loadCalibrationFromJsonObj(jObj, ocal, info, dinfo, tcal, mcal, pose);
}

/**
 * @brief Loads calibration data from a JSON file.
 * @param filePath The path to the JSON file.
 * @param ocal Pointer to sOrthoCal structure to store orthonormalization calibration data. Can be nullptr.
 * @param info Pointer to sensor_cal_info_t structure to store calibration info. Can be nullptr.
 * @param dinfo Pointer to sensor_data_info_t structure to store data info. Can be nullptr.
 * @param tcal Pointer to sensor_tcal_group_t structure to store temperature calibration data. Can be nullptr.
 * @param mcal Pointer to sensor_mcal_group_t structure to store motion calibration data. Can be nullptr.
 * @param pose Pointer to an integer to store the current pose. Can be nullptr.
 * @return True if loading is successful, false otherwise.
 */
bool ISDeviceCal::loadCalibrationFromJsonFile(const std::string& filePath, sOrthoCal *ocal, sensor_cal_info_t *info, sensor_data_info_t *dinfo, sensor_tcal_group_t *tcal, sensor_mcal_group_t* mcal, int* pose)
{
    // Read file
    std::ifstream jsonFile(filePath);
    if (!jsonFile.is_open())
    {
        log_error(IS_LOG_CALIBRATION, "Unable to open calibration file: %s", filePath.c_str());
        return false;
    }

    log_info(IS_LOG_CALIBRATION, "Loading calibration: %s", filePath.c_str());

    // Parse JSON
    json jObj;
    try {
        jsonFile >> jObj;
    } catch (const json::parse_error& e) {
        log_error(IS_LOG_CALIBRATION, "Error parsing calibration data: %s", e.what());
        return false;
    }
    jsonFile.close();

    if (jObj.empty())
    {   // Error in file.  Likely invalid data (i.e. Infinity or NAN).
        return false;
    }

    return loadCalibrationFromJsonObj(jObj, ocal, info, dinfo, tcal, mcal, pose, filePath);
}

/**
 * @brief Saves 3-axis sensor temperature calibration data to a JSON object.
 * @param sensor The nvm_sensor_tcal_3axis_t structure to save.
 * @return The JSON object representing the sensor data.
 */
static json saveSensorToJsonObj(nvm_sensor_tcal_3axis_t &sensor)
{
    json jTC = json::array();

    // Temp Comp
    for (int p = 0; p < (int)sensor.numPts; p++)
    {
        json jSS = json::array();
        for (int j = 0; j < 3; j++)
        {
            jSS.push_back(sensor.pt[p].ss[j]);
        }

        json jPt;
        jPt["index"] = p;
        jPt["tmp"] = sensor.pt[p].temp;
        jPt["SS"] = jSS;

        jTC.push_back(jPt);
    }

    return jTC;
}

/**
 * @brief Saves a group of sensor temperature calibration data to a JSON object.
 * @param tcal Pointer to the sensor_tcal_group_t structure to save.
 * @return The JSON object representing the temperature calibration data.
 */
static json saveTcToJsonObj(sensor_tcal_group_t* tcal)
{
    if (!tcal)
        return json::object();

    json jTC = json::object();

    for (int d = 0; d < MAX_IMU_DEVICES; d++)
    {
        if (tcal->gyr[d].numPts > 0)
        {
            jTC[cISLogFile::formatString("gyr%d", d + 1)] = saveSensorToJsonObj(tcal->gyr[d]);
        }
        if (tcal->acc[d].numPts > 0)
        {
            jTC[cISLogFile::formatString("acc%d", d + 1)] = saveSensorToJsonObj(tcal->acc[d]);
        }
    }

    for (int d = 0; d < MAX_MAG_DEVICES; d++)
    {
        if (tcal->mag[d].numPts > 0)
        {
            jTC[cISLogFile::formatString("mag%d", d + 1)] = saveSensorToJsonObj(tcal->mag[d]);
        }
    }

    return jTC;
}

/**
 * @brief Saves calibration data to a JSON file.
 * @param filePath The path to the JSON file.
 * @param cal Pointer to sOrthoCal structure containing orthonormalization calibration data. Can be nullptr.
 * @param info Pointer to sensor_cal_info_t structure containing calibration info. Can be nullptr.
 * @param tcal Pointer to sensor_tcal_group_t structure containing temperature calibration data. Can be nullptr.
 * @param mcal Pointer to sensor_mcal_group_t structure containing motion calibration data. Can be nullptr.
 * @param pose The current pose.
 * @return True if saving is successful, false otherwise.
 */
sCalDeviceIdentity ISDeviceCal::makeIdentity(const dev_info_t& devInfo, const manufacturing_info_t& manf, uint32_t calBitStatus, int64_t calDateTimeMs)
{
    sCalDeviceIdentity id;
    id.hwType = utils::getHardwareAsString(devInfo);
    id.serialNumber = devInfo.serialNumber;
    id.manf = manf;
    id.calBitStatus = calBitStatus;
    id.calDateTimeMs = calDateTimeMs;
    return id;
}

bool ISDeviceCal::calInfoToUnixMs(const sensor_cal_info_t& info, int64_t& unixMs) {
    return utils::usMountainTimeToUnixMs(info.calDate[0] + 2000, info.calDate[1], info.calDate[2], info.calTime[0], info.calTime[1], info.calTime[2], unixMs);
}

/**
 * The identity's manfUid as 32 lowercase hex digits, or empty for a device with no UID (see utils::manfUidIsSet()).
 * @param identity the device identity
 */
static std::string identityManfUid(const sCalDeviceIdentity& identity) { return utils::manfUidIsSet(identity.manf.uid) ? utils::manfUidToString(identity.manf.uid) : std::string(); }

/** Adds the identity and manufacturing keys shared by the calibration info stanza and the device registration body. */
static void addIdentityKeys(json& j, const sCalDeviceIdentity& identity)
{
    if (!identity.hwType.empty())
        j["hwType"] = identity.hwType;
    j["devSerialNum"] = identity.serialNumber;

    const manufacturing_info_t& m = identity.manf;
    const std::string manfUid = identityManfUid(identity);
    if (!manfUid.empty()) j["manfUid"] = manfUid;  // a device with no UID has no manfUid, as in the Manufacturing Database
    j["manfLot"] = (uint32_t)m.lotNumber;
    std::string manfDate;
    if (utils::manfDateToRfc3339(m.date, manfDate))
        j["manfDateTime"] = manfDate;                           // legacy zone-less dates are left out rather than guessed
    j["manfHardwareId"] = (uint32_t)m.hardwareId;
    j["manfOtpWriteCount"] = m.key;
    j["manfPlatformType"] = m.platformType;
    j["manfReserved"] = json::array({ (uint32_t)m.reserved });  // every reserved word between platformType and uid, in order
}

json ISDeviceCal::buildDeviceJson(const sCalDeviceIdentity& identity)
{
    json j = json::object();
    addIdentityKeys(j, identity);
    return j;
}

json ISDeviceCal::buildCalibrationJson(const std::string& filePath, sOrthoCal* cal, sensor_cal_info_t* info, sensor_tcal_group_t* tcal, sensor_mcal_group_t* mcal, int pose, const sCalDeviceIdentity* identity)
{
    json jTop = json::object();

    //  Calibration Info
    if (info || identity)
    {
        json jInf = json::object();
        if (info)
        {
            jInf["version"] = calInfoVersionToString(*info);
            jInf["calDate"] = calInfoDateToString(*info);
            jInf["calTime"] = calInfoTimeToString(*info);
            jInf["devSerialNum"] = (uint32_t)(info->devSerialNum);      // Serials are uint32 (SN-8985); a signed cast writes serials >= 2^31 as negative numbers
        }

        if (identity)
        {   // Manufacturing Database contract keys (camelCase). devUuid, devSTM32UID and calType are the server's to fill and are never written.
            addIdentityKeys(jInf, *identity);
            jInf["calBitStatus"] = identity->calBitStatus;
            if (identity->calDateTimeMs > 0)
            {
                jInf["calDateTime"] = utils::unixMsToRfc3339(identity->calDateTimeMs);
                jInf["calUuid"] =
                    identity->calUuid.empty() ? utils::deterministicCalUuid(identity->calDateTimeMs, identity->hwType, identity->serialNumber, identityManfUid(*identity)) : identity->calUuid;
            }
            else if (!identity->calUuid.empty())
            {
                jInf["calUuid"] = identity->calUuid;
            }
        }
        jTop["info"] = jInf;
    }

    //  Temperature Compensation
    if (tcal)
    {
        jTop["tempComp"] = saveTcToJsonObj(tcal);
    }

    //  Orthonormalization
    if (mcal)
    {
        jTop["calibration"] = saveMcToJsonObj(filePath, pose, cal, mcal);
    }

    return jTop;
}

bool ISDeviceCal::saveCalibrationToJsonObj(const std::string& filePath, sOrthoCal* cal, sensor_cal_info_t* info, sensor_tcal_group_t* tcal, sensor_mcal_group_t* mcal, int pose, const sCalDeviceIdentity* identity)
{
    log_debug(IS_LOG_CALIBRATION, "saveCalibrationToJsonObj: %s\n", filePath.c_str());

    // Create parent directory if needed
    std::string parentPath = getParentPath(filePath);
    if (!parentPath.empty() && parentPath != ".") {
        createDirectoryRecursive(parentPath);
    }

    json jTop = buildCalibrationJson(filePath, cal, info, tcal, mcal, pose, identity);

    // Save to file
    std::ofstream file(filePath);
    if (!file.is_open())
        return false;

    file << jTop.dump(2);  // Pretty print with 2 space indent
    file.close();

    return true;
}

/**
 * @brief Checks if motion calibration data is present (i.e., not identity/zero).
 * @param orth Pointer to the 3x3 orthonormalization matrix.
 * @param bias Pointer to the 3-element bias vector.
 * @return True if motion calibration data is present, false otherwise.
 */
static bool motionCalPresent(const float* orth, const float* bias)
{
    return !mat3x3_IsIdentity(orth) || !VEC3_ALL_ZERO(bias);
}

/**
 * @brief Parses a JSON object and populates an sCalData structure for least squares data.
 * @param jObj The JSON object.
 * @param sen The destination sCalData structure.
 */
void OrthoLeastSquaresDataJsonObjToSensor(const json& jObj, sCalData &sen)
{
    // Y data
    if (jObj.contains("Y"))
        sen.Y.fromString(jObj["Y"].get<std::string>());

    // X data
    if (jObj.contains("Xhat"))
        sen.Xhat.fromString(jObj["Xhat"].get<std::string>());

    // A data
    if (jObj.contains("Ahat"))
        sen.Ahat.fromString(jObj["Ahat"].get<std::string>());
}

/**
 * @brief Saves an sCalData structure for least squares data to a JSON object.
 * @param jObj The destination JSON object.
 * @param sen The sCalData structure to save.
 * @return The updated JSON object.
 */
static json OrthoLeastSquaresDataSensorToJsonObj(const json& jObj, sCalData &sen)
{
    json result = jObj;
    result["Y"] = sen.Y.toString();
    result["Xhat"] = sen.Xhat.toString();
    result["Ahat"] = sen.Ahat.toString();

    return result;
}

/**
 * @brief Parses a JSON object and populates orthonormalization matrix and bias vector.
 * @param jObj The JSON object.
 * @param orth Pointer to the 3x3 orthonormalization matrix.
 * @param bias Pointer to the 3-element bias vector.
 */
static void OrthoJsonObjToSensor(const json& jObj, float* orth, float* bias)
{
    // Ortho matrix
    if (jObj.contains("A"))
        StringToMatrix(jObj["A"].get<std::string>(), orth, 3, 3);

    // Bias vector
    if (jObj.contains("bias"))
        StringToVector(jObj["bias"].get<std::string>(), bias, 3);
}

/**
 * @brief Saves orthonormalization matrix and bias vector to a JSON object.
 * @param jObj The destination JSON object.
 * @param orth Pointer to the 3x3 orthonormalization matrix.
 * @param bias Pointer to the 3-element bias vector.
 * @return The updated JSON object.
 */
static json OrthoSensorToJsonObj(json jObj, const float* orth, const float* bias)
{
    jObj["A"] = MatrixToString(orth, 3, 3);
    jObj["bias"] = VectorToString(bias, 3);

    return jObj;
}

/**
 * @brief Loads motion calibration data from a JSON object.
 * @param jCal The JSON object containing the motion calibration data.
 * @param pose Pointer to an integer to store the current pose. Can be nullptr.
 * @param ocal Pointer to sOrthoCal structure to store orthonormalization calibration data. Can be nullptr.
 * @param mcal Pointer to sensor_mcal_group_t structure to store motion calibration data. Can be nullptr.
 */
void ISDeviceCal::loadMcFromJsonObj(const json& jCal, int *pose, sOrthoCal *ocal, sensor_mcal_group_t *mcal)
{
    // Current pose
    if (pose && jCal.contains("curPose"))
    {
        *pose = jCal["curPose"].get<int>();
    }

    for (int d = 0; d < MAX_IMU_DEVICES; d++)
    {
        // Set default identity matrix for motion cal
        for (int i = 0; i < 9; i++)
        {
            float val = ((i == 0 || i == 4 || i == 8) ? 1.0f : 0.0f);
            mcal->pqr[d].orth[i] = val;
            mcal->acc[d].orth[i] = val;
        }

        // Gyro Data
        std::string key = cISLogFile::formatString("gyr%d", d+1);
        if (jCal.contains(key))
        {
			if (ocal) OrthoLeastSquaresDataJsonObjToSensor(jCal[key], ocal->gyr[d]);
            if (mcal) OrthoJsonObjToSensor(jCal[key], mcal->pqr[d].orth, mcal->pqr[d].bias);
        }

        // Accel Data
        key = cISLogFile::formatString("acc%d", d+1);
        if (jCal.contains(key))
        {
			if (ocal) OrthoLeastSquaresDataJsonObjToSensor(jCal[key], ocal->acc[d]);
            if (mcal) OrthoJsonObjToSensor(jCal[key], mcal->acc[d].orth, mcal->acc[d].bias);
        }
    }

    for (int d = 0; d < MAX_MAG_DEVICES; d++)
    {   // Mag Data
        // Set default identity matrix for motion cal
        for (int i = 0; i < 9; i++)
        {
            float val = ((i == 0 || i == 4 || i == 8) ? 1.0f : 0.0f);
            mcal->mag[d].orth[i] = val;
        }

        std::string key = cISLogFile::formatString("mag%d", d+1);
        if (jCal.contains(key))
        {
			if (ocal) OrthoLeastSquaresDataJsonObjToSensor(jCal[key], ocal->mag[d]);
            if (mcal) OrthoJsonObjToSensor(jCal[key], mcal->mag[d].orth, mcal->mag[d].bias);
        }
    }
}

/**
 * @brief Saves motion calibration data to a JSON object.
 * @param filePath The file path, used for comments in the JSON.
 * @param pose The current pose.
 * @param cal Pointer to sOrthoCal structure containing orthonormalization calibration data. Can be nullptr.
 * @param mcal Pointer to sensor_mcal_group_t structure containing motion calibration data. Can be nullptr.
 * @return The JSON object representing the motion calibration data.
 */
json ISDeviceCal::saveMcToJsonObj(const std::string& filePath, int pose, sOrthoCal *cal, sensor_mcal_group_t *mcal)
{
    json jCal = json::object();
    jCal["comment_line1"] = cISLogFile::formatString(" Sensor Calibration Data - %s ", filePath.c_str());
    jCal["comment_line2"] = " Y = A * X.  Y = truth data, X = adc measured data, A = calibration data. ";

    // Add last pose saved to json. If we crash, we can restart from here.
    if (pose != -1)
    {
        jCal["curPose"] = pose;
    }

    for (int d = 0; d < MAX_IMU_DEVICES; d++)
    {
        // Gyro Data
        if (motionCalPresent(mcal->pqr[d].orth, mcal->pqr[d].bias))
        {
            json jGyr = json::object();
            if (cal)   jGyr = OrthoLeastSquaresDataSensorToJsonObj(jGyr, cal->gyr[d]);
            if (mcal)  jGyr = OrthoSensorToJsonObj(jGyr, mcal->pqr[d].orth, mcal->pqr[d].bias);
            jCal[cISLogFile::formatString("gyr%d", d + 1)] = jGyr;
        }

        // Accel Data
        if (motionCalPresent(mcal->acc[d].orth, mcal->acc[d].bias))
        {
            json jAcc = json::object();
            if (cal)   jAcc = OrthoLeastSquaresDataSensorToJsonObj(jAcc, cal->acc[d]);
            if (mcal)  jAcc = OrthoSensorToJsonObj(jAcc, mcal->acc[d].orth, mcal->acc[d].bias);
            jCal[cISLogFile::formatString("acc%d", d + 1)] = jAcc;
        }
    }

    for (int d = 0; d < MAX_MAG_DEVICES; d++)
    {
        // Mag Data
        if (motionCalPresent(mcal->mag[d].orth, mcal->mag[d].bias))
        {
            json jMag = json::object();
            if (cal)   jMag = OrthoLeastSquaresDataSensorToJsonObj(jMag, cal->mag[d]);
            if (mcal)  jMag = OrthoSensorToJsonObj(jMag, mcal->mag[d].orth, mcal->mag[d].bias);
            jCal[cISLogFile::formatString("mag%d", d + 1)] = jMag;
        }
    }

    return jCal;
}

ISDeviceCal::AsyncState ISDeviceCal::uploadSensorCalStep(port_handle_t port, int &calUploadState, sensor_cal_t &cal, const dev_info_t &devInfo, cal_upload_ctx_t &ctx)
{
    const int hwMajor = devInfo.hardwareVer[0];
    const bool sendV1p3 = (hwMajor == 5);
    const bool sendV1p4 = (hwMajor == 6);

    if (!sendV1p3 && !sendV1p4)
    {
        log_error(IS_LOG_CALIBRATION, "[%s] uploadSensorCalStep: unresolved hardware version (hardwareVer[0]=%d); refusing upload. Device must be in app mode.", ISDevice::getIdAsString(devInfo).c_str(), hwMajor);
        return ASYNC_STATE__FAILURE;
    }

    if (calUploadState == 0)
    {
        ctx.retryCount = 0;   // Reset retry counter at the start of each new upload.
        if (sendV1p3)
        {
            // Build v1.3 payload from in-memory v1.4 cal. Recomputes both checksums.
            convert_sensor_cal_v1p4_to_v1p3(&cal, &ctx.v1p3StagingBuf);
        }
    }

    // Returns 0 (pending) on send failure; aborts with -1 after MAX_UPLOAD_SEND_RETRIES consecutive failures on the current step.
    auto sendFail = [&]() -> AsyncState {
        if (++ctx.retryCount > MAX_UPLOAD_SEND_RETRIES) {
            log_error(IS_LOG_CALIBRATION, "[%s] uploadSensorCalStep: send failed %d times on step %d; aborting upload.", ISDevice::getIdAsString(devInfo).c_str(), ctx.retryCount, calUploadState);
            return ASYNC_STATE__FAILURE;
        }
        return ASYNC_STATE__PENDING;
    };

    switch (calUploadState)
    {
    case 0:     // General Info + Data Info (sent together since both are small and adjacent)
        if (sendV1p3) {
            if (comManagerSendData(port, &(ctx.v1p3StagingBuf.info), DID_CAL_SC, sizeof(sensor_cal_info_t) + sizeof(sensor_data_info_t), offsetof(sensor_cal_v1p3_t, info)) != 0) { return sendFail(); }
        } else {
            if (comManagerSendData(port, &(cal.info), DID_CAL_SC, sizeof(sensor_cal_info_t) + sizeof(sensor_data_info_t), offsetof(sensor_cal_t, info)) != 0) { return sendFail(); }
        }
        break;

    case 1:     // Temp comp - Gyros
        if (sendV1p3) {
            if (comManagerSendData(port, ctx.v1p3StagingBuf.data.tcal.gyr, DID_CAL_TEMP_COMP_GYR, SIZE_OF_SENSOR_TCAL_GYR_V1P3) != 0) { return sendFail(); }
        } else {
            if (comManagerSendData(port, cal.data.tcal.gyr, DID_CAL_TEMP_COMP_GYR, SIZE_OF_SENSOR_TCAL_GYR) != 0) { return sendFail(); }
        }
        break;

    case 2:     // Temp comp - Accelerometers
        if (sendV1p3) {
            if (comManagerSendData(port, ctx.v1p3StagingBuf.data.tcal.acc, DID_CAL_TEMP_COMP_ACC, SIZE_OF_SENSOR_TCAL_ACC_V1P3) != 0) { return sendFail(); }
        } else {
            if (comManagerSendData(port, cal.data.tcal.acc, DID_CAL_TEMP_COMP_ACC, SIZE_OF_SENSOR_TCAL_ACC) != 0) { return sendFail(); }
        }
        break;

    case 3:     // Temp comp - Magnetometers
        if (sendV1p3) {
            if (comManagerSendData(port, ctx.v1p3StagingBuf.data.tcal.mag, DID_CAL_TEMP_COMP_MAG, SIZE_OF_SENSOR_TCAL_MAG_V1P3) != 0) { return sendFail(); }
        } else {
            if (comManagerSendData(port, cal.data.tcal.mag, DID_CAL_TEMP_COMP_MAG, SIZE_OF_SENSOR_TCAL_MAG) != 0) { return sendFail(); }
        }
        break;

    case 4:     // Motion cal - Gyros
        if (sendV1p3) {
            if (comManagerSendData(port, ctx.v1p3StagingBuf.data.mcal.pqr, DID_CAL_MOTION_GYR, SIZE_OF_SENSOR_MCAL_GYR_V1P3) != 0) { return sendFail(); }
        } else {
            if (comManagerSendData(port, cal.data.mcal.pqr, DID_CAL_MOTION_GYR, SIZE_OF_SENSOR_MCAL_GYR) != 0) { return sendFail(); }
        }
        break;

    case 5:     // Motion cal - Accelerometers
        if (sendV1p3) {
            if (comManagerSendData(port, ctx.v1p3StagingBuf.data.mcal.acc, DID_CAL_MOTION_ACC, SIZE_OF_SENSOR_MCAL_ACC_V1P3) != 0) { return sendFail(); }
        } else {
            if (comManagerSendData(port, cal.data.mcal.acc, DID_CAL_MOTION_ACC, SIZE_OF_SENSOR_MCAL_ACC) != 0) { return sendFail(); }
        }
        break;

    case 6:     // Motion cal - Magnetometers (last step)
        if (sendV1p3) {
            if (comManagerSendData(port, ctx.v1p3StagingBuf.data.mcal.mag, DID_CAL_MOTION_MAG, SIZE_OF_SENSOR_MCAL_MAG_V1P3) != 0) { return sendFail(); }
        } else {
            if (comManagerSendData(port, cal.data.mcal.mag, DID_CAL_MOTION_MAG, SIZE_OF_SENSOR_MCAL_MAG) != 0) { return sendFail(); }
        }
        ctx.retryCount = 0;
        calUploadState++;   // Increment state to mark completion here in case any upload fails and we need to retry the last step.  We don't want to resend all previous steps if only the last one fails.
        return ASYNC_STATE__SUCCESS;    // Done

    default:
        return ASYNC_STATE__FAILURE;
    }

    ctx.retryCount = 0;
    calUploadState++;
    return ASYNC_STATE__PENDING;
}


/** What the calibration list for a serial (or a serial and UID) holds: how many device records, and the newest calibration. */
struct sCalListSummary
{
    int         deviceCount = 0;
    std::string bestUuid;
    std::string bestDateTime;
};

static void scanCalList(const json& calArray, sCalListSummary& out)
{
    for (const auto& cal : calArray)
    {
        std::string calUuid;
        if (cal.contains("calUuid"))
            calUuid = cal["calUuid"].get<std::string>();
        else if (cal.contains("uuid"))
            calUuid = cal["uuid"].get<std::string>();
        else
            continue;

        std::string dateTime;
        if (cal.contains("calDateTime"))
            dateTime = cal["calDateTime"].get<std::string>();

        if (out.bestUuid.empty() || dateTime > out.bestDateTime)
        {
            out.bestUuid = calUuid;
            out.bestDateTime = dateTime;
        }
    }
}

static sCalListSummary summarizeCalList(const json& listJson)
{
    sCalListSummary sum;

    // API returns { "<deviceUuid>": [ {calUuid, calDateTime, ...}, ... ] }, one key per device record holding the serial
    if (listJson.is_object())
    {
        for (auto& [devUuid, calArray] : listJson.items())
        {
            if (!calArray.is_array())
                continue;
            sum.deviceCount++;
            scanCalList(calArray, sum);
        }
    }
    else if (listJson.is_array())
    {   // Fallback: top-level array of calibration entries, from a single device
        sum.deviceCount = 1;
        scanCalList(listJson, sum);
    }
    return sum;
}

/** Reads a serial from the calibration JSON info stanza: unsigned, or a negative value written before serials were unsigned. */
static bool readInfoSerial(const json& info, uint32_t& serial)
{
    if (!info.contains("devSerialNum"))
        return false;
    const json& jSn = info["devSerialNum"];
    if (jSn.is_number_unsigned()) { serial = jSn.get<uint32_t>(); return true; }
    if (jSn.is_number_integer())  { serial = (uint32_t)jSn.get<int64_t>(); return true; }
    return false;
}

/**
 * @brief Fetch the most recent calibration for a device from a REST calibration database and
 * populate this object with it. The manufacturing UID (when manfInfo is given) identifies the unit, so
 * /api/calibration/device/{hwType}/{serial}/{manfUid} is tried first. If the DB has no record under that UID
 * (a legacy device), the serial-only route is used, but a calibration is applied only when exactly one
 * device record holds the serial; with several it refuses, since it cannot tell which is this unit. A
 * calibration whose serial, hardware type or manfUid does not match the connected device is refused.
 * @param restBaseUrl Base URL of the calibration REST API (e.g. "https://cal.example.com").
 * @param devInfo Target device info; used to build the hardware-type/serial-number lookup.
 * @param manfInfo The device's manufacturing info (for the UID), or NULL to look up by serial only.
 * @return the HTTP response from the final calibration fetch. statusCode == 200 on success;
 *         -1 indicates a connection/parse failure, 404 that the device has no calibration on file,
 *         400 that the device has no valid serial number, 409 that the DB holds several devices with
 *         this serial or that the calibration belongs to a different device.
 */
ISHttpRequest::Response ISDeviceCal::loadFromURL(const std::string& restBaseUrl, const dev_info_t& devInfo, const manufacturing_info_t* manfInfo)
{
    using json = nlohmann::json;
    ISHttpRequest::Response resp;

    std::string hwType = utils::getHardwareAsString(devInfo);
    const std::string devId = ISDevice::getIdAsString(devInfo);

    if (!serialNumberIsSet(devInfo.serialNumber))
    {
        resp.statusCode = 400;
        resp.statusMessage = utils::string_format("[%s] Device has no valid serial number, so it has no calibration in the DB", devId.c_str());
        log_error(IS_LOG_CALIBRATION, "%s", resp.statusMessage.c_str());
        return resp;
    }

    log_info(IS_LOG_CALIBRATION, "[%s] Fetching calibration from DB for %s %s", devId.c_str(), hwType.c_str(), utils::serialNumberToString(devInfo.serialNumber).c_str());

    // Step 1: Fetch the device's calibration list. The manufacturing UID identifies a unit; a serial alone may be shared by several
    // (collisions are accepted, SN-8984), so try the UID route first and use the serial-only route only for devices the DB has no UID for.
    const std::string serialUrl = restBaseUrl + "/api/calibration/device/" + hwType + "/" + std::to_string(devInfo.serialNumber);
    const std::string manfUid = manfInfo ? utils::manfUidToString(manfInfo->uid) : std::string();
    ISHttpRequest::Response listResp;
    std::string deviceUrl;
    if (manfInfo)
    {
        deviceUrl = serialUrl + "/" + manfUid;
        listResp = ISHttpRequest::get(deviceUrl);
    }
    if (!manfInfo || listResp.statusCode == 404)
    {
        deviceUrl = serialUrl;
        listResp = ISHttpRequest::get(deviceUrl);
    }

    if (listResp.statusCode == -1)
    {
        log_error(IS_LOG_CALIBRATION, "[%s] Failed to connect to calibration DB at %s", devId.c_str(), deviceUrl.c_str());
        return listResp;
    }

    if (listResp.statusCode == 404)
    {
        log_warn(IS_LOG_CALIBRATION, "[%s] Device not found in calibration DB (HTTP 404)", devId.c_str());
        return listResp;
    }

    if (listResp.statusCode != 200)
    {
        log_error(IS_LOG_CALIBRATION, "[%s] Calibration DB returned HTTP %d: %s", devId.c_str(), listResp.statusCode, listResp.statusMessage.c_str());
        return listResp;
    }

    // Step 2: Parse response to find most recent calibration UUID
    json listJson;
    try {
        listJson = json::parse(listResp.body);
    } catch (const json::parse_error& e) {
        { ISHttpRequest::Response r; r.statusCode = -1; r.statusMessage = utils::string_format("Failed to parse calibration list JSON: %s", e.what()); return r; }
    }

    sCalListSummary sum = summarizeCalList(listJson);

    // More than one device record holds this serial: applying any of them could load another unit's calibration, so refuse
    if (sum.deviceCount > 1)
    {
        std::string msg = utils::string_format("[%s] Calibration DB holds %d devices with %s and cannot tell which is this unit; refusing to load a calibration", devId.c_str(), sum.deviceCount, utils::serialNumberToString(devInfo.serialNumber).c_str());
        log_error(IS_LOG_CALIBRATION, "%s", msg.c_str());
        { ISHttpRequest::Response r; r.statusCode = 409; r.statusMessage = msg; return r; }
    }

    const std::string& bestUuid = sum.bestUuid;
    const std::string& bestDateTime = sum.bestDateTime;

    if (bestUuid.empty())
    {
        { ISHttpRequest::Response r; r.statusCode = 404; r.statusMessage = "Received valid JSON response from server, but no suitable calibration found (Has this device ever been calibrated?)."; return r; }
    }

    log_info(IS_LOG_CALIBRATION, "[%s] Found calibration UUID: %s (date: %s)", devId.c_str(), bestUuid.c_str(), bestDateTime.c_str());

    // Steps 3 and 4: fetch the calibration, check that it belongs to this device, and load it
    return fetchAndLoadCalUuid(restBaseUrl, devInfo, manfInfo, bestUuid);
}

/**
 * @brief Load one specific calibration from the calibration DB REST API by its calUuid.
 *
 * Unlike loadFromURL(), which applies the newest calibration on file for the device, this loads the
 * calibration stored under calUuid, so a caller that has just stored a calibration loads exactly that
 * record and not another one that the DB orders as newer. The same checks apply: a calibration whose
 * serial, hardware type or manfUid does not match the device is refused.
 * @param restBaseUrl Base URL of the calibration REST API (e.g. "https://cal.example.com").
 * @param devInfo Target device info; its serial and hardware type must match the calibration's.
 * @param manfInfo The device's manufacturing info, whose UID must match the calibration's manfUid, or NULL to skip that check.
 * @param calUuid The calUuid the calibration is stored under.
 * @return the HTTP response of the calibration fetch. statusCode == 200 on success; -1 indicates a
 *         connection/parse failure, 400 an empty calUuid or a device with no valid serial number, 404
 *         that no calibration is stored under calUuid, 409 that the calibration belongs to a different device.
 */
ISHttpRequest::Response ISDeviceCal::loadFromURLByUuid(const std::string& restBaseUrl, const dev_info_t& devInfo, const manufacturing_info_t* manfInfo, const std::string& calUuid) {
    const std::string devId = ISDevice::getIdAsString(devInfo);
    if (calUuid.empty() || !serialNumberIsSet(devInfo.serialNumber)) {
        ISHttpRequest::Response r;
        r.statusCode = 400;
        r.statusMessage = calUuid.empty() ? utils::string_format("[%s] No calUuid given, so no calibration can be loaded", devId.c_str())
                                          : utils::string_format("[%s] Device has no valid serial number, so it has no calibration in the DB", devId.c_str());
        log_error(IS_LOG_CALIBRATION, "%s", r.statusMessage.c_str());
        return r;
    }

    log_info(IS_LOG_CALIBRATION, "[%s] Fetching calibration %s from DB", devId.c_str(), calUuid.c_str());
    return fetchAndLoadCalUuid(restBaseUrl, devInfo, manfInfo, calUuid);
}

/**
 * @brief Fetch the calibration stored under calUuid, check that it belongs to the device, and load it.
 * @param restBaseUrl Base URL of the calibration REST API.
 * @param devInfo Target device info; its serial and hardware type must match the calibration's.
 * @param manfInfo The device's manufacturing info, whose UID must match the calibration's manfUid, or NULL to skip that check.
 * @param calUuid The calUuid the calibration is stored under.
 * @return the HTTP response, with the status codes listed at loadFromURLByUuid().
 */
ISHttpRequest::Response ISDeviceCal::fetchAndLoadCalUuid(const std::string& restBaseUrl, const dev_info_t& devInfo, const manufacturing_info_t* manfInfo, const std::string& calUuid) {
    using json = nlohmann::json;
    const std::string hwType = utils::getHardwareAsString(devInfo);
    const std::string devId = ISDevice::getIdAsString(devInfo);
    const std::string manfUid = manfInfo ? utils::manfUidToString(manfInfo->uid) : std::string();

    // Step 3: Fetch full calibration JSON
    std::string calUrl = restBaseUrl + "/api/calibration/" + calUuid;
    ISHttpRequest::Response calResp = ISHttpRequest::get(calUrl);

    if (calResp.statusCode == -1)
    {
        std::string msg = utils::string_format("[%s] Failed to fetch calibration data from %s", devId.c_str(), calUrl.c_str());
        log_error(IS_LOG_CALIBRATION, "%s", msg.c_str());
        {
            ISHttpRequest::Response r;
            r.statusCode = -1;
            r.statusMessage = msg;
            return r;
        }
    }

    if (calResp.statusCode != 200)
    {
        std::string msg = utils::string_format("[%s] Calibration DB returned HTTP %d for UUID %s: %s", devId.c_str(), calResp.statusCode, calUuid.c_str(), calResp.statusMessage.c_str());
        log_error(IS_LOG_CALIBRATION, "%s", msg.c_str());
        { ISHttpRequest::Response r; r.statusCode = calResp.statusCode; r.statusMessage = msg; return r; }
    }

    // Step 4: Parse the calibration, check that it belongs to this device, and load it
    json calJson;
    try {
        calJson = json::parse(calResp.body);
    } catch (const json::parse_error& e) {
        { ISHttpRequest::Response r; r.statusCode = -1; r.statusMessage = utils::string_format("Failed to parse calibration data from %s", calUrl.c_str()); return r; }
    }

    if (calJson.is_object() && calJson.contains("info") && calJson["info"].is_object())
    {
        const json& jInf = calJson["info"];
        std::string mismatch;
        uint32_t calSerial = 0;
        if (readInfoSerial(jInf, calSerial) && calSerial != devInfo.serialNumber)
            mismatch = utils::string_format("serial %s, not %s", utils::serialNumberToString(calSerial).c_str(), utils::serialNumberToString(devInfo.serialNumber).c_str());
        else if (jInf.contains("hwType") && jInf["hwType"].is_string() && jInf["hwType"].get<std::string>() != hwType)
            mismatch = utils::string_format("hardware %s, not %s", jInf["hwType"].get<std::string>().c_str(), hwType.c_str());
        else if (manfInfo && jInf.contains("manfUid") && jInf["manfUid"].is_string() && jInf["manfUid"].get<std::string>() != manfUid)
            mismatch = utils::string_format("manufacturing UID %s, not %s", jInf["manfUid"].get<std::string>().c_str(), manfUid.c_str());
        if (!mismatch.empty())
        {
            std::string msg = utils::string_format("[%s] Calibration %s is for %s; refusing to load it", devId.c_str(), calUuid.c_str(), mismatch.c_str());
            log_error(IS_LOG_CALIBRATION, "%s", msg.c_str());
            { ISHttpRequest::Response r; r.statusCode = 409; r.statusMessage = msg; return r; }
        }
    }

    if (!loadCalibrationFromJsonObj(calJson,  &ocal, &info, &data.dinfo, &data.tcal, &data.mcal, &pose))
    {
        { ISHttpRequest::Response r; r.statusCode = -1; r.statusMessage = utils::string_format("[%s] Failed to parse calibration from DB", devId.c_str()); return r; }
    }

    dbCalUuid_ = calUuid;
    std::string msg = utils::string_format("[%s] Successfully parsed calibration from DB (UUID: %s)", devId.c_str(), calUuid.c_str());
    log_info(IS_LOG_CALIBRATION, "%s", msg.c_str());
    { ISHttpRequest::Response r; r.statusCode = 200; r.statusMessage = msg; return r; }
}
