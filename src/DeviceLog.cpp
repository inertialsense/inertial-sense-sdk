/*
MIT LICENSE

Copyright (c) 2014-2025 Inertial Sense, Inc. - http://inertialsense.com

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files(the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions :

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

/**
 * @file DeviceLog.cpp
 * @brief Per-device log base class: file rotation, `.idx` sidecar indexing and the `.dvi` device-info sidecar.
 *
 * @author Inertial Sense, Inc.
 * @copyright Copyright (c) 2014-2026 Inertial Sense, Inc. All rights reserved.
 */

#include <chrono>
#include <ctime>
#include <string>
#include <sstream>
#include <sys/types.h>
#include <sys/stat.h>
#include <iomanip>
#include <iostream>
#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>

#include "ISDevice.h"
#include "DeviceLog.h"
#include "ISFileManager.h"
#include "ISConstants.h"
#include "ISDataMappings.h"
#include "ISLogFileFactory.h"
#include "util/util.h"

using namespace std;

cDeviceLog::cDeviceLog() {
    m_logStats.Clear();
}

cDeviceLog::cDeviceLog(device_handle_t dev) : device(dev)  {
    if (dev == nullptr)
        throw std::invalid_argument("cDeviceLog() must be passed a valid ISDevice instance.");
    m_devHdwId = ENCODE_DEV_INFO_TO_HDW_ID(dev->devInfo);
    m_devSerialNo = dev->devInfo.serialNumber;
    m_deviceId = dev->getIdAsString();
    m_logStats.Clear();
}

cDeviceLog::cDeviceLog(uint16_t hdwId, uint32_t serial) : m_devHdwId(hdwId), m_devSerialNo(serial) {
    m_logStats.Clear();
}

cDeviceLog::~cDeviceLog()
{
    // Close open files
    CloseISLogFile(m_pFile);
    CloseAllFiles();
}

void cDeviceLog::InitDeviceForWriting(const std::string& timestamp, const std::string& directory, uint64_t maxDiskSpace, uint32_t maxFileSize)
{
    m_timeStamp = timestamp;
    m_directory = directory;
    m_fileCount = 0;
    m_maxDiskSpace = maxDiskSpace;
    m_maxFileSize = maxFileSize;
    m_logSize = 0;
    m_writeMode = true;
    m_logStats.Clear();
    m_indexChunks.clear();
    m_sidecarSegmentLatched = false;  // the first segment takes the sidecar setting in force when it starts
    m_logStartUpTime = current_uptimeMs();
    // SN-8340: capture the absolute host wall-clock once, at log-open, so the
    // v2.1 .idx header carries a durable epoch anchor even for logs that never
    // acquire GPS. Per-record times stay relative (offset from m_logStartUpTime).
    m_captureEpochMs = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
}


void cDeviceLog::InitDeviceForReading()
{
    m_fileSize = 0;
    m_logSize = 0;
    m_fileCount = 0;
    m_writeMode = false;
    m_logStats.Clear();
}

bool cDeviceLog::CloseAllFiles()
{
    if (m_writeMode) {
        // Flush any buffered index records and finalize the .idx
        // header (rewrite at offset 0 with final totals + FINALIZED
        // flag). Order matters: chunk-write first so finalizeIndex
        // sees the right total count.
        if (!m_indexChunks.empty()) {
            writeIndexChunk();
        }
        finalizeIndex();
        m_sidecarSegmentLatched = false;  // the segment is finalized; the next one takes the sidecar setting in force when it starts

        string str = m_directory + "/summary_SN" + to_string(m_devSerialNo) + ".txt";
        m_logStats.WriteToFile(str);
    }
    return true;
}

/**
* Resets the log to the beginning
*/
void cDeviceLog::ResetToStart()
{
    CloseAllFiles();

    if (m_writeMode)
    {
        InitDeviceForWriting(m_timeStamp, m_directory, m_maxDiskSpace, m_maxFileSize);
    }
    else
    {
        InitDeviceForReading();
    }
    return;
}

bool cDeviceLog::OpenWithSystemApp()
{

#if PLATFORM_IS_WINDOWS

    std::wstring stemp = std::wstring(m_fileName.begin(), m_fileName.end());
    LPCWSTR filename = stemp.c_str();
    ShellExecuteW(0, 0, filename, 0, 0, SW_SHOW);

#endif

    return true;
}

bool cDeviceLog::SaveData(p_data_hdr_t *dataHdr, const uint8_t* dataBuf, protocol_type_t ptype)
{
    // Update log statistics
    if (dataHdr != NULL)
    {
        double timestamp = (ptype == _PTYPE_INERTIAL_SENSE_DATA ? cISDataMappings::TimestampOrCurrentTime(dataHdr, dataBuf) : current_timeSecD());
        m_logStats.LogData(ptype, dataHdr->id, dataHdr->size, timestamp);

        // Cache diagnostic DIDs for summary generation
        if (ptype == _PTYPE_INERTIAL_SENSE_DATA)
        {
            m_logStats.CacheDiagnosticData(dataHdr->id, dataBuf, dataHdr->size, timestamp);
        }

        // SN-8765 / PR #1333: this base method does NOT call addIndexRecord() -- indexing is
        // opt-in per format, not automatic here. `.idx` offsets must be the record's true
        // physical start position in a seekable segment file, and this base class has no way to
        // know that position for an arbitrary subclass. cDeviceLogSerial (.dat) stamps
        // `m_lastIndexOffset` and calls addIndexRecord() itself, immediately before calling into
        // this base, because it tracks a real on-disk offset. cDeviceLogRaw (.raw) does the same
        // from its own SaveData(int, ...) overload, which never reaches this method at all.
        // cDeviceLogCSV/JSON/KML call only this base method and track no such offset -- they
        // correctly get no `.idx` sidecar. (The payload-summing bump that used to run
        // unconditionally here is gone for the same reason: it summed PAYLOAD bytes only, with no
        // header or framing, so it was never a valid physical offset for anything that used it.)
    }

    return true;
}

bool cDeviceLog::SaveData(int dataSize, const uint8_t* dataBuf, cLogStats &globalLogStats)
{
    // Streaming raw-bytes path: no parsed header is available *here*,
    // but the caller (cDeviceLogRaw::SaveData) parses individual
    // packets and emits per-packet v2 index records inside its parser
    // loop. We deliberately do NOT call addIndexRecord(no-args) here
    // — it would clobber the per-packet emission with a coarser
    // chunk-level record carrying did=0. The offset increment is also
    // deferred to the caller so per-packet records capture the
    // chunk-start offset (D-01 / SN-7879).
    (void)dataSize;
    (void)dataBuf;
    (void)globalLogStats;
    return true;
}

bool cDeviceLog::SetupReadInfo(const string& directory, const string& serialNum, const string& timeStamp)
{
    m_directory = directory;
    m_fileCount = 0;
    m_timeStamp = timeStamp;
    m_fileNames.clear();
    vector<ISFileManager::file_info_t> fileInfos;
    SetSerialNumber((uint32_t)strtoul(serialNum.c_str(), NULL, 10));

    string regExp;
    if (serialNum == "0" && timeStamp == "")
    {   // Simple filename regular expression: [\/\\][0-9]+\.dat
        regExp = string("[\\/\\\\][0-9]+\\") + LogFileExtention();
    }
    else
    {   // Default filename regular expression: [\/\\]LOG_SN60339_.*\.dat
        regExp = string("[\\/\\\\]" IS_LOG_FILE_PREFIX) + serialNum + "_.*\\" + LogFileExtention();
    }
    // Search is case insensitive, finds both upper and lower case file extensions.

    ISFileManager::GetDirectorySpaceUsed(directory, regExp, fileInfos, false, false);

    if (fileInfos.size() != 0)
    {
        m_fileName = fileInfos[0].name;
        for (size_t i = 0; i < fileInfos.size(); i++)
        {
            m_fileNames.push_back(fileInfos[i].name);
        }
    }
    return true;
}


bool cDeviceLog::OpenNewSaveFile()
{
    // Close existing file
    CloseISLogFile(m_pFile);

    // Ensure directory exists
    if (m_directory.empty())
    {
        return false;
    }

    // create directory
    _MKDIR(m_directory.c_str());

    // Open new file
    // D-01 / SN-7879: every .raw segment gets its own .idx sidecar with
    // its own header + per-segment record counts and timestamps. Reset
    // the per-segment state here so segment N+1 doesn't inherit segment
    // N's flags and counters (which would skip the new segment's header
    // write and overstate its total_records).
    m_lastIndexOffset       = 0;
    m_idxHeaderWritten      = false;
    m_idxTotalRecords       = 0;
    m_idxFirstTimestampMs   = 0;
    m_idxLastTimestampMs    = 0;
    m_idxFirstTimestampSet  = false;
    m_fileCount++;
    uint32_t serNum = (device != nullptr ? device->devInfo.serialNumber : SerialNumber());
    if (!serNum)
        return false;

    m_fileName = GetNewBaseFileName(serNum, m_fileCount, NULL);
    m_pFile = CreateISLogFile(m_fileName + LogFileExtention(), "wb");
    m_fileSize = 0;

    if (m_pFile && m_pFile->isOpened())
    {
#if LOG_DEBUG_FILE_WRITE
        printf("cDeviceLog::OpenNewSaveFile %s\n", fileName.c_str());
#endif
        if (WantsDeviceInfoSidecar() && SidecarFilesInSegment()) {
            WriteDeviceInfoSidecar();
        }
        return true;
    }
    else
    {
#if LOG_DEBUG_FILE_WRITE
        printf("cDeviceLog::OpenNewSaveFile FAILED %s\n", fileName.c_str());
#endif
        return false;
    }
}

bool cDeviceLog::WriteDeviceInfoSidecar()
{
    if (m_fileName.empty() || device == nullptr)
    {
        return false;
    }

    const dev_info_t devInfo = device->devInfo;

    is_comm_instance_t comm = {};
    uint8_t commBuf[MAX_MSG_SIZE_ISB];
    is_comm_init(&comm, commBuf, sizeof(commBuf), NULLPTR);

    uint8_t pktBuf[MAX_MSG_SIZE_ISB];
    std::vector<uint8_t> out;

    int n = is_comm_data_to_buf(pktBuf, sizeof(pktBuf), &comm, DID_DEV_INFO, sizeof(dev_info_t), 0,
                                 const_cast<dev_info_t*>(&devInfo));
    if (n > 0)
    {
        out.insert(out.end(), pktBuf, pktBuf + n);
    }

    if (devInfo.hardwareType == IS_HARDWARE_TYPE_GPX)
    {
        gpx_flash_cfg_t flashCfg = device->gpxFlashCfg;
        n = is_comm_data_to_buf(pktBuf, sizeof(pktBuf), &comm, DID_GPX_FLASH_CFG, sizeof(gpx_flash_cfg_t), 0, &flashCfg);
    }
    else
    {
        nvm_flash_cfg_t flashCfg = device->imxFlashCfg;
        n = is_comm_data_to_buf(pktBuf, sizeof(pktBuf), &comm, DID_FLASH_CONFIG, sizeof(nvm_flash_cfg_t), 0, &flashCfg);
    }
    if (n > 0)
    {
        out.insert(out.end(), pktBuf, pktBuf + n);
    }

    if (out.empty())
    {
        return false;
    }

    cISLogFile dviFile(m_fileName + ".dvi", "wb");
    if (!dviFile.isOpened())
    {
        return false;
    }

    return dviFile.write(out.data(), out.size()) == out.size();
}


bool cDeviceLog::OpenNextReadFile()
{
    // Close file if open
    CloseISLogFile(m_pFile);

    if (m_fileCount == m_fileNames.size())
    {
        return false;
    }

    m_fileName = m_fileNames[m_fileCount++];
    m_pFile = CreateISLogFile(m_fileName, "rb");

    if (m_pFile)
    {

#if LOG_DEBUG_FILE_READ
        printf("cDeviceLog::OpenNextReadFile %s\n", m_fileName.c_str());
#endif
        return true;
    }
    else
    {
#if LOG_DEBUG_FILE_READ
        printf("cDeviceLog::OpenNextReadFile FAILED %s\n", m_fileName.c_str());
#endif
        return false;
    }
}

std::string cDeviceLog::GetNewBaseFileName(uint32_t serialNumber, uint32_t fileCount, const char* suffix)
{
    // The time stamp is not always a timestamp: NavPostProcess passes the name of the log folder it
    // is processing, so that its output lands in a folder of that name, and such a folder already
    // carries the prefix and the serial number.  Use only the part that follows them, so that the
    // file name carries each of them once.
    std::string timeStamp = m_timeStamp;
    size_t prefixPos = timeStamp.find(IS_LOG_FILE_PREFIX);
    if (prefixPos != std::string::npos)
    {
        size_t sep = timeStamp.find('_', prefixPos + sizeof(IS_LOG_FILE_PREFIX) - 1);
        timeStamp = (sep == std::string::npos) ? "" : timeStamp.substr(sep + 1);
    }

    return utils::string_format("%s/%s%u_%s_%04d%s",
                                m_directory.c_str(),
                                IS_LOG_FILE_PREFIX,
                                (unsigned)serialNumber,
                                timeStamp.c_str(),
                                (int)(fileCount % 10000),
                                (suffix == NULL || *suffix == 0 ? "" : (string("_") + suffix).c_str())
);
}

std::string cDeviceLog::GetNewFileName(uint32_t serialNumber, uint32_t fileCount, const char* suffix)
{
    return utils::string_format("%s%s",
        GetNewBaseFileName(serialNumber, fileCount, suffix).c_str(),
        LogFileExtention().c_str()
);
}

void cDeviceLog::UpdateStatsFromFile(p_data_buf_t *data)
{
    double timestamp = cISDataMappings::Timestamp(&data->hdr, data->buf);
    m_logStats.LogData(_PTYPE_INERTIAL_SENSE_DATA, data->hdr.id, data->hdr.size, timestamp);
}

void cDeviceLog::UpdateStatsFromFile(protocol_type_t ptype, int id, double timestamp)
{
    m_logStats.LogData(ptype, id, 0, timestamp);    // FIXME!! is bytes really 0? Maybe its the size of the ID struct?
}

device_handle_t cDeviceLog::Device() {
    return device;
}

dev_info_t cDeviceLog::DeviceInfo() {
    return device->devInfo;
}

void cDeviceLog::OnReadPacket(packet_t* pkt, protocol_type_t ptype) {
    if (pkt != NULL)
    {
        double timestamp = cISDataMappings::Timestamp(&pkt->dataHdr, pkt->data.ptr);
        m_logStats.LogData(ptype, pkt->dataHdr.id, pkt->dataHdr.size, timestamp);
    }
}

void cDeviceLog::OnReadData(p_data_buf_t* data)
{
    if (data != NULL)
    {
        double timestamp = cISDataMappings::Timestamp(&data->hdr, data->buf);
        m_logStats.LogData(_PTYPE_INERTIAL_SENSE_DATA, data->hdr.id, data->hdr.size, timestamp);
    }
}

// Pack the SDK's PROTOCOL_VERSION_CHAR0..3 quadruple into a single u32
// for the .idx header's `producer_version` field. Layout chosen so a
// hex dump reads "02 01 00 00" → SDK 2.1.0.0 left-to-right.
static inline uint32_t encode_sdk_producer_version() noexcept {
    return  (static_cast<uint32_t>(PROTOCOL_VERSION_CHAR0) << 24)
          | (static_cast<uint32_t>(PROTOCOL_VERSION_CHAR1) << 16)
          | (static_cast<uint32_t>(PROTOCOL_VERSION_CHAR2) <<  8)
          | (static_cast<uint32_t>(PROTOCOL_VERSION_CHAR3));
}

void cDeviceLog::addIndexRecord(const p_data_hdr_t* dataHdr, const uint8_t* dataBuf) {
    using namespace inertial_sense::idx;

    if (!SidecarFilesInSegment()) {
        return;  // no .idx for this segment
    }

    is_log_idx_record_v2_t rec{};
    rec.offset = m_lastIndexOffset;
    rec.reserved = 0;

    // SN-8383 (v2.1): stamp the host-uptime-since-log-start for EVERY record —
    // the per-record local clock v1 had and the v2 transition dropped. This is
    // independent of `timestamp` below (which still prefers the payload ToW),
    // so a downstream resolver can bracket a timeless record between the local
    // deltas of its timed neighbours instead of guessing by arrival index.
    const uint32_t logTimeOffset = static_cast<uint32_t>(current_uptimeMs() - m_logStartUpTime);
    rec.log_time_offset_ms = logTimeOffset;
    rec.reserved2       = 0;

    if (dataHdr != nullptr) {
        rec.did = dataHdr->id;
        // cISDataMappings::Timestamp returns 0.0 if the DID doesn't
        // carry one — that's the signal to fall back to the host
        // host-clock offset from log start, and clear the ToW flag.
        const double tsSeconds = cISDataMappings::Timestamp(dataHdr, dataBuf);
        if (tsSeconds > 0.0) {
            rec.timestamp = static_cast<uint64_t>(tsSeconds * 1000.0);
            // D0096: HAS_TIMESTAMP says the value is real; HAS_TOW additionally says which
            // domain it is in. They are different questions, and a record can answer yes to
            // the first and no to the second (any uptime-domain DID, e.g. DID_PIMU).
            //
            // Copilot review, #1316: and this code set BOTH regardless of domain, which the
            // comment directly above already said was wrong. HAS_TOW's documented meaning is
            // "carried a real GPS time-of-week ... can be used as a sync anchor", so setting it
            // for DID_PIMU made an uptime record look like a ToW anchor -- and
            // `sync_point_count` is derived from these bits, so a live sidecar over-counted its
            // own anchors. The reader's rebuild already classified by declared domain; this is
            // the live path catching up.
            rec.flags = IS_LOG_IDX_REC_FLAG_HAS_TIMESTAMP;
            if (cISDataMappings::TimestampDomain(dataHdr->id)
                    == cISDataMappings::eTimestampDomain::TIMESTAMP_DOMAIN_GPS_TOW) {
                rec.flags |= IS_LOG_IDX_REC_FLAG_HAS_TOW;
            }
        } else {
            rec.timestamp = logTimeOffset;
            rec.flags = 0;   // no payload time: `timestamp` is NOT a timestamp here
        }
    } else {
        // Streaming-only path: no DID, no payload timestamp. Fall back
        // to the host-clock offset from log start so the record still anchors a position
        // in the .raw segment by approximate time.
        rec.did = 0;
        rec.timestamp = logTimeOffset;
        rec.flags = 0;
    }

    // first/last for the header are tracked in writeIndexChunk(), against the records actually
    // written to this segment's .idx -- see the note there. Tracking them at append time was the
    // A2 live-path defect: a lazy OpenNewSaveFile() zeroed them after the records were buffered.

    m_indexChunks.push_back(rec);
    m_lastIndexTime = current_uptimeMs();
}

bool cDeviceLog::writeIndexChunk() {
    using namespace inertial_sense::idx;

    if (m_indexChunks.empty() && m_idxHeaderWritten) {
        return true; // nothing to do
    }

    if (!SidecarFilesInSegment()) {
        m_indexChunks.clear();  // no .idx for this segment
        return true;
    }

    // SN-8328: never emit an index for a segment that has no file name yet.
    // Writing "m_fileName + .idx" with an empty m_fileName would create an
    // orphan "./.idx" in the working directory (unassociated with any .raw).
    // Callers must open the segment file (OpenNewSaveFile) before indexing.
    if (m_fileName.empty()) {
        return false;
    }

    const std::string fileName = m_fileName + ".idx";
    cISLogFile indexFile(fileName, "ab");
    if (!indexFile.isOpened()) {
        return false;
    }

    // First chunk write: emit the v2 header. total_records /
    // first/last timestamps stay zero here — finalizeIndex() seeks(0)
    // and rewrites the header on close. ts_anchor = UptimeMs is
    // the conservative default; per-record `flags` bit 0 still tells
    // readers when a specific record actually carried a real ToW.
    if (!m_idxHeaderWritten) {
        is_log_idx_header_t hdr = makeDefaultHeader(
            encode_sdk_producer_version(),
            TimestampAnchor::UptimeMs,
            HeaderTimeSource::Mixed,
            m_captureEpochMs);
        hdr.flags |= IS_LOG_IDX_HDR_FLAG_HAS_LOG_TIME_OFFSET;   // SN-8383: every record carries log_time_offset_ms
        hdr.flags |= IS_LOG_IDX_HDR_FLAG_DECLARES_TS_VALIDITY;  // D0096: records stamp HAS_TIMESTAMP
        auto r = writeHeader(indexFile, hdr);
        if (!r) {
            return false;
        }
        m_idxHeaderWritten = true;
    }

    for (const auto& rec : m_indexChunks) {
        auto r = writeRecord(indexFile, rec);
        if (!r) {
            // writing error; whole file should be considered bad.
            return false;
        }
        // D0096 / audit A2 (proven 2026-09-20): track the header's transcription HERE, against
        // the records actually written into THIS segment's .idx, not at append time.
        //
        // `OpenNewSaveFile()` resets these counters so segment N+1 cannot inherit segment N's
        // -- correct in itself -- but it is invoked LAZILY, and on a short log it runs AFTER the
        // records have been buffered. Traced on the uptime-only fixture: all 41 records were
        // appended (tracking reached first=5 last=13900), then
        //   [OpenNewSaveFile] RESET (was first=5 last=13900 total=0 chunks=41)
        // zeroed both while those 41 records were still pending, and finalizeIndex() stamped
        // first=0 last=0 into an otherwise-correct 41-record FINALIZED header. Consumers then
        // fell through to a positional record read. Same lazy-open mechanism as the SN-8328
        // byte-offset defect, one field pair over.
        //
        // Skipping records that declare no timestamp is the other half: the branch above parks
        // `logTimeOffset` in `rec.timestamp` for timeless DIDs (deliberate -- the resolver and
        // RawSeriesBuilder read it there), so a blind transcription publishes an elapsed-time
        // offset as this segment's first timestamp. That is where the bogus 5 came from.
        if ((rec.flags & IS_LOG_IDX_REC_FLAG_HAS_TIMESTAMP) != 0) {
            // Explicit "set" flag rather than a `== 0` sentinel: 0 is a legal timestamp (ToW 0
            // is Sunday midnight, uptime 0 the first ms after boot), and removing that
            // ambiguity is what HAS_TIMESTAMP exists for -- reintroducing it here would undo it.
            if (!m_idxFirstTimestampSet) {
                m_idxFirstTimestampMs  = rec.timestamp;
                m_idxFirstTimestampSet = true;
            }
            m_idxLastTimestampMs = rec.timestamp;
        }
        ++m_idxTotalRecords;
    }
    m_indexChunks.clear();
    indexFile.close();  // unnecessary since this is destroyed on exit
    return true;
}

bool cDeviceLog::finalizeIndex() {
    using namespace inertial_sense::idx;

    // Idempotent: if no header was ever written (no records emitted)
    // there's nothing to finalize.
    if (!m_idxHeaderWritten) {
        return true;
    }

    const std::string fileName = m_fileName + ".idx";
    // Open r+b so we can seek to offset 0 and rewrite the header.
    cISLogFile indexFile(fileName, "rb+");
    if (!indexFile.isOpened()) {
        return false;
    }

    if (indexFile.seek(0, SEEK_SET) != 0) {
        return false;
    }

    is_log_idx_header_t hdr = makeDefaultHeader(
        encode_sdk_producer_version(),
        TimestampAnchor::UptimeMs,
        HeaderTimeSource::Mixed,
        m_captureEpochMs);
    hdr.total_records       = m_idxTotalRecords;
    hdr.first_timestamp_ms  = m_idxFirstTimestampMs;
    hdr.last_timestamp_ms   = m_idxLastTimestampMs;
    log_debug(IS_LOG_ISLOG, "%s: finalize idx header: %llu record(s), transcribed span [%llu..%llu]",
              fileName.c_str(), (unsigned long long)m_idxTotalRecords,
              (unsigned long long)m_idxFirstTimestampMs,
              (unsigned long long)m_idxLastTimestampMs);
    // SN-8629: ts_anchor = UptimeMs (set above by makeDefaultHeader) would be
    // a lie if the first/last timestamps landed in different domains -- flag it
    // Mixed so cross-segment consumers (ISDeviceLog::fromSegments) know these
    // two values aren't safely comparable against another segment's.
    if (timestampsLookMixedDomain(hdr.first_timestamp_ms, hdr.last_timestamp_ms)) {
        hdr.ts_anchor = static_cast<uint8_t>(TimestampAnchor::Mixed);
    }
    // Preserve the v2.1 flags across the finalize header rewrite (the plain
    // "= FINALIZED" would otherwise drop HAS_LOG_TIME_OFFSET / HAS_CAPTURE_EPOCH).
    hdr.flags               = static_cast<uint8_t>(
                                  IS_LOG_IDX_HDR_FLAG_FINALIZED
                                | IS_LOG_IDX_HDR_FLAG_HAS_LOG_TIME_OFFSET
                                | IS_LOG_IDX_HDR_FLAG_DECLARES_TS_VALIDITY
                                | (m_captureEpochMs ? IS_LOG_IDX_HDR_FLAG_HAS_CAPTURE_EPOCH : 0));

    auto r = writeHeader(indexFile, hdr);
    if (!r) {
        return false;
    }
    return true;
}
