/**
 * @file test_device_log.cpp
 * @brief D-05 / SN-7896 — ISDeviceLog composition tests.
 *
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <gtest/gtest.h>

#include "com_manager.h"  // first — see test_log_reader.cpp comment

#include "DataChunk.h"
#include "DeviceLog.h"
#include "ISDevice.h"
#include "ISDeviceLog.h"
#include "ISFileManager.h"
#include "ISLogFile.h"      // cISLogFile (SN-8383/8340 .idx inspection)
#include "ISLogIndex.h"     // idx::readHeader / readRecord / v2.1 flags
#include "ISLogger.h"
#include "test_data_utils.h"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <list>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <unistd.h>

using namespace inertial_sense;
namespace fs = std::filesystem;

namespace {

constexpr uint16_t kIMX5HwId  = ENCODE_HDW_ID(IS_HARDWARE_TYPE_IMX, 5, 0);
constexpr uint32_t kSerialA   = 49351u;
constexpr uint32_t kSerialB   = 61208u;

struct DeviceLogFixture {
    fs::path                          directory;
    std::vector<fs::path>             segmentsA;       // device kSerialA
    std::vector<fs::path>             segmentsB;       // device kSerialB (multi-device variant)
    std::list<std::vector<uint8_t>*>  messages;
};

// Build a fixture with N rollover segments for the given device, by
// forcing a small maxFileSize on cISLogger.
DeviceLogFixture buildSingleDeviceFixture(const std::string& hint,
                                          uint32_t serial,
                                          float totalSizeMB,
                                          uint32_t maxSegBytes) {
    DeviceLogFixture f;
    char dirBuf[256];
    std::snprintf(dirBuf, sizeof(dirBuf),
                  "/tmp/test_device_log_%s_%d_%ld",
                  hint.c_str(), ::getpid(),
                  static_cast<long>(::time(nullptr)));
    f.directory = dirBuf;
    ISFileManager::DeleteDirectory(f.directory.string());

    GenerateRawLogData(f.messages, totalSizeMB);
    if (f.messages.empty()) return f;

    {
        cISLogger logger;
        cISLogger::sSaveOptions opts;
        opts.logType               = cISLogger::LOGTYPE_RAW;
        opts.useSubFolderTimestamp = false;
        opts.maxFileSize           = maxSegBytes;
        if (!logger.InitSave(f.directory.string(), opts)) return f;
        auto devLogger = logger.registerDevice(kIMX5HwId, serial);
        if (!devLogger) return f;
        logger.EnableLogging(true);
        for (auto* msg : f.messages) {
            logger.LogData(devLogger, msg->size(),
                           reinterpret_cast<const uint8_t*>(msg->data()));
        }
        logger.CloseAllFiles();
    }

    std::vector<ISFileManager::file_info_t> files;
    ISFileManager::GetAllFilesInDirectory(f.directory.string(), true,
                                          "\\.raw$", files);
    std::sort(files.begin(), files.end(),
              [](const auto& a, const auto& b){ return a.name < b.name; });
    for (auto& info : files) {
        f.segmentsA.emplace_back(info.name);
    }
    return f;
}

void teardown(DeviceLogFixture& f) {
    for (auto* m : f.messages) delete m;
    f.messages.clear();
    if (!f.directory.empty() && fs::exists(f.directory)) {
        ISFileManager::DeleteDirectory(f.directory.string());
    }
}

} // namespace

TEST(ISDeviceLog, ComposesMultipleSegmentsFromOneDevice) {
    // 2 MB log split into ~500 KB segments → ~4 segments.
    auto f = buildSingleDeviceFixture("multi", kSerialA, 2.0f, 512 * 1024);
    ASSERT_FALSE(f.segmentsA.empty()) << "fixture failed to produce segments";
    ASSERT_GE(f.segmentsA.size(), 2u) << "need ≥2 segments for this test";

    auto dl = ISDeviceLog::fromSegments(f.segmentsA);
    ASSERT_TRUE(dl.has_value()) << "fromSegments: " << dl.error().message;

    EXPECT_EQ(dl->deviceId(), kSerialA);
    EXPECT_EQ(dl->segmentCount(), f.segmentsA.size());
    EXPECT_GT(dl->recordCount(), 0u);

    // Sum-of-segments equals composed total.
    std::size_t sum = 0;
    for (std::size_t i = 0; i < dl->segmentCount(); ++i) {
        sum += dl->segment(i).recordCount();
    }
    EXPECT_EQ(dl->recordCount(), sum);

    // allRecords iterates every record across segments.
    std::size_t walked = 0;
    for ([[maybe_unused]] ISRecordView v : dl->allRecords()) ++walked;
    EXPECT_EQ(walked, dl->recordCount());

    teardown(f);
}

TEST(ISDeviceLog, RefusesSegmentsFromDifferentDevices) {
    auto fA = buildSingleDeviceFixture("mismatch_a", kSerialA, 0.5f, 1024 * 1024);
    auto fB = buildSingleDeviceFixture("mismatch_b", kSerialB, 0.5f, 1024 * 1024);
    ASSERT_FALSE(fA.segmentsA.empty());
    ASSERT_FALSE(fB.segmentsA.empty());

    std::vector<fs::path> mixed = fA.segmentsA;
    mixed.push_back(fB.segmentsA.front());

    auto dl = ISDeviceLog::fromSegments(mixed);
    ASSERT_FALSE(dl.has_value())
        << "expected fromSegments to refuse a mixed-device list";
    EXPECT_EQ(dl.error().code, ISErrorCode::Corrupted);
    // Message should name both serials.
    EXPECT_NE(dl.error().message.find(std::to_string(kSerialA)), std::string::npos);
    EXPECT_NE(dl.error().message.find(std::to_string(kSerialB)), std::string::npos);

    teardown(fA);
    teardown(fB);
}

TEST(ISDeviceLog, EmptyInputReturnsInvalidArgument) {
    auto dl = ISDeviceLog::fromSegments({});
    ASSERT_FALSE(dl.has_value());
    EXPECT_EQ(dl.error().code, ISErrorCode::InvalidArgument);
}

TEST(ISDeviceLog, RecordsByDidFiltersAcrossSegments) {
    auto f = buildSingleDeviceFixture("perdid", kSerialA, 1.5f, 384 * 1024);
    ASSERT_GE(f.segmentsA.size(), 2u);

    auto dl = ISDeviceLog::fromSegments(f.segmentsA);
    ASSERT_TRUE(dl.has_value());

    auto dids = dl->presentDids();
    ASSERT_FALSE(dids.empty());

    // The sum of records(did).size() across all DIDs must equal the
    // composed total (every record has a DID).
    std::size_t accum = 0;
    for (auto did : dids) {
        accum += dl->records(did).size();
    }
    EXPECT_EQ(accum, dl->recordCount());

    teardown(f);
}

TEST(ISDeviceLog, SeekCrossesSegmentBoundary) {
    auto f = buildSingleDeviceFixture("seek", kSerialA, 1.0f, 256 * 1024);
    ASSERT_GE(f.segmentsA.size(), 2u);

    auto dl = ISDeviceLog::fromSegments(f.segmentsA);
    ASSERT_TRUE(dl.has_value());

    // Pick a target timestamp halfway through the composed span.
    const uint64_t lo = dl->spanStart().value;
    const uint64_t hi = dl->spanEnd().value;
    if (lo == 0 || hi == 0 || lo == hi) {
        teardown(f);
        GTEST_SKIP() << "fixture span isn't usable for seek test";
    }
    const uint64_t target = lo + (hi - lo) / 2;

    auto it = dl->seek(TimeStamp::fromPayloadToW(target, kSerialA));
    ASSERT_NE(it, dl->allRecords().end());
    EXPECT_GE((*it).timestamp().value, target);

    teardown(f);
}

TEST(ISDeviceLog, SegmentBoundaryCallbackFires) {
    auto f = buildSingleDeviceFixture("boundary", kSerialA, 1.0f, 256 * 1024);
    ASSERT_GE(f.segmentsA.size(), 2u);

    auto dl = ISDeviceLog::fromSegments(f.segmentsA);
    ASSERT_TRUE(dl.has_value());

    std::atomic<std::size_t> boundaryHits{0};
    dl->setOnSegmentBoundary([&](std::size_t){ ++boundaryHits; });

    for ([[maybe_unused]] ISRecordView v : dl->allRecords()) { /* drain */ }
    // For N segments we expect (N-1) boundary crossings.
    EXPECT_EQ(boundaryHits.load(), dl->segmentCount() - 1);

    teardown(f);
}

// The span walkers notify a segment-boundary consumer as an iteration does, whether or not the records that follow the boundary pass the filter.
TEST(ISDeviceLog, SpanWalkersFireTheSegmentBoundaryCallback) {
    auto f = buildSingleDeviceFixture("walker_boundary", kSerialA, 1.0f, 256 * 1024);
    ASSERT_GE(f.segmentsA.size(), 2u);

    auto dl = ISDeviceLog::fromSegments(f.segmentsA);
    ASSERT_TRUE(dl.has_value());

    std::atomic<std::size_t> boundaryHits{0};
    dl->setOnSegmentBoundary([&](std::size_t) { ++boundaryHits; });
    const auto none = [](const ISRecordView&) { return true; };
    const std::size_t crossings = dl->segmentCount() - 1;

    // Every record passes.
    dl->forEachRecord(TimeStamp::fromPayloadToW(0, 0), TimeStamp::fromPayloadToW(UINT64_MAX, 0), {}, none);
    EXPECT_EQ(boundaryHits.load(), crossings);

    // No record passes, so every record after a boundary is filtered out.
    boundaryHits = 0;
    dl->forEachRecordInLogTime(UINT32_MAX, UINT32_MAX, {}, none);
    EXPECT_EQ(boundaryHits.load(), crossings);
    boundaryHits = 0;
    dl->forEachRecordInArrival(UINT64_MAX - 1, UINT64_MAX, {}, none);
    EXPECT_EQ(boundaryHits.load(), crossings);

    teardown(f);
}

// SN-8339 — the cross-segment iterator stamps a dense global arrival index
// (0..N-1 in composition order), and a per-DID filtered range carries the SAME
// global index (not a per-DID local counter) so the multi-boot resolver keys
// correctly regardless of which range produced the view.
TEST(ISDeviceLog, StampsGlobalArrivalIndexAcrossSegments) {
    auto f = buildSingleDeviceFixture("arrival", kSerialA, 1.0f, 256 * 1024);
    ASSERT_GE(f.segmentsA.size(), 2u) << "need >=2 segments to prove global (not per-segment) index";

    auto dl = ISDeviceLog::fromSegments(f.segmentsA);
    ASSERT_TRUE(dl.has_value()) << dl.error().message;

    // allRecords() yields a dense 0..N-1 arrival index, strictly in order.
    std::vector<uint32_t> didByArrival(dl->recordCount(), 0u);
    uint64_t expected = 0;
    for (ISRecordView v : dl->allRecords()) {
        ASSERT_LT(expected, dl->recordCount());
        EXPECT_EQ(v.arrivalIndex(), expected);
        didByArrival[expected] = v.did();
        ++expected;
    }
    EXPECT_EQ(expected, dl->recordCount());

    // A per-DID filtered range carries the GLOBAL arrival index — each view's
    // index maps back to its own DID in the allRecords() ordering.
    auto dids = dl->presentDids();
    ASSERT_FALSE(dids.empty());
    uint64_t checked = 0;
    for (ISRecordView v : dl->records(dids.front())) {
        ASSERT_NE(v.arrivalIndex(), ISRecordView::kNoArrivalIndex);
        ASSERT_LT(v.arrivalIndex(), dl->recordCount());
        EXPECT_EQ(didByArrival[v.arrivalIndex()], v.did());
        ++checked;
    }
    EXPECT_EQ(checked, dl->records(dids.front()).size());

    teardown(f);
}

// SN-8383 / SN-8340 — the live logger writes a v2.1 .idx: 32-byte records with
// a per-record log-start time-offset (arrival-monotonic), and a durable capture
// epoch + the two feature flags in the header.
TEST(ISDeviceLog, WriterStampsV21LogTimeOffsetAndCaptureEpoch) {
    using namespace inertial_sense::idx;
    auto f = buildSingleDeviceFixture("v21", kSerialA, 0.3f, 1u << 30);  // one segment
    ASSERT_FALSE(f.segmentsA.empty());

    fs::path idxPath = f.segmentsA.front();
    idxPath.replace_extension(".idx");
    ASSERT_TRUE(fs::exists(idxPath)) << idxPath;

    cISLogFile in(idxPath.string(), "rb");
    ASSERT_TRUE(in.isOpened());
    auto hdrR = readHeader(in);
    ASSERT_TRUE(hdrR.has_value()) << hdrR.error().message;

    // v2.1 header: 32-byte records, both feature flags, a real host wall-clock.
    EXPECT_EQ(hdrR->record_size, IS_LOG_IDX_RECORD_V2_1_SIZE);
    EXPECT_NE(hdrR->flags & IS_LOG_IDX_HDR_FLAG_HAS_LOG_TIME_OFFSET, 0u);
    EXPECT_NE(hdrR->flags & IS_LOG_IDX_HDR_FLAG_HAS_CAPTURE_EPOCH, 0u);
    EXPECT_GT(hdrR->capture_epoch_ms, 1'400'000'000'000ULL)   // > ~2014 => a real epoch, not uptime
        << "capture_epoch_ms should be a recent host wall-clock (SN-8340)";
    ASSERT_GT(hdrR->total_records, 0u);

    // Per-record log_time_offset_ms is present and arrival-monotonic (the host
    // clock only advances). Not asserting non-zero: a very fast write could keep
    // every delta within the same millisecond; monotonicity is the invariant.
    uint64_t prev = 0;
    for (uint64_t i = 0; i < hdrR->total_records; ++i) {
        auto recR = readRecord(in, hdrR->record_size);
        ASSERT_TRUE(recR.has_value()) << "record " << i << ": " << recR.error().message;
        EXPECT_GE(recR->log_time_offset_ms, prev)
            << "log_time_offset_ms must be arrival-monotonic (record " << i << ")";
        prev = recR->log_time_offset_ms;
    }

    teardown(f);
}

// ---------------------------------------------------------------------------
// No Jira card (rolled into SN-8629 at Kyle's request): a log segment that
// never itself streams a DID_DEV_INFO/FLASH_CONFIG record (a mid-session
// rollover, or a device that was already configured before logging started)
// has no way for a reader that opens ONLY that segment to identify the
// device. Fix: cDeviceLog::OpenNewSaveFile() now writes a one-time ".dvi"
// sidecar (same base name as the segment) containing a single DID_DEV_INFO
// record and a single DID_FLASH_CONFIG/DID_GPX_FLASH_CFG record, in raw ISB
// wire format, snapshotting whatever the bound ISDevice has cached at that
// instant. Only cDeviceLogRaw/cDeviceLogSerial (the raw-ISB-wire formats)
// opt in; CSV/JSON/KML don't.
// ---------------------------------------------------------------------------

namespace {

// Parses a .dvi (or any raw-ISB-wire byte stream) and returns each
// DID_DEV_INFO/DID_FLASH_CONFIG/DID_GPX_FLASH_CFG record found, in order.
struct DviRecord {
    uint32_t did;
    std::vector<uint8_t> payload;
};

std::vector<DviRecord> parseDviFile(const fs::path& path) {
    std::vector<DviRecord> out;
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) return out;
    std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());

    is_comm_instance_t comm{};
    uint8_t commBuf[MAX_MSG_SIZE];
    is_comm_init(&comm, commBuf, sizeof(commBuf), NULL);

    for (uint8_t b : bytes) {
        protocol_type_t p = is_comm_parse_byte(&comm, b);
        if (p != _PTYPE_INERTIAL_SENSE_DATA && p != _PTYPE_INERTIAL_SENSE_CMD) continue;
        DviRecord rec;
        rec.did = comm.rxPkt.dataHdr.id;
        rec.payload.assign(comm.rxPkt.data.ptr, comm.rxPkt.data.ptr + comm.rxPkt.dataHdr.size);
        out.push_back(std::move(rec));
    }
    return out;
}

// Builds a device with fully-controlled devInfo/flash-config content and logs
// one small buffer through a fresh cISLogger (LOGTYPE_RAW or LOGTYPE_DAT) so
// exactly one segment opens, then closes. Returns the segment's base path
// (without extension) and the fixture directory (caller deletes it).
struct DviFixture {
    fs::path directory;
    fs::path segmentBase;  // directory / basename, no extension
};

DviFixture buildDviFixture(const char* tag, cISLogger::eLogType logType,
                           uint8_t hardwareType, uint32_t serial) {
    DviFixture f;
    char dirBuf[256];
    std::snprintf(dirBuf, sizeof(dirBuf), "/tmp/test_device_log_dvi_%s_%d_%ld",
                  tag, ::getpid(), static_cast<long>(::time(nullptr)));
    f.directory = dirBuf;
    ISFileManager::DeleteDirectory(f.directory.string());

    dev_info_t devInfo{};
    devInfo.hardwareType = hardwareType;
    devInfo.serialNumber = serial;
    devInfo.hardwareVer[0] = 1;
    devInfo.hardwareVer[1] = 2;

    auto device = std::make_shared<ISDevice>(devInfo);
    if (hardwareType == IS_HARDWARE_TYPE_GPX) {
        device->gpxFlashCfg.checksum = 0xABCD1234u;
    } else {
        device->imxFlashCfg.checksum = 0xABCD1234u;
    }

    cISLogger logger;
    cISLogger::sSaveOptions opts;
    opts.logType = logType;
    opts.useSubFolderTimestamp = false;
    if (!logger.InitSave(f.directory.string(), opts)) return f;
    auto devLogger = logger.registerDevice(device);
    if (!devLogger) return f;
    logger.EnableLogging(true);

    const uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    if (logType == cISLogger::LOGTYPE_RAW) {
        logger.LogData(devLogger, sizeof(payload), payload);
    } else {
        // LogData(devLogger, int, const uint8_t*) is RAW-only; every other
        // format (including DAT) takes an already-parsed p_data_hdr_t.
        p_data_hdr_t hdr{};
        hdr.id = DID_DIAGNOSTIC_MESSAGE;
        hdr.size = sizeof(payload);
        hdr.offset = 0;
        logger.LogData(devLogger, &hdr, payload);
    }
    logger.CloseAllFiles();

    std::vector<ISFileManager::file_info_t> files;
    const char* ext = (logType == cISLogger::LOGTYPE_RAW) ? "\\.raw$" : "\\.dat$";
    ISFileManager::GetAllFilesInDirectory(f.directory.string(), true, ext, files);
    if (!files.empty()) {
        fs::path p(files.front().name);
        f.segmentBase = p.parent_path() / p.stem();
    }
    return f;
}

} // namespace

TEST(DeviceInfoSidecar, RawWriterEmitsDviWithDevInfoAndImxFlashConfig) {
    auto f = buildDviFixture("raw_imx", cISLogger::LOGTYPE_RAW, IS_HARDWARE_TYPE_IMX, 71501u);
    ASSERT_FALSE(f.segmentBase.empty()) << "fixture failed to produce a segment";

    const fs::path dviPath = fs::path(f.segmentBase.string() + ".dvi");
    ASSERT_TRUE(fs::exists(dviPath)) << dviPath;

    auto recs = parseDviFile(dviPath);
    ASSERT_EQ(recs.size(), 2u) << "expected exactly DID_DEV_INFO + DID_FLASH_CONFIG";

    EXPECT_EQ(recs[0].did, static_cast<uint32_t>(DID_DEV_INFO));
    ASSERT_EQ(recs[0].payload.size(), sizeof(dev_info_t));
    dev_info_t devInfo{};
    std::memcpy(&devInfo, recs[0].payload.data(), sizeof(devInfo));
    EXPECT_EQ(devInfo.serialNumber, 71501u);
    EXPECT_EQ(devInfo.hardwareType, static_cast<uint8_t>(IS_HARDWARE_TYPE_IMX));

    EXPECT_EQ(recs[1].did, static_cast<uint32_t>(DID_FLASH_CONFIG));
    ASSERT_EQ(recs[1].payload.size(), sizeof(nvm_flash_cfg_t));
    nvm_flash_cfg_t flashCfg{};
    std::memcpy(&flashCfg, recs[1].payload.data(), sizeof(flashCfg));
    EXPECT_EQ(flashCfg.checksum, 0xABCD1234u);

    ISFileManager::DeleteDirectory(f.directory.string());
}

TEST(DeviceInfoSidecar, RawWriterEmitsGpxFlashConfigForGpxHardware) {
    auto f = buildDviFixture("raw_gpx", cISLogger::LOGTYPE_RAW, IS_HARDWARE_TYPE_GPX, 71502u);
    ASSERT_FALSE(f.segmentBase.empty()) << "fixture failed to produce a segment";

    auto recs = parseDviFile(fs::path(f.segmentBase.string() + ".dvi"));
    ASSERT_EQ(recs.size(), 2u);

    // DID_DEV_INFO stays DID_DEV_INFO regardless of hardware type -- only the
    // flash-config DID is conditional (per spec).
    EXPECT_EQ(recs[0].did, static_cast<uint32_t>(DID_DEV_INFO));

    EXPECT_EQ(recs[1].did, static_cast<uint32_t>(DID_GPX_FLASH_CFG));
    ASSERT_EQ(recs[1].payload.size(), sizeof(gpx_flash_cfg_t));
    gpx_flash_cfg_t flashCfg{};
    std::memcpy(&flashCfg, recs[1].payload.data(), sizeof(flashCfg));
    EXPECT_EQ(flashCfg.checksum, 0xABCD1234u);

    ISFileManager::DeleteDirectory(f.directory.string());
}

TEST(DeviceInfoSidecar, DatWriterAlsoEmitsDvi) {
    auto f = buildDviFixture("dat_imx", cISLogger::LOGTYPE_DAT, IS_HARDWARE_TYPE_IMX, 71503u);
    ASSERT_FALSE(f.segmentBase.empty()) << "fixture failed to produce a segment";

    const fs::path dviPath = fs::path(f.segmentBase.string() + ".dvi");
    EXPECT_TRUE(fs::exists(dviPath)) << dviPath << " -- .dat (cDeviceLogSerial) must also opt in";

    auto recs = parseDviFile(dviPath);
    ASSERT_EQ(recs.size(), 2u);
    EXPECT_EQ(recs[0].did, static_cast<uint32_t>(DID_DEV_INFO));
    EXPECT_EQ(recs[1].did, static_cast<uint32_t>(DID_FLASH_CONFIG));

    ISFileManager::DeleteDirectory(f.directory.string());
}

TEST(DeviceInfoSidecar, NoDviWhenNoDeviceBound) {
    // A cDeviceLog constructed from bare hdwId/serialNo (no live ISDevice) has
    // nothing to snapshot -- must silently skip the sidecar, not crash or emit
    // an empty one.
    char dirBuf[256];
    std::snprintf(dirBuf, sizeof(dirBuf), "/tmp/test_device_log_dvi_nodev_%d_%ld",
                  ::getpid(), static_cast<long>(::time(nullptr)));
    const std::string dir = dirBuf;
    ISFileManager::DeleteDirectory(dir);

    cISLogger logger;
    cISLogger::sSaveOptions opts;
    opts.logType = cISLogger::LOGTYPE_RAW;
    opts.useSubFolderTimestamp = false;
    ASSERT_TRUE(logger.InitSave(dir, opts));
    auto devLogger = logger.registerDevice(kIMX5HwId, 71504u);
    ASSERT_TRUE(devLogger != nullptr);
    logger.EnableLogging(true);

    const uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    logger.LogData(devLogger, sizeof(payload), payload);
    logger.CloseAllFiles();

    std::vector<ISFileManager::file_info_t> dviFiles;
    ISFileManager::GetAllFilesInDirectory(dir, true, "\\.dvi$", dviFiles);
    EXPECT_TRUE(dviFiles.empty()) << "no bound ISDevice -- must not create a .dvi";

    ISFileManager::DeleteDirectory(dir);
}

// ---------------------------------------------------------------------------------------------
// DID_DIAGNOSTIC_MESSAGE text log (SN-9073)
//
// cISLogger::LogData() appends the message of every DID_DIAGNOSTIC_MESSAGE to diagnostic_<serial>.txt. The packet only has to carry the bytes the device
// sent (header.size starting at header.offset), so the message may be shorter than the 256-byte field and need not contain its NUL terminator. Each
// payload below is followed by bytes that are NOT part of the packet, so a reader that trusts a terminator reports them.
// ---------------------------------------------------------------------------------------------

namespace {

constexpr uint32_t DIAG_MSG_OFFSET = offsetof(diag_msg_t, message);    //!< Struct offset at which the message text starts.

/**
 * Logs one DID_DIAGNOSTIC_MESSAGE packet and returns the diagnostic text file it produced.
 * @param payload the packet bytes, the first @p packetSize of which are sent; the rest is out-of-packet memory
 * @param packetSize the p_data_hdr_t size
 * @return the contents of diagnostic_<serial>.txt, empty if it was not created
 */
std::string logDiagnosticPacket(const std::vector<uint8_t>& payload, uint32_t packetSize) {
    char dirBuf[256];
    std::snprintf(dirBuf, sizeof(dirBuf), "/tmp/test_device_log_diag_%d_%ld", ::getpid(), static_cast<long>(::time(nullptr)));
    const fs::path directory = dirBuf;
    ISFileManager::DeleteDirectory(directory.string());

    dev_info_t devInfo{};
    devInfo.hardwareType = IS_HARDWARE_TYPE_IMX;
    devInfo.serialNumber = 71504u;
    auto device = std::make_shared<ISDevice>(devInfo);

    std::string text;
    {
        cISLogger logger;
        cISLogger::sSaveOptions opts;
        opts.logType = cISLogger::LOGTYPE_DAT;
        opts.useSubFolderTimestamp = false;
        if (logger.InitSave(directory.string(), opts)) {
            auto devLogger = logger.registerDevice(device);
            logger.EnableLogging(true);
            p_data_hdr_t hdr{};
            hdr.id = DID_DIAGNOSTIC_MESSAGE;
            hdr.size = packetSize;
            hdr.offset = 0;
            logger.LogData(devLogger, &hdr, payload.data());
            logger.CloseAllFiles();
        }
    }

    std::ifstream in(directory / "diagnostic_71504.txt", std::ios::binary);
    text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    ISFileManager::DeleteDirectory(directory.string());
    return text;
}

/** @return an 8-byte diag_msg_t header followed by @p tail */
std::vector<uint8_t> diagPayload(const std::string& tail) {
    std::vector<uint8_t> bytes(DIAG_MSG_OFFSET, 0);
    bytes.insert(bytes.end(), tail.begin(), tail.end());
    return bytes;
}

} // namespace

TEST(DiagnosticMessageLog, UnterminatedMessageIsLoggedFromTheBytesReceivedOnly) {
    // The packet is the header plus "abcd", 12 bytes, with no terminator. "X" and the NUL after it are not part of the packet.
    const std::string tail("abcdX\0", 6);
    EXPECT_EQ("abcd\n", logDiagnosticPacket(diagPayload(tail), DIAG_MSG_OFFSET + 4));
}

TEST(DiagnosticMessageLog, MessageEndingInNewlineIsNotGivenAnother) {
    const std::string tail("hi\n\0", 4);
    EXPECT_EQ("hi\n", logDiagnosticPacket(diagPayload(tail), DIAG_MSG_OFFSET + static_cast<uint32_t>(tail.size())));
}

TEST(DiagnosticMessageLog, TerminatedMessageGetsOneNewline) {
    const std::string tail("hello\0junk", 10);
    EXPECT_EQ("hello\n", logDiagnosticPacket(diagPayload(tail), DIAG_MSG_OFFSET + 6));
}

TEST(DiagnosticMessageLog, PacketWithNoMessageBytesLogsNothing) {
    // Only the 8-byte header was sent. What follows it in memory is not a message.
    EXPECT_EQ("", logDiagnosticPacket(diagPayload(std::string("XXXX\0", 5)), DIAG_MSG_OFFSET));
}

// ---------------------------------------------------------------------------------------------
// .dat device/manufacturing info de-duplication and sidecar control
//
// Calibration polls DID_DEV_INFO and DID_MANUFACTURING_INFO about once a second, which made a third of every temperature-calibration .dat a copy of
// content that never changes. cDeviceLogSerial now writes each of them once per file, plus once more each time the content changes. Manufacturing
// logs also turn off the .idx and .dvi sidecar files through sSaveOptions::writeSidecarFiles.
// ---------------------------------------------------------------------------------------------

namespace {

constexpr uint32_t DAT_TEST_SERIAL = 71510u;  //!< serial number of the device the .dat tests log for

/**
 * Counts the records of each data set in one .dat file by walking its chunk headers and the p_data_hdr_t/payload pairs inside them.
 * @param path the .dat file to read
 * @return record count by data set ID; empty if the file can't be read
 */
std::map<uint32_t, int> countDatRecords(const fs::path& path) {
    std::map<uint32_t, int> counts;
    std::ifstream in(path, std::ios::binary);
    std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    size_t pos = 0;
    while (pos + sizeof(sChunkHeader) <= bytes.size()) {
        sChunkHeader hdr;
        std::memcpy(&hdr, &bytes[pos], sizeof(hdr));
        if (hdr.marker != DATA_CHUNK_MARKER) {
            break;
        }
        size_t rec = pos + offsetof(sChunkHeader, protocolVersion) + hdr.dataOffset;
        const size_t end = rec + hdr.dataSize;
        while (rec + sizeof(p_data_hdr_t) <= end && end <= bytes.size()) {
            p_data_hdr_t dataHdr;
            std::memcpy(&dataHdr, &bytes[rec], sizeof(dataHdr));
            counts[dataHdr.id]++;
            rec += sizeof(dataHdr) + dataHdr.size;
        }
        pos = end;
    }
    return counts;
}

/**
 * Returns the files in @p directory whose names end in @p extension, sorted by name.
 * @param directory directory to search
 * @param extensionRegex regular expression for the file name ending, for example "\\.dat$"
 * @return matching file paths in name order
 */
std::vector<fs::path> filesIn(const fs::path& directory, const char* extensionRegex) {
    std::vector<ISFileManager::file_info_t> files;
    ISFileManager::GetAllFilesInDirectory(directory.string(), true, extensionRegex, files);
    std::vector<fs::path> paths;
    for (auto& f : files) {
        paths.emplace_back(f.name);
    }
    std::sort(paths.begin(), paths.end());
    return paths;
}

/** Writes .dat logs through a fresh cISLogger into its own /tmp directory, which the destructor deletes. */
struct DatLogFixture {
    fs::path directory;                  //!< log directory
    cISLogger logger;                    //!< logger writing the .dat files
    std::shared_ptr<cDeviceLog> devLog;  //!< the device's log
    std::shared_ptr<ISDevice> device;    //!< bound device, so a .dvi can be written

    /**
     * Opens the log.
     * @param tag distinguishes this test's directory
     * @param maxFileSize size at which the logger starts a new file
     * @param writeSidecarFiles value for sSaveOptions::writeSidecarFiles
     * @param sysParamsOnChangeOnly value for sSaveOptions::sysParamsOnChangeOnly
     */
    DatLogFixture(const char* tag, uint32_t maxFileSize, bool writeSidecarFiles, bool sysParamsOnChangeOnly = false) {
        char dirBuf[256];
        std::snprintf(dirBuf, sizeof(dirBuf), "/tmp/test_device_log_dat_%s_%d_%ld", tag, ::getpid(), static_cast<long>(::time(nullptr)));
        directory = dirBuf;
        ISFileManager::DeleteDirectory(directory.string());

        dev_info_t devInfo{};
        devInfo.hardwareType = IS_HARDWARE_TYPE_IMX;
        devInfo.serialNumber = DAT_TEST_SERIAL;
        device = std::make_shared<ISDevice>(devInfo);

        cISLogger::sSaveOptions opts;
        opts.logType = cISLogger::LOGTYPE_DAT;
        opts.useSubFolderTimestamp = false;
        opts.maxFileSize = maxFileSize;
        opts.writeSidecarFiles = writeSidecarFiles;
        opts.sysParamsOnChangeOnly = sysParamsOnChangeOnly;
        logger.InitSave(directory.string(), opts);
        devLog = logger.registerDevice(device);
        logger.EnableLogging(true);
    }

    /** Deletes the log directory. */
    ~DatLogFixture() { ISFileManager::DeleteDirectory(directory.string()); }

    /**
     * Logs one record.
     * @param did data set ID
     * @param data payload
     * @param size payload size in bytes
     * @param offset struct offset of the payload
     */
    void log(uint32_t did, const void* data, uint16_t size, uint16_t offset = 0) {
        p_data_hdr_t hdr{};
        hdr.id = did;
        hdr.size = size;
        hdr.offset = offset;
        logger.LogData(devLog, &hdr, static_cast<const uint8_t*>(data));
    }

    /** Logs a full DID_DEV_INFO record. @param info content to log */
    void logDevInfo(const dev_info_t& info) { log(DID_DEV_INFO, &info, sizeof(info)); }

    /** Logs a full DID_MANUFACTURING_INFO record. @param info content to log */
    void logManfInfo(const manufacturing_info_t& info) { log(DID_MANUFACTURING_INFO, &info, sizeof(info)); }

    /** Logs a full DID_SYS_PARAMS record. @param params content to log */
    void logSysParams(const sys_params_t& params) { log(DID_SYS_PARAMS, &params, sizeof(params)); }

    /** Logs a DID_SCOMP-sized filler record standing in for calibration data. */
    void logFiller() {
        static const sensor_compensation_t scomp{};
        log(DID_SCOMP, &scomp, sizeof(scomp));
    }
};

/**
 * Builds the test device's DID_DEV_INFO.
 * @param fwMinor firmware minor version, the field the tests change
 * @return the device info
 */
dev_info_t testDevInfo(uint8_t fwMinor) {
    dev_info_t info{};
    info.hardwareType = IS_HARDWARE_TYPE_IMX;
    info.serialNumber = DAT_TEST_SERIAL;
    info.firmwareVer[0] = 2;
    info.firmwareVer[1] = fwMinor;
    return info;
}

/**
 * Builds the test device's DID_MANUFACTURING_INFO.
 * @param lot lot number, the field the tests change
 * @return the manufacturing info
 */
manufacturing_info_t testManfInfo(uint16_t lot) {
    manufacturing_info_t info{};
    info.serialNumber = DAT_TEST_SERIAL;
    info.lotNumber = lot;
    info.key = 3;
    return info;
}

/**
 * Builds a DID_SYS_PARAMS record as the device sends it once a second: time and temperatures move on every record, status stays put.
 * @param second seconds since the log started, which sets the times and temperatures
 * @param hdwStatus hardware status flags
 * @param genFaultCode general fault code
 * @return the record
 */
sys_params_t testSysParams(int second, uint32_t hdwStatus = 0, uint32_t genFaultCode = 0) {
    sys_params_t params{};
    params.timeOfWeekMs = 100000u + 1000u * second;
    params.upTime = 10.0 + second;
    params.imuTemp = 25.0f + 0.01f * second;
    params.baroTemp = 26.0f + 0.01f * second;
    params.sensorTruePeriod = 0.001 + 1e-9 * second;
    params.insStatus = 0x10;
    params.hdwStatus = hdwStatus;
    params.genFaultCode = genFaultCode;
    params.navOutputPeriodMs = 100;
    return params;
}

constexpr uint32_t SATURATED_HDW_STATUS = 0x1u;  //!< a hardware status that differs from the normal (0) one

}  // namespace

TEST(DatInfoDedup, RepeatedDevInfoAndManfInfoAreWrittenOncePerFile) {
    DatLogFixture f("dedup", 5 * 1024 * 1024, true);
    for (int i = 0; i < 100; i++) {
        f.logDevInfo(testDevInfo(1));
        f.logManfInfo(testManfInfo(7));
        f.logFiller();
    }
    f.logger.CloseAllFiles();

    auto dats = filesIn(f.directory, "\\.dat$");
    ASSERT_EQ(dats.size(), 1u);
    auto counts = countDatRecords(dats[0]);
    EXPECT_EQ(counts[DID_DEV_INFO], 1);
    EXPECT_EQ(counts[DID_MANUFACTURING_INFO], 1);
    EXPECT_EQ(counts[DID_SCOMP], 100) << "other data sets must not be de-duplicated";
}

TEST(DatInfoDedup, ChangedContentIsWrittenOncePerChange) {
    DatLogFixture f("change", 5 * 1024 * 1024, true);
    for (int i = 0; i < 20; i++) {
        f.logDevInfo(testDevInfo(1));
        f.logManfInfo(testManfInfo(7));
    }
    for (int i = 0; i < 20; i++) {
        f.logDevInfo(testDevInfo(2));    // firmware changed
        f.logManfInfo(testManfInfo(8));  // lot changed
    }
    f.logDevInfo(testDevInfo(1));  // and changed back
    f.logger.CloseAllFiles();

    auto dats = filesIn(f.directory, "\\.dat$");
    ASSERT_EQ(dats.size(), 1u);
    auto counts = countDatRecords(dats[0]);
    EXPECT_EQ(counts[DID_DEV_INFO], 3);
    EXPECT_EQ(counts[DID_MANUFACTURING_INFO], 2);
}

TEST(DatInfoDedup, PartialRecordIsWrittenUntilItsBytesAreKnown) {
    DatLogFixture f("partial", 5 * 1024 * 1024, true);
    const manufacturing_info_t manf = testManfInfo(7);
    const uint16_t keyOffset = offsetof(manufacturing_info_t, key);  // the logger rejects offsets that aren't a multiple of 4

    // A partial record of bytes not yet written is new; repeating it is not.
    f.log(DID_MANUFACTURING_INFO, &manf.key, sizeof(manf.key), keyOffset);
    f.log(DID_MANUFACTURING_INFO, &manf.key, sizeof(manf.key), keyOffset);
    // The full record carries bytes the partial one did not.
    f.logManfInfo(manf);
    // Now every byte is known, so neither form is new.
    f.logManfInfo(manf);
    f.log(DID_MANUFACTURING_INFO, &manf.key, sizeof(manf.key), keyOffset);
    f.logger.CloseAllFiles();

    auto dats = filesIn(f.directory, "\\.dat$");
    ASSERT_EQ(dats.size(), 1u);
    EXPECT_EQ(countDatRecords(dats[0])[DID_MANUFACTURING_INFO], 2);
}

TEST(DatInfoDedup, EachNewFileGetsItsOwnCopy) {
    // Small files, so the log rotates several times while the info keeps being polled.
    DatLogFixture f("rotate", 64 * 1024, true);
    for (int i = 0; i < 3000; i++) {
        f.logDevInfo(testDevInfo(1));
        f.logManfInfo(testManfInfo(7));
        f.logFiller();
    }
    f.logger.CloseAllFiles();

    auto dats = filesIn(f.directory, "\\.dat$");
    ASSERT_GE(dats.size(), 3u) << "expected the log to rotate";
    for (auto& dat : dats) {
        auto counts = countDatRecords(dat);
        EXPECT_EQ(counts[DID_DEV_INFO], 1) << dat;
        EXPECT_EQ(counts[DID_MANUFACTURING_INFO], 1) << dat;
    }
}

TEST(DatSidecarFiles, WrittenByDefault) {
    DatLogFixture f("sidecar_on", 5 * 1024 * 1024, true);
    f.logDevInfo(testDevInfo(1));
    f.logFiller();
    f.logger.CloseAllFiles();

    EXPECT_EQ(filesIn(f.directory, "\\.dat$").size(), 1u);
    EXPECT_EQ(filesIn(f.directory, "\\.idx$").size(), 1u);
    EXPECT_EQ(filesIn(f.directory, "\\.dvi$").size(), 1u);
}

TEST(DatSidecarFiles, NotWrittenWhenTurnedOff) {
    DatLogFixture f("sidecar_off", 64 * 1024, false);
    for (int i = 0; i < 1000; i++) {
        f.logFiller();
    }
    f.logger.CloseAllFiles();

    EXPECT_GE(filesIn(f.directory, "\\.dat$").size(), 2u);
    EXPECT_TRUE(filesIn(f.directory, "\\.idx$").empty());
    EXPECT_TRUE(filesIn(f.directory, "\\.dvi$").empty());
    EXPECT_FALSE(f.devLog->SidecarFilesEnabled());
}

TEST(DatSysParams, StandardLogKeepsEveryRecord) {
    DatLogFixture f("sys_standard", 5 * 1024 * 1024, true);
    for (int i = 0; i < 100; i++) {
        f.logSysParams(testSysParams(i));
    }
    f.logSysParams(testSysParams(100));  // identical repeats are kept too
    f.logSysParams(testSysParams(100));
    f.logger.CloseAllFiles();

    auto dats = filesIn(f.directory, "\\.dat$");
    ASSERT_EQ(dats.size(), 1u);
    EXPECT_EQ(countDatRecords(dats[0])[DID_SYS_PARAMS], 102) << "standard logs must keep every DID_SYS_PARAMS";
    EXPECT_FALSE(f.devLog->SysParamsOnChangeOnly());
}

TEST(DatSysParams, OnChangeOnlyIgnoresTimesAndTemperatures) {
    DatLogFixture f("sys_change", 5 * 1024 * 1024, false, true);
    int second = 0;
    for (int i = 0; i < 100; i++) {
        f.logSysParams(testSysParams(second++));  // 1: first in the file; the rest differ only in times and temperatures
    }
    for (int i = 0; i < 50; i++) {
        f.logSysParams(testSysParams(second++, SATURATED_HDW_STATUS));  // 2: hdwStatus changed
    }
    for (int i = 0; i < 50; i++) {
        f.logSysParams(testSysParams(second++, SATURATED_HDW_STATUS, 7));  // 3: fault code changed
    }
    for (int i = 0; i < 50; i++) {
        f.logSysParams(testSysParams(second++));  // 4: both back to normal
    }
    f.logger.CloseAllFiles();

    auto dats = filesIn(f.directory, "\\.dat$");
    ASSERT_EQ(dats.size(), 1u);
    EXPECT_EQ(countDatRecords(dats[0])[DID_SYS_PARAMS], 4);
    EXPECT_TRUE(f.devLog->SysParamsOnChangeOnly());
}

TEST(DatSysParams, OnChangeOnlyWritesOneCopyPerFile) {
    DatLogFixture f("sys_rotate", 64 * 1024, false, true);
    for (int i = 0; i < 3000; i++) {
        f.logSysParams(testSysParams(i));
        f.logFiller();
    }
    f.logger.CloseAllFiles();

    auto dats = filesIn(f.directory, "\\.dat$");
    ASSERT_GE(dats.size(), 3u) << "expected the log to rotate";
    for (auto& dat : dats) {
        EXPECT_EQ(countDatRecords(dat)[DID_SYS_PARAMS], 1) << dat;
    }
}

TEST(DatSysParams, ReenablingOnChangeOnlyComparesAgainstTheFile) {
    // Records logged while the option is off are not tracked, so turning it back on must not compare against a record older than the file's last.
    DatLogFixture f("sys_toggle", 5 * 1024 * 1024, false, true);
    f.logSysParams(testSysParams(0));                        // A, on: first in the file
    f.devLog->SetSysParamsOnChangeOnly(false);
    f.logSysParams(testSysParams(1, SATURATED_HDW_STATUS));  // B, off: logged
    f.devLog->SetSysParamsOnChangeOnly(true);
    f.logSysParams(testSysParams(2));                        // A, on: differs from B, the file's last record
    f.logger.CloseAllFiles();

    auto dats = filesIn(f.directory, "\\.dat$");
    ASSERT_EQ(dats.size(), 1u);
    EXPECT_EQ(countDatRecords(dats[0])[DID_SYS_PARAMS], 3);
}

TEST(DatInfoDedup, OversizedRecordInvalidatesTheCache) {
    // A record larger than this SDK's struct is always logged. The record after it must not be compared against content that preceded it.
    DatLogFixture f("oversized", 5 * 1024 * 1024, true);
    f.logManfInfo(testManfInfo(7));  // key = 3

    std::vector<uint8_t> oversized(sizeof(manufacturing_info_t) + 4, 0);
    manufacturing_info_t extended = testManfInfo(7);
    extended.key = 4;
    std::memcpy(oversized.data(), &extended, sizeof(extended));
    f.log(DID_MANUFACTURING_INFO, oversized.data(), static_cast<uint16_t>(oversized.size()));

    const manufacturing_info_t restored = testManfInfo(7);  // key = 3 again
    f.log(DID_MANUFACTURING_INFO, &restored.key, sizeof(restored.key), offsetof(manufacturing_info_t, key));
    f.logger.CloseAllFiles();

    auto dats = filesIn(f.directory, "\\.dat$");
    ASSERT_EQ(dats.size(), 1u);
    EXPECT_EQ(countDatRecords(dats[0])[DID_MANUFACTURING_INFO], 3);
}

namespace {

/**
 * Checks that every .dat segment in @p directory either has no .idx or has one that indexes every record of the segment.
 * @param directory log directory
 * @param withIdx incremented for each segment that has a .idx
 * @param withoutIdx incremented for each segment that has none
 */
void expectEachIdxCompleteOrAbsent(const fs::path& directory, int& withIdx, int& withoutIdx) {
    using namespace inertial_sense::idx;
    for (auto& dat : filesIn(directory, "\\.dat$")) {
        fs::path idxPath = dat;
        idxPath.replace_extension(".idx");
        if (!fs::exists(idxPath)) {
            withoutIdx++;
            continue;
        }
        withIdx++;
        cISLogFile in(idxPath.string(), "rb");
        ASSERT_TRUE(in.isOpened()) << idxPath;
        auto hdr = readHeader(in);
        ASSERT_TRUE(hdr.has_value()) << idxPath;
        EXPECT_NE(hdr->flags & IS_LOG_IDX_HDR_FLAG_FINALIZED, 0u) << idxPath;
        uint64_t records = 0;
        for (auto& kv : countDatRecords(dat)) {
            records += kv.second;
        }
        EXPECT_EQ(hdr->total_records, records) << idxPath << " indexes only part of its segment";
    }
}

}  // namespace

TEST(DatSidecarFiles, TurningOnMidSegmentTakesEffectAtTheNextSegment) {
    DatLogFixture f("sidecar_turn_on", 64 * 1024, false);
    for (int i = 0; i < 500; i++) {
        f.logFiller();
    }
    f.devLog->EnableSidecarFiles(true);  // partway through a segment
    for (int i = 0; i < 1000; i++) {
        f.logFiller();
    }
    f.logger.CloseAllFiles();

    int withIdx = 0, withoutIdx = 0;
    expectEachIdxCompleteOrAbsent(f.directory, withIdx, withoutIdx);
    EXPECT_GT(withIdx, 0);
    EXPECT_GT(withoutIdx, 0);
}

TEST(DatSidecarFiles, TurningOffMidSegmentTakesEffectAtTheNextSegment) {
    DatLogFixture f("sidecar_turn_off", 64 * 1024, true);
    for (int i = 0; i < 500; i++) {
        f.logFiller();
    }
    f.devLog->EnableSidecarFiles(false);  // partway through a segment
    for (int i = 0; i < 1000; i++) {
        f.logFiller();
    }
    f.logger.CloseAllFiles();

    int withIdx = 0, withoutIdx = 0;
    expectEachIdxCompleteOrAbsent(f.directory, withIdx, withoutIdx);
    EXPECT_GT(withIdx, 0);
    EXPECT_GT(withoutIdx, 0);
}
