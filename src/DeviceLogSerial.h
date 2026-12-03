/**
 * @file DeviceLogSerial.h
 * @brief `LOGTYPE_DAT` log format (`.dat`): already-parsed data sets (`p_data_hdr_t` + payload
 *        pairs), framed through a `cDataChunk` staging buffer with a full chunk header.
 *
 * Unlike DeviceLogRaw (which stores the undecoded, multi-protocol byte stream), this format's
 * SaveData() takes an already-parsed data set — it pushes the `p_data_hdr_t` header and payload
 * as-is into the staging chunk, with no IS-comm protocol parsing. Its `cDataChunk` writes/reads
 * with the default `writeHeader = true` (see WriteChunkToFile()/ReadChunkFromFile()), so the
 * on-disk file is a sequence of `sChunkHeader`-prefixed chunks, each containing a run of
 * `p_data_hdr_t`/payload pairs.
 *
 * @author Inertial Sense, Inc.
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#ifndef IS_SDK__DEVICE_LOG_SERIAL_H
#define IS_SDK__DEVICE_LOG_SERIAL_H

#include <stdio.h>
#include <string>
#include <vector>

#include "DataChunk.h"
#include "DeviceLog.h"
#include "com_manager.h"


/** @brief `cDeviceLog` implementation for the already-parsed, chunk-header-framed `.dat` format; see the file-level documentation above. */
class cDeviceLogSerial : public cDeviceLog
{
public:
    cDeviceLogSerial();
    cDeviceLogSerial(device_handle_t dev);
    cDeviceLogSerial(uint16_t hdwId, uint32_t serialNo);

    /** @note Declared but not defined anywhere in the SDK; calling it will fail to link. */
    cDeviceLogSerial(port_handle_t port);

    /**
     * @brief Clear the staging chunk, record the device's serial number/port info in its header and forget any device/manufacturing info logged so far.
     * @param timestamp timestamp naming the log's files.
     * @param directory directory to write the log files into.
     * @param maxDiskSpace drive-usage limit for the log, in bytes.
     * @param maxFilesize size, in bytes, at which a new log file is started.
     */
    void InitDeviceForWriting(const std::string& timestamp, const std::string& directory, uint64_t maxDiskSpace, uint32_t maxFilesize) OVERRIDE;

    /** @brief Clear the staging chunk. */
    void InitDeviceForReading() OVERRIDE;

    /**
     * @brief Write any buffered chunk, finalize the `.idx` (if sidecar files are on) and close the current file. The next file gets its own copy of the
     *        device and manufacturing info, and of DID_SYS_PARAMS when only its changes are logged (see IsUnchangedInfoRecord()).
     * @return true.
     */
    bool CloseAllFiles() OVERRIDE;
    bool FlushToFile() OVERRIDE;

    /**
     * @brief Buffer one already-parsed data set (header + payload) into the current chunk, rotating files/chunks as needed.
     *
     * A DID_DEV_INFO or DID_MANUFACTURING_INFO record whose bytes match what this file already holds for that data set is dropped (see
     * IsUnchangedInfoRecord()), so each file carries each of them once, plus once more each time the content changes. With SetSysParamsOnChangeOnly() on,
     * DID_SYS_PARAMS is treated the same way, comparing only its status, fault and configuration fields.
     *
     * @param dataHdr header describing @p dataBuf's data ID, size, and offset.
     * @param dataBuf the data payload described by @p dataHdr.
     * @param ptype protocol type the data arrived as; forwarded to the base class for statistics.
     * @return true if the data set was buffered or dropped as an unchanged repeat (and any triggered chunk flush succeeded); false if a flush failed or the
     *         chunk couldn't hold the data.
     */
    bool SaveData(p_data_hdr_t *dataHdr, const uint8_t *dataBuf, protocol_type_t ptype = _PTYPE_INERTIAL_SENSE_DATA) OVERRIDE;

    /** @brief Read the next data set, reading the next chunk/file as needed. @return the next data set, or null if the log is exhausted. */
    p_data_buf_t *ReadData() OVERRIDE;

    void SetSerialNumber(uint32_t serialNumber) OVERRIDE;
    std::string LogFileExtention() OVERRIDE { return std::string(".dat"); }
    void Flush() OVERRIDE;

    cDataChunk m_chunk;     //!< staging buffer for not-yet-flushed header/payload pairs; written/read with a full chunk header (see the file-level documentation)

protected:
    /** @brief The `.dat` chunk framing is internal to this format, but the `.dvi` sidecar is its own self-contained raw-ISB-encoded file (like `.idx`), so it's meaningful here too. */
    bool WantsDeviceInfoSidecar() const OVERRIDE { return true; }

private:
    /**
     * @brief Pop the next header/payload pair off the front of `m_chunk`.
     * @return a pointer into the chunk's buffer, valid until the next chunk mutation; null if the chunk is empty.
     */
    p_data_buf_t *ReadDataFromChunk();

    /** @brief Read the next chunk-header-framed chunk from the file into `m_chunk`, opening the next file if the current one is exhausted. @return true if a chunk was read; false if no more data/files are available. */
    bool ReadChunkFromFile();

    /** @brief Write `m_chunk`'s buffered data to the current file with a full chunk header (opening a new file first if needed), then clear the chunk. @return true on success; false if there's nothing to write or the file couldn't be opened/written. */
    bool WriteChunkToFile();

    /** @brief The bytes of one data set already written to the current file, used to drop repeats that carry nothing new. */
    struct LoggedInfo {
        std::vector<uint8_t> data;   //!< struct image of the content written so far, sized to the data set's struct
        std::vector<bool> known;     //!< true for each byte of `data` that a record written to the current file has set
        std::vector<bool> compared;  //!< true for each byte whose change makes a record worth logging (all bytes except DID_SYS_PARAMS times and temperatures)
        bool loggedInFile = false;   //!< true once a record of this data set has been written to the current file
    };

    /**
     * @brief Check whether a DID_DEV_INFO, DID_MANUFACTURING_INFO or (with SetSysParamsOnChangeOnly() on) DID_SYS_PARAMS record repeats content already
     *        written to the current file, and if not, note its content as written.
     *
     * A record is a repeat when the current file already holds a record of that data set and every compared byte the record carries has already been
     * written to this file with the same value. For DID_SYS_PARAMS the times (timeOfWeekMs, upTime, sensorTruePeriod) and temperatures (imuTemp,
     * baroTemp, mcuTemp) are not compared, since they change with every record. Any other record of these data sets, and every record of other data
     * sets, is to be logged.
     *
     * @param dataHdr header describing @p dataBuf's data ID, size, and offset.
     * @param dataBuf the data payload described by @p dataHdr.
     * @return true if the record is an unchanged repeat and should be dropped; false if it should be logged.
     */
    bool IsUnchangedInfoRecord(const p_data_hdr_t* dataHdr, const uint8_t* dataBuf);

    /** @brief Forget the DID_DEV_INFO/DID_MANUFACTURING_INFO/DID_SYS_PARAMS content written so far, so the next file gets its own copy of each. */
    void ResetLoggedInfo();

    LoggedInfo m_loggedDevInfo;    //!< DID_DEV_INFO content written to the current file
    LoggedInfo m_loggedManfInfo;   //!< DID_MANUFACTURING_INFO content written to the current file
    LoggedInfo m_loggedSysParams;  //!< DID_SYS_PARAMS content written to the current file, used only when SysParamsOnChangeOnly()
};

#endif // IS_SDK__DEVICE_LOG_SERIAL_H
