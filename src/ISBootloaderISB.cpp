/**
 * @file ISBootloaderISB.cpp
 * @brief Inertial Sense routines for updating application images using the ISB (Inertial Sense Bootloader)
 *        protocol
 *
 * Implements the legacy ISB bootloader session: handshake and version query, navigation up to the application or
 * down to the ROM bootloader (SAM-BA/DFU), and the page-oriented erase, write and verify of an Intel-HEX image
 * over a serial port. It cooperates with the thread driver, which sequences these steps across devices.
 *
 * @author Dave Cutting
 * @copyright Copyright (c) 2014-2026 Inertial Sense, Inc. All rights reserved. See the MIT
 *            license text below.
 */

/*
MIT LICENSE

Copyright (c) 2014-2026 Inertial Sense, Inc. - http://inertialsense.com

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files(the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions :

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

#ifndef IS_LOG_LEVEL
#define IS_LOG_LEVEL IS_LOG_LEVEL_MORE_DEBUG
#endif
#ifndef IS_ENALBED_FACILITIES
#define IS_ENABLED_FACILITIES  (IS_LOG_FWUPDATE)
#endif

#include "ISBootloaderISB.h"
#include "ISDevice.h"
#include "ISUtilities.h"
#include "intel_hex_utils.h"

#include <algorithm>

using namespace std;
using namespace ISBootloader;

std::vector<uint32_t> cISBootloaderISB::serial_list;
std::vector<uint32_t> cISBootloaderISB::rst_serial_list;
std::mutex cISBootloaderISB::serial_list_mutex;
std::mutex cISBootloaderISB::rst_serial_list_mutex;
std::atomic<uint32_t> cISBootloaderISB::m_romBootRequests{0};

/** uINS bootloader baud rate */
//#define IS_BAUD_RATE_BOOTLOADER      921600  -+
// #define BOOTLOADER_RETRIES          100      |-  Remove these by 2/1/2026
// #define BOOTLOADER_RESPONSE_DELAY   10       |
// #define BOOTLOADER_REFRESH_DELAY    500     -+

/** Total wall-clock budget for obtaining a bootloader version response, including any re-syncs.
 *  Measured against current_timeMs() rather than inferred from a retry count multiplied by the read
 *  timeout: that inference is only correct while every read consumes its full timeout, and silently
 *  collapses into "give up immediately" for any port that can return early.
 *
 *  Generous because this is a DEDICATED probe, so it can afford both the long read a relayed port needs
 *  and several full autobaud bursts. queryIsblVersionFrame() scales its schedule to the budget it is
 *  given; the burst length, per-read timeout and attempt cap live with it in ISDevice.h. */
#define ISB_VERSION_BUDGET_MS       3000

#define MAX_VERIFY_CHUNK_SIZE       1024
#define BOOTLOADER_TIMEOUT_DEFAULT  3000
#define MAX_SEND_COUNT              510

// logical page size, offsets for pages are 0x0000 to 0xFFFF - flash page size on devices will vary and is not relevant to the bootloader client
#define FLASH_PAGE_SIZE 65536

is_operation_result cISBootloaderISB::match_test(void* param)
{
    const char* serial_name = (const char*)param;

    if (strnlen(serial_name, 100) != 0 && strncmp(serial_name, portName(m_port), 100) == 0)
    {
        return IS_OP_OK;
    }

    return IS_OP_ERROR;
}

/**
 * Probes the bootloader for its version response, re-synchronizing it only when a probe goes
 * unanswered.
 *
 * The version response is the ONLY reliable evidence that the bootloader is synchronized. The 'U'
 * autobaud handshake is echoed once per sync, so a bootloader synchronized earlier -- by a previous probe,
 * an earlier update phase, or an entirely earlier process -- answers commands while echoing nothing at all.
 * The handshake is therefore unusable as a precondition and misleading as a status.
 *
 * So: ask for the version; if it answers, we are synchronized and done. If it does not, send the handshake
 * burst as a recovery action -- ignoring its result, since an already-synchronized bootloader cannot
 * acknowledge it -- and ask again until the budget expires.
 *
 * @param budgetMs total wall-clock budget across all attempts
 * @param attemptsOut if non-null, filled with the number of query attempts made
 * @return true if a valid version response was decoded, in which case m_isb_major, m_isb_minor and
 *         m_isb_props.rom_available are populated, plus m_isb_props.processor, m_isb_props.is_evb and
 *         m_sn for version 6 and later
 */
bool cISBootloaderISB::query_isb_version(uint32_t budgetMs, isb_probe_detail_t* detail)
{
    // The negotiation lives in ISDevice::queryIsblVersionFrame() so both update paths share one
    // implementation. It is port-based precisely so this class, which only ever holds a port_handle_t,
    // can use it. Only the PARSE differs: rom_available and is_evb select which image signatures this
    // bootloader accepts, and neither has a place in dev_info_t, so the frame is returned raw.
    uint8_t frame[14];
    ISDevice::isbl_probe_t probe;
    if (!ISDevice::queryIsblVersionFrame(m_port, frame, budgetMs, &probe)) {
        if (detail) {
            detail->attempts = probe.attempts;
            detail->handshakes = probe.handshakes;
            detail->handshakeAcked = probe.handshakeAcked;
        }
        // Distinguish "never had a usable port" from "asked and got no answer" -- otherwise both look
        // like a probe that simply chose not to try.
        if (!probe.portOpened) {
            log_warn(IS_LOG_FWUPDATE, "[%s] no ISbl version response: the port never opened, so nothing was sent "
                                      "(async transport still connecting, or the port is gone).", portName(m_port));
        } else {
            log_warn(IS_LOG_FWUPDATE, "[%s] no ISbl version response: %d attempts, %d handshake%s (%s)",
                     portName(m_port), probe.attempts, probe.handshakes,
                     (probe.handshakes == 1) ? "" : "s",
                     probe.handshakeAcked ? "acknowledged" : "none acknowledged");
        }
        return false;
    }

    if (detail) {
        detail->attempts = probe.attempts;
        detail->handshakes = probe.handshakes;
        detail->handshakeAcked = probe.handshakeAcked;
    }

    m_isb_major = frame[2];
    m_isb_minor = (char)frame[3];
    m_isb_props.rom_available = frame[4];

    // A v6+ frame carries the processor type, EVB flag and serial number in its ".\r\n"-terminated tail;
    // a pre-v6 reply carries none of them. queryIsblVersionFrame() accepts either, so check before
    // reading those bytes, and do not leave a stale serial number behind for the pre-v6 case.
    if ((frame[11] == '.') && (frame[12] == '\r') && (frame[13] == '\n')) {
        m_isb_props.processor = (ISBootloader::eProcessorType)frame[5];
        m_isb_props.is_evb = frame[6];
        memcpy(&m_sn, &frame[7], sizeof(uint32_t));
    } else {
        m_sn = 0;
    }

    return true;
}

eImageSignature cISBootloaderISB::check_is_compatible()
{
    log_more_debug(IS_LOG_FWUPDATE, "ISBootloaderISB::check_is_compatible()");

    m_isb_props.is_evb = false;
    m_sn = 0;

    isb_probe_detail_t probe;
    if (!query_isb_version(ISB_VERSION_BUDGET_MS, &probe))
        return IS_IMAGE_SIGN_NONE;

    // One line, stating what was learned and -- when a re-sync was needed to learn it -- that a
    // handshake was attempted and whether the bootloader acknowledged it. Both outcomes are worth
    // saying: an unacknowledged burst that is nonetheless followed by a version response is the
    // normal signature of a bootloader that was already synchronized, whereas an acknowledged one
    // means it had genuinely lost sync and has just regained it. The old wording reported neither --
    // it said "no handshake" on every device and every version, as though that were a fault.
    if (probe.handshakes == 0)
    {
        logStatus(IS_LOG_LEVEL_MORE_INFO, "(ISB) bootloader v%d%c", m_isb_major, m_isb_minor);
    }
    else
    {
        char unanswered[48] = { 0 };
        if (probe.attempts > 2)
            SNPRINTF(unanswered, sizeof(unanswered), ", %d unanswered queries", probe.attempts - 1);

        logStatus(IS_LOG_LEVEL_MORE_INFO, "(ISB) bootloader v%d%c, re-synced after %s handshake%s",
                  m_isb_major, m_isb_minor,
                  probe.handshakeAcked ? "successful" : "unacknowledged", unanswered);
    }

    uint32_t valid_signatures = IS_IMAGE_SIGN_IMX_5p0;  // Assume IMX-5

    if (m_isb_major >= 6)
    {   // v6 and up has EVB detection built-in
        if (m_isb_props.processor == ISBootloader::IS_PROCESSOR_SAMx70)
        {
            valid_signatures |= m_isb_props.is_evb ? IS_IMAGE_SIGN_EVB_2_24K : IS_IMAGE_SIGN_UINS_3_24K;
            if (m_isb_props.rom_available) valid_signatures |= IS_IMAGE_SIGN_ISB_SAMx70_16K | IS_IMAGE_SIGN_ISB_SAMx70_24K;
        }
        else if (m_isb_props.processor == ISBootloader::IS_PROCESSOR_STM32L4)
        {
            valid_signatures |= IS_IMAGE_SIGN_IMX_5p0;
            if (m_isb_props.rom_available) valid_signatures |= IS_IMAGE_SIGN_ISB_STM32L4;
        }
    }
    else
    {
        valid_signatures |= IS_IMAGE_SIGN_EVB_2_16K | IS_IMAGE_SIGN_UINS_3_16K;
        if (m_isb_props.rom_available) valid_signatures |= IS_IMAGE_SIGN_ISB_SAMx70_16K | IS_IMAGE_SIGN_ISB_SAMx70_24K;
    }

    if (valid_signatures == 0)
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Device has no valid ISB signature.");
        // TODO?? m_info_callback(this, IS_LOG_LEVEL_ERROR, "    | (ISB Error) (%s) check_is_compatible no valid signature.", ((serial_port_t*)m_port)->portName);
    } else {
        logStatus(IS_LOG_LEVEL_DEBUG, "(ISB) Device is ISB compatible.");
    }

    return (eImageSignature)valid_signatures;
}

is_operation_result cISBootloaderISB::reboot_up()
{
    log_more_debug(IS_LOG_FWUPDATE, "ISBootloaderISB::reboot_up()");
    m_info_callback(this, IS_LOG_LEVEL_INFO, "(ISB) %s (SN%u): Rebooting to APP mode...", portName(m_port), m_sn);

    // send the "reboot to program mode" command and the device should start in program mode
    if (portWrite(m_port, (unsigned char*)":020000040300F7", 15) == 15) {
        for (int i = 0; i < 3; i++)
            portWrite(m_port, (unsigned char*)"\r\n", 2);
    }
    portFlush(m_port);
    SLEEP_MS(100);
    portClose(m_port);
    return IS_OP_OK;
}

/**
 * Sends the unit down to the ROM bootloader (SAM-BA/DFU) when its bootloader is older than the supplied one.
 *
 * Unless force is set the command is sent only when the file's bootloader version is newer than the device's. The
 * ROM-entry command is counted so the update sequence knows to wait for a DFU device to appear.
 * @param major the major version of the bootloader image to be installed
 * @param minor the minor version letter of the bootloader image to be installed
 * @param force if true, send the command regardless of the versions
 * @return IS_OP_OK if the command was sent or no update is needed, IS_OP_ERROR if no version was supplied
 */
is_operation_result cISBootloaderISB::reboot_down(uint8_t major, char minor, bool force)
{
    log_more_debug(IS_LOG_FWUPDATE, "ISBootloaderISB::reboot_down()");

    char message[100] = {0};
    int n = SNPRINTF(message, 100, "(ISB) Bootloader version: file %c%c, device %c%c. ", major + '0', (minor ? minor : '0'), m_isb_major + '0', m_isb_minor);

    if (!force)
    {   
        if (major == 0 || minor == 0)
        {
            return IS_OP_ERROR;
        }

        if (major < m_isb_major ||
          (major == m_isb_major && minor <= m_isb_minor))
        {
            SNPRINTF(message+n, sizeof(message)-n, "No update.");
            m_info_callback(this, IS_LOG_LEVEL_INFO, message);
            return IS_OP_OK;
        }
    }

    SNPRINTF(message+n, sizeof(message)-n, "Update needed...");
    m_info_callback(this, IS_LOG_LEVEL_INFO, message);
    m_info_callback(this, IS_LOG_LEVEL_INFO, "(ISB) Rebooting to ROM-bootloader mode...");

    // USE WITH CAUTION! This will put in bootloader ROM mode allowing a new bootloader to be put on
    // In some cases, the device may become unrecoverable because of interference on its ports.

    // restart bootloader assist command
    if (portWrite(m_port, (unsigned char*)":020000040700F3", 15) == 15)
        m_romBootRequests++;
    SLEEP_MS(500);

    return IS_OP_OK;
}

/**
 * Reports how many ROM-bootloader entry commands have been sent since resetRomBootRequests().
 *
 * The update sequence uses this to tell a unit that is expected to re-enumerate as a ROM DFU device
 * from one that is not, since the ROM bootloader can take far longer to appear than a serial port.
 *
 * @return the number of entry commands sent by reboot_down() since the last reset of the count
 */
uint32_t cISBootloaderISB::romBootRequests()
{
    return m_romBootRequests;
}

/**
 * Clears the count of ROM-bootloader entry commands; called at the start of each update sequence.
 */
void cISBootloaderISB::resetRomBootRequests()
{
    m_romBootRequests = 0;
}

is_operation_result cISBootloaderISB::reboot_force()
{
    log_more_debug(IS_LOG_FWUPDATE, "ISBootloaderISB::reboot_force()");

    // restart bootloader command
    if (portWrite(m_port, (unsigned char*)":020000040500F5", 15) != 15)
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error in reboot force");
        return IS_OP_ERROR;
    }

    portClose(m_port);
    return IS_OP_OK;
}

is_operation_result cISBootloaderISB::reboot()
{
    log_more_debug(IS_LOG_FWUPDATE, "ISBootloaderISB::reboot()");

    rst_serial_list_mutex.lock();
    if (find(rst_serial_list.begin(), rst_serial_list.end(), m_sn) != rst_serial_list.end())
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Could not find serial port");
        rst_serial_list_mutex.unlock();
        return IS_OP_ERROR;
    }

    logStatus(IS_LOG_LEVEL_INFO, "(ISB) Resetting before App update...");

    // restart bootloader command
    if (reboot_force() == IS_OP_OK)
    {
        portClose(m_port);
        rst_serial_list.push_back(m_sn);
        rst_serial_list_mutex.unlock();

        return IS_OP_OK;
    }

    portClose(m_port);
    rst_serial_list_mutex.unlock();
    return IS_OP_CLOSED;
}

uint32_t cISBootloaderISB::get_device_info()
{
    log_more_debug(IS_LOG_FWUPDATE, "ISBootloaderISB::get_device_info()");

    // Same probe as check_is_compatible(): version first, handshake only as recovery. This call is a
    // repeat of that exact exchange on the same object (update_device() calls check_is_compatible()
    // and then this), so it deliberately emits NO status line of its own -- the version was already
    // reported. Two identical "bootloader vX" lines under one worker was that duplication showing.
    if (!query_isb_version(ISB_VERSION_BUDGET_MS, NULL))
    {   // Bad read
        m_isb_major = 0;
        m_isb_minor = 0;
        m_isb_props.rom_available = 1;
        m_isb_props.processor = ISBootloader::IS_PROCESSOR_SAMx70;
        m_isb_props.is_evb = false;
        m_sn = 0;

        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) get_device_info bad read.");
        return 0;
    }

    if (m_isb_major == 1)
    {   // version 1
        m_isb_props.app_offset = 8192;
    }
    else if (m_isb_major >= 2 && m_isb_major <= 5)
    {   // version 2, 3 (which sent v2), 4, 5
        m_isb_props.app_offset = 16384;
    }
    else if (m_isb_major >= 6)
    {   // version 6
        m_isb_props.app_offset = 24576;
    }
    else
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) (%s) (ISB) get_device_info invalid m_isb_major: %d", ((serial_port_t*)m_port)->portName, m_isb_major);
        return 0;
    }

#if PLATFORM_IS_WINDOWS
    // EvalTool and multiple bootloads under Windows 10 have issues with dropped data if verify runs too fast
    m_isb_props.verify_size = 125;
#else
    m_isb_props.verify_size = MAX_VERIFY_CHUNK_SIZE;
#endif

    return IS_OP_OK;
}

int cISBootloaderISB::checksum(int checkSum, uint8_t* ptr, int start, int end, int checkSumPosition, int finalCheckSum)
{
    uint8_t c1, c2;
    uint8_t* currentPtr = (uint8_t*)(ptr + start);
    uint8_t* endPtr = (uint8_t*)(ptr + end - 1);
    uint8_t b;

    while (currentPtr < endPtr)
    {
        c1 = *(currentPtr++) | 0x20;
        c1 = (c1 <= '9' ? c1 + 0xD0 : c1 + 0xA9);
        c2 = *(currentPtr++) | 0x20;
        c2 = (c2 <= '9' ? c2 + 0xD0 : c2 + 0xA9);
        b = (c1 << 4) | c2;
        checkSum += b;
    }

    if (finalCheckSum) checkSum = (uint8_t)(~checkSum + 1);
    if (checkSumPosition != 0) SNPRINTF((char*)(ptr + checkSumPosition), 3, "%.2X", checkSum);

    return checkSum;
}

is_operation_result cISBootloaderISB::erase_flash()
{
    // give the device 60 seconds to erase flash before giving up
    unsigned char selectFlash[24];

    // Write location to erase at
    memcpy(selectFlash, ":03000006030000F4CC\0\0\0\0\0", 24);
    checksum(0, selectFlash, 1, 17, 17, 1);
    if (portWriteAndWaitForTimeout(m_port, selectFlash, 19, (unsigned char*)".\r\n", 3, BOOTLOADER_TIMEOUT_DEFAULT) == 0) return IS_OP_ERROR;

    // Erase
    memcpy(selectFlash, ":0200000400FFFBCC\0", 18);
    checksum(0, selectFlash, 1, 15, 15, 1);
    portWrite(m_port, selectFlash, 17);
    
    // Check for response and allow quit (up to 60 seconds)
    uint8_t buf[128];
    uint8_t *bufPtr = buf, *bufScan = buf;
    int count = 0;
    for (size_t i = 0; i < 600; i++)
    {   
        count += portReadTimeout(m_port, bufPtr, 3, 100);
        bufPtr = buf + count;

        float factor = powf(static_cast<float>(i) / 600.f, 3);
        if (m_update_callback(std::make_any<cISBootloaderBase*>(this), factor, "Erasing Flash", 0, 0) != IS_OP_OK)
        {
            return IS_OP_CANCELLED;
        }
        while (count >= 3)
        {
            bufScan = (uint8_t*)memchr(buf, '.', count);
            if (bufScan) {
                if (memcmp(bufScan, ".\r\n", 3) == 0)
                    return IS_OP_OK;
                long mvCnt = static_cast<long>(bufScan - buf);
                if (mvCnt > 0) {
                    memmove(buf, bufScan, sizeof(buf) - mvCnt);
                    count -= mvCnt;
                    bufPtr = buf + count;
                }
            } else {
                count = 0;
                bufPtr = buf;
            }
        }
    } 

    // logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Unexpected response from device while erasing flash");
    return IS_OP_ERROR;
}

is_operation_result cISBootloaderISB::select_page(int page)
{
    // Atmel select page command (0x06) is 4 bytes and the data is always 0301xxxx where xxxx is a 16 bit page number in hex
    unsigned char changePage[24];
    
    // Change page
    SNPRINTF((char*)changePage, 24, ":040000060301%.4XCC", page);
    checksum(0, changePage, 1, 17, 17, 1);
    if (portWriteAndWaitForTimeout(m_port, changePage, 19, (unsigned char*)".\r\n", 3, BOOTLOADER_TIMEOUT_DEFAULT) == 0)
    {
        if (page == 7) 
        {   // IMX-5 bootloader prior to v6i does not support writing to 8th page of flash memory
            status_update("(ISB) PAGE SELECTION FAILED: " IMX5_BOOTLOADER_INCOMPATIBLE_MSG "\n", IS_LOG_LEVEL_ERROR);
        }
        else
        {
            status_update("(ISB) Failed to select page", IS_LOG_LEVEL_ERROR);
        }
        return IS_OP_ERROR;
    }

    return IS_OP_OK;
}

is_operation_result cISBootloaderISB::begin_program_for_current_page(int startOffset, int endOffset)
{
    // Atmel begin program command is 0x01, different from standard intel hex where command 0x01 is end of file
    // After the 0x01 is a 00 which means begin writing program
    // The begin program command uses the current page and specifies two 16 bit addresses that specify where in the current page
    //  the program code will be written
    unsigned char programPage[24];
    
    // Select offset
    SNPRINTF((char*)programPage, 24, ":0500000100%.4X%.4XCC", startOffset, endOffset);
    checksum(0, programPage, 1, 19, 19, 1);
    if (portWriteAndWaitForTimeout(m_port, programPage, 21, (unsigned char*)".\r\n", 3, BOOTLOADER_TIMEOUT_DEFAULT) == 0)
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Failed to start programming page");
        return IS_OP_ERROR;
    }

    return IS_OP_OK;
}

int cISBootloaderISB::is_isb_read_line(FILE* file, char line[1024])
{
    char c;
    char* currentPtr = line;
    char* endPtr = currentPtr + 1023;

    while (currentPtr != endPtr)
    {
        // read one char
        c = (char)fgetc(file);
        if (c == '\r') continue;                        // eat '\r' chars
        else if (c == '\n' || c == (char)EOF) break;    // newline char, we have a line
        *currentPtr++ = c;
    }

    *currentPtr = '\0';

    // TODO: Figure out why ARM64 bootloader hits this...
    if (currentPtr - line == 1023)
    {
        return 0;
    }
    return (int)(currentPtr - line);
}

is_operation_result cISBootloaderISB::upload_hex_page(unsigned char* hexData, int byteCount, int* currentOffset, int* totalBytes, int* verifyCheckSum)
{
    if (byteCount == 0)
    {
        return IS_OP_OK;
    }

    // create a program request with just the hex characters that will fit on this page
    unsigned char programLine[12];
    SNPRINTF((char*)programLine, 12, ":%.2X%.4X00", byteCount, *currentOffset);
    if (portWrite(m_port, programLine, 9) != 9)
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Failed to write start page");
        return IS_OP_ERROR;
    }

    // add the previously written chars to the checksum
    int checkSum = checksum(0, programLine, 1, 9, 0, 0);

    // write all of the hex chars
    int charsForThisPage = byteCount * 2;
    if (portWrite(m_port, hexData, charsForThisPage) != charsForThisPage)
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Failed to write data to device");
        return IS_OP_ERROR;
    }

    int newVerifyChecksum = *verifyCheckSum;

    // calculate verification checksum for this data
    for (int i = 0; i < charsForThisPage; i++)
    {
        newVerifyChecksum = ((newVerifyChecksum << 5) + newVerifyChecksum) + hexData[i];
    }

    checkSum = checksum(checkSum, hexData, 0, charsForThisPage, 0, 1);
    unsigned char checkSumHex[3];
    SNPRINTF((char*)checkSumHex, 3, "%.2X", checkSum);

    // For some reason, the checksum doesn't always make it through to the IMX-5. Re-send until we get a response or timeout.
    // Update 8/25/22: Increasing the portReadTimeout from 10 to 100 seems to have fixed this. Still needs to be proven.
    for (int i = 0; i < 10; i++)
    {
        if (portWrite(m_port, checkSumHex, 2) != 2)
        {
            logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Failed to write checksum to device");
            return IS_OP_ERROR;
        }

        unsigned char buf[5] = { 0 };
        int count = portReadTimeout(m_port, buf, 3, 1000);

        if (count == 3 && memcmp(buf, ".\r\n", 3) == 0)
        {
            break;
        }

        if (i == 9)
        {
            return IS_OP_ERROR;
        }
    }

    *totalBytes += byteCount;
    *currentOffset += byteCount;
    *verifyCheckSum = newVerifyChecksum;

    return IS_OP_OK;
}

is_operation_result cISBootloaderISB::upload_hex(unsigned char* hexData, int charCount, int* currentOffset, int* currentPage, int* totalBytes, int* verifyCheckSum)
{
    (void)currentPage;

    if (charCount > MAX_SEND_COUNT)
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Unexpected char count");
        return IS_OP_ERROR;
    }
    else if (charCount == 0)
    {
        return IS_OP_OK;
    }

    int byteCount = charCount / 2;

    // check if we will overrun the current page
    if (*currentOffset + byteCount > FLASH_PAGE_SIZE)
    {
        int pageByteCount = FLASH_PAGE_SIZE - *currentOffset;
         
        if (upload_hex_page(hexData, pageByteCount, currentOffset, totalBytes, verifyCheckSum) != IS_OP_OK)
        {
            logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Upload hex page error");
            return IS_OP_ERROR;
        }

        hexData += (pageByteCount * 2);
        charCount -= (pageByteCount * 2);
    }

    if (charCount != 0 && upload_hex_page(hexData, charCount / 2, currentOffset, totalBytes, verifyCheckSum) != IS_OP_OK)
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Upload hex page error");
        return IS_OP_ERROR;
    }

    return IS_OP_OK;
}

is_operation_result cISBootloaderISB::fill_current_page(int* currentPage, int* currentOffset, int* totalBytes, int* verifyCheckSum)
{
    (void)currentPage;

    if (*currentPage >= 7)
    {
        int i = 0;
        i++;
    }

    if (*currentOffset < FLASH_PAGE_SIZE)
    {
        unsigned char hexData[256];
        memset(hexData, 'F', 256);

        while (*currentOffset < FLASH_PAGE_SIZE)
        {
            if (*currentPage == 7 && *currentOffset >= 36480)
            {   // The last (8th) page of flash memory on the IMX-5 (STM32L4) is restricted to 36480 bytes.  We should NOT fill beyond this point on the 8th page.
                break;
            }

            int byteCount = (FLASH_PAGE_SIZE - *currentOffset) * 2;
            if (byteCount > 256)
            {
                byteCount = 256;
            }
            memset(hexData, 'F', byteCount);

            if (upload_hex_page(hexData, byteCount / 2, currentOffset, totalBytes, verifyCheckSum) != IS_OP_OK)
            {
                logStatus(IS_LOG_LEVEL_DEBUG, "(ISB) Failed to fill page with bytes");
                return IS_OP_OK; // FIXME - this should actually be an error
            }
        }
    }

    return IS_OP_OK;
}

is_operation_result cISBootloaderISB::download_data(int startOffset, int endOffset)
{
    // Atmel download data command is 0x03, different from standard intel hex where command 0x03 is start segment address
    unsigned char programLine[25];
    int n;
    n = SNPRINTF((char*)programLine, 24, ":0500000300%.4X%.4XCC", startOffset, endOffset);
    programLine[n] = 0;
    checksum(0, programLine, 1, 19, 19, 1);
    if (portWrite(m_port, programLine, 21) != 21)
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Failed to attempt download");
        return IS_OP_ERROR;
    }

    return IS_OP_OK;
}

is_operation_result cISBootloaderISB::verify_image(std::string filename)
{
    int verifyChunkSize = m_isb_props.verify_size;
    int chunkSize = _MIN(FLASH_PAGE_SIZE, verifyChunkSize);
    int realCheckSum = 5381;
    int totalCharCount = m_isb_props.app_offset * 2;
    int grandTotalCharCount = (m_currentPage + 1) * FLASH_PAGE_SIZE * 2; // char count
    int i, pageOffset, readCount, actualPageOffset, pageChars, chunkIndex, lines;
    int verifyByte = -1;
    unsigned char chunkBuffer[(MAX_VERIFY_CHUNK_SIZE * 2) + 64]; // extra space for overhead
    unsigned char c=0;
    FILE* verifyFile = 0;

    m_verify_progress = 0.0f;

#ifdef _MSC_VER
    fopen_s(&verifyFile, filename.c_str(), "wb");
#else
    verifyFile = fopen(filename.c_str(), "wb");
#endif

    for (i = 0; i <= m_currentPage; i++)
    {
        if (select_page(i) != IS_OP_OK)
        {
            logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Failure issuing select page command for verify");
            return IS_OP_ERROR;
        }
        pageOffset = (i == 0 ? m_isb_props.app_offset : 0);
        while (pageOffset < FLASH_PAGE_SIZE)
        {
            readCount = _MIN(chunkSize, FLASH_PAGE_SIZE - pageOffset);

            // range is inclusive on the uINS, so subtract one
            if (download_data(pageOffset, pageOffset + readCount - 1) != IS_OP_OK)
            {
                logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Failure issuing download data command");
                return IS_OP_ERROR;
            }

            // each line has 7 overhead bytes, plus two bytes (hex) for each byte on the page and max 255 bytes per line
            lines = (int)ceilf((float)readCount / 255.0f);
            readCount = portReadTimeout(m_port, chunkBuffer, (7 * lines) + (readCount * 2), BOOTLOADER_TIMEOUT_DEFAULT);
            chunkIndex = 0;

            while (chunkIndex < readCount)
            {
                if (chunkIndex > readCount - 5)
                {
                    logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Unexpected start line during verify (1)");
                    return IS_OP_ERROR;
                }
                // skip the first 5 chars, they are simply ####=
                if (chunkBuffer[chunkIndex] == 'X')
                {
                    logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Invalid checksum during verify");
                    return IS_OP_ERROR;
                }
                else if (chunkBuffer[chunkIndex += 4] != '=')
                {
                    logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Unexpected start line during verify (2)");
                    return IS_OP_ERROR;
                }
                chunkBuffer[chunkIndex] = '\0';
                actualPageOffset = strtol((char*)(chunkBuffer + chunkIndex - 4), 0, 16);
                if (actualPageOffset != pageOffset)
                {
                    logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Unexpected offset during verify");
                    return IS_OP_ERROR;
                }
                pageChars = 0;
                chunkIndex++;
                while (chunkIndex < readCount)
                {
                    c = chunkBuffer[chunkIndex++];
                    if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'))
                    {
                        pageChars++;
                        totalCharCount++;
                        realCheckSum = ((realCheckSum << 5) + realCheckSum) + c;

                        if (verifyFile != 0)
                        {
                            if (verifyByte == -1)
                            {
                                verifyByte = ((c >= '0' && c <= '9') ? c - '0' : c - 'A' + 10) << 4;
                            }
                            else
                            {
                                verifyByte |= (c >= '0' && c <= '9') ? c - '0' : c - 'A' + 10;
                                fputc(verifyByte, verifyFile);
                                verifyByte = -1;
                            }
                        }
                    }
                    else if (c == '\r')
                    {
                        continue;
                    }
                    else if (c == '\n')
                    {
                        break;
                    }
                    else
                    {
                        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Unexpected hex data during verify");
                        return IS_OP_ERROR;
                    }
                }

                if (c != '\n')
                {
                    logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Unexpected end of line char during verify");
                    return IS_OP_ERROR;
                }

                // increment page offset
                pageOffset += (pageChars / 2);

                if (m_verify_callback != 0)
                {
                    m_verify_progress = (float)totalCharCount / (float)grandTotalCharCount;
                    if (m_verify_callback(this, m_verify_progress, "Verifying Flash", 0, 0) != IS_OP_OK)
                    {
                        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Firmware validate cancelled");
                        return IS_OP_CANCELLED;
                    }
                }
            }
        }
    }

    if (verifyFile != 0)
    {
        fclose(verifyFile);
    }

    if (realCheckSum != m_verifyCheckSum)
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Checksum mismatch during verify");
        return IS_OP_ERROR;
    }

    return IS_OP_OK;
}

#define HEX_BUFFER_SIZE 1024

is_operation_result cISBootloaderISB::process_hex_file(FILE* file)
{
    int currentPage = -1;
    int currentOffset = m_isb_props.app_offset;
    int lastSubOffset = currentOffset;
    int subOffset;
    int totalBytes = m_isb_props.app_offset;

    int verifyCheckSum = 5381;
    int lineLength;
    m_update_progress = 0.0f;
    char line[HEX_BUFFER_SIZE];
    unsigned char output[HEX_BUFFER_SIZE * 2]; // big enough to store an entire extra line of buffer if needed
    unsigned char* outputPtr = output;
    const unsigned char* outputPtrEnd = output + (HEX_BUFFER_SIZE * 2);
    int outputSize;
    //int page = 0;
    int pad;
    int fileSize;
    unsigned char tmp[5];
    int i;

    fseek(file, 0, SEEK_END);
    fileSize = ftell(file);
    fseek(file, 0, SEEK_SET);

    while ((lineLength = is_isb_read_line(file, line)) != 0)
    {
        if (lineLength > 12 && line[7] == '0' && line[8] == '0')
        {
            if (lineLength > HEX_BUFFER_SIZE * 4)
            {
                printf("\n");
                logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: hex file line length too long");
                return IS_OP_ERROR;
            }

            // we need to know the offset that this line was supposed to be stored at so we can check if offsets are skipped
            memcpy(tmp, line + 3, 4);
            tmp[4] = '\0';
            subOffset = strtol((char*)tmp, 0, 16);

            // check if we skipped an offset, the intel hex file format can do this, in which case we need to make sure
            // that the bytes that were skipped get set to something
            if (subOffset > lastSubOffset)
            {
                // pad with FF bytes, this is an internal implementation detail to how the device stores unused memory
                pad = (subOffset - lastSubOffset);
                if (outputPtr + pad >= outputPtrEnd)
                {
                    printf("\n");
                    logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: FF padding overflowed buffer");
                    return IS_OP_ERROR;
                }

                while (pad-- != 0)
                {
                    *outputPtr++ = 'F';
                    *outputPtr++ = 'F';
                }
            }

            // skip the first 9 chars which are not data, then take everything else minus the last two chars which are a checksum
            // check for overflow
            pad = lineLength - 11;
            if (outputPtr + pad >= outputPtrEnd)
            {
                printf("\n");
                logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Line data overflowed output buffer");
                return IS_OP_ERROR;
            }

            for (i = 9; i < lineLength - 2; i++)
            {
                *outputPtr++ = line[i];
            }

            // set the end offset so we can check later for skipped offsets
            lastSubOffset = subOffset + ((lineLength - 11) / 2);
            outputSize = (int)(outputPtr - output);

            // we try to send the most allowed by this hex file format
            if (outputSize < MAX_SEND_COUNT)
            {
                // keep buffering
                continue;
            }
            // upload this chunk
            if (upload_hex(output, _MIN(MAX_SEND_COUNT, outputSize), &currentOffset, &currentPage, &totalBytes, &verifyCheckSum) != IS_OP_OK)
            {
                // printf("\n");
                // logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Error in upload chunk");
                return IS_OP_ERROR;
            }

            outputSize -= MAX_SEND_COUNT;

            if (outputSize < 0 || outputSize > HEX_BUFFER_SIZE)
            {
                printf("\n");
                logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Output size was too large (1)");
                return IS_OP_ERROR;
            }
            if (outputSize > 0)
            {
                // move the left-over data to the beginning
                memmove(output, output + MAX_SEND_COUNT, outputSize);
            }

            // reset output ptr back to the next chunk of data
            outputPtr = output + outputSize;
        }
        else if (strncmp(line, ":020000040", 10) == 0 && strlen(line) >= 13)
        {
            memcpy(tmp, line + 12, 3);      // Only support up to 10 pages currently
            tmp[1] = '\0';
            currentPage = strtol((char*)tmp, 0, 16);

            if (currentPage == 0)
            {
                lastSubOffset = currentOffset;
                continue;
            }
            else
            {
                lastSubOffset = 0;
            }

            outputSize = (int)(outputPtr - output);

            if (outputSize < 0 || outputSize > HEX_BUFFER_SIZE)
            {
                printf("\n");
                logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Output size was too large (2)");
                return IS_OP_ERROR;
            }
            // flush the remainder of data to the page
            if (upload_hex(output, outputSize, &currentOffset, &currentPage, &totalBytes, &verifyCheckSum) != IS_OP_OK)
            {
                // printf("\n");
                // logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Error in upload hex");
                return IS_OP_ERROR;
            }
            // // fill the remainder of the current page, the next time that bytes try to be written the page will be automatically incremented
            if (fill_current_page(&currentPage, &currentOffset, &totalBytes, &verifyCheckSum) != IS_OP_OK)
            {
                printf("\n");
                logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Error in fill page");
                return IS_OP_ERROR;
            }

            // change to the next page
            currentOffset = 0;
            if (select_page(currentPage) != IS_OP_OK)
            {
                // printf("\n");
                // logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Failed to issue select page for programming");
                return IS_OP_ERROR;
            }

            // start programming
            if (begin_program_for_current_page(0, FLASH_PAGE_SIZE - 1) != IS_OP_OK)
            {
                // printf("\n");
                // logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Failed to start programming of selected page");
                return IS_OP_ERROR;
            }

            // set the output ptr back to the beginning, no more data is in the queue
            outputPtr = output;
        }
        else if (lineLength > 10 && line[7] == '0' && line[8] == '1')
        {   // End of last page (end of file marker)
            outputSize = (int)(outputPtr - output);

            // flush the remainder of data to the page
            if (upload_hex(output, outputSize, &currentOffset, &currentPage, &totalBytes, &verifyCheckSum) != IS_OP_OK)
            {
                // printf("\n");
                // logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Error in upload hex (last)");
                return IS_OP_ERROR;
            }
            if (currentOffset != 0 && (fill_current_page(&currentPage, &currentOffset, &totalBytes, &verifyCheckSum) != IS_OP_OK))
            {
                // printf("\n");
                // logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Error in fill page (last)");
                return IS_OP_ERROR;
            }

            outputPtr = output;
        }

        if (m_update_callback != 0)
        {
            m_update_progress = (float)ftell(file) / (float)fileSize;    // Dummy line to call ftell() once
            m_update_progress = (float)ftell(file) / (float)fileSize;

            // Try catch added m_update_callback being correupted
            try
            {
                if (m_update_callback(std::make_any<cISBootloaderBase*>(this), m_update_progress, "Writing Flash", 0, 0) != IS_OP_OK)
                {
                    logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Firmware update cancelled");
                    return IS_OP_CANCELLED;
                }
            }
            catch(int e)
            {
                logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Firmware update cancelled. Error number: %d", e);
                return IS_OP_CANCELLED;
            }
        }
    }

    if (m_update_callback != 0 && m_update_progress != 1.0f)
    {
        m_update_progress = 1.0f;
        m_update_callback(std::make_any<cISBootloaderBase*>(this), m_update_progress, "Writing Flash", 0, 0);
    }

    // Set the verify function up
    m_currentPage = currentPage;
    m_verifyCheckSum = verifyCheckSum;

    return IS_OP_OK;
}

is_operation_result cISBootloaderISB::download_image(std::string filename)
{
    FILE* firmware_file = 0;
    is_operation_result result;

#ifdef _MSC_VER
    fopen_s(&firmware_file, filename.c_str(), "rb");
#else
    firmware_file = fopen(filename.c_str(), "rb");
#endif

    if (!firmware_file)
    {
        logStatus(IS_LOG_LEVEL_ERROR, "(ISB) Error: Unable to open firmware file");
        return IS_OP_INCOMPATIBLE;
    }

    logStatus(IS_LOG_LEVEL_INFO, "(ISB) Erasing flash...");

    result = erase_flash();
    if (result != IS_OP_OK) { fclose(firmware_file); return result; }
    result = select_page(0);
    if (result != IS_OP_OK) { fclose(firmware_file); return result; }

    logStatus(IS_LOG_LEVEL_INFO, "(ISB) Programming flash...");
    
    result = begin_program_for_current_page(m_isb_props.app_offset, FLASH_PAGE_SIZE - 1);
    if (result != IS_OP_OK) { fclose(firmware_file); return result; }
    result = process_hex_file(firmware_file);
    if (result != IS_OP_OK) { fclose(firmware_file); return result; }

    fclose(firmware_file);

    SLEEP_MS(1000); // Allow some time for commands to be sent in UART mode

    return IS_OP_OK;
}

is_operation_result cISBootloaderISB::get_version_from_file(const char* filename, uint8_t* major, char* minor)
{
    FILE* blfile = 0;

#ifdef _MSC_VER
    fopen_s(&blfile, filename, "rb");
#else
    blfile = fopen(filename, "rb");
#endif

    if (blfile == 0)
    {
        return IS_OP_ERROR;
    }

    fseek(blfile, 0x3DFC, SEEK_SET);
    unsigned char ver_info[4];
    size_t n = fread(ver_info, 1, 4, blfile);
    (void)n;
    fclose(blfile);

    //Check for marker for valid version info
    if (ver_info[0] == 0xAA && ver_info[1] == 0x55)
    {
        if (major)
            *major = ver_info[2];
        if (minor)
            *minor = ver_info[3];
        return IS_OP_OK;
    }

    //No version found
    return IS_OP_ERROR;
}