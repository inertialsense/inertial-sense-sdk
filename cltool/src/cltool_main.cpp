/*
MIT LICENSE

Copyright (c) 2014-2026 Inertial Sense, Inc. - http://inertialsense.com

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files(the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions :

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

/**
 * @file cltool_main.cpp
 * @brief Entry point of the cltool command-line application: parses options, connects to the device(s) and optional correction source, and runs the main update/display loop.
 *
 * @copyright Copyright (c) 2014-2026 Inertial Sense, Inc. All rights reserved.
 */

/*
*  main.cpp
*
*  (c) 2014 Inertial Sense, LLC
*
*  The Inertial Sense Command Line Tool (cltool) shows how easy it is to communicate with the uINS, log data, update firmware and more.
*
*  The following keywords are found within this file to identify instructions
*  for SDK implementation.  
*
*    KEYWORD:                  SDK Implementation
*    [C++ COMM INSTRUCTION]    - C++ binding API - InertialSense class with binary communication 
*                                protocol and serial port support for Linux and Windows.
*    [C COMM INSTRUCTION]      - C binding API - Com Manager with binary communication protocol.
*    [LOGGER INSTRUCTION]      - Data logger.
*    [BOOTLOADER INSTRUCTION]  - Firmware update feature.
*
*  This app is designed to be compiled in Linux and Windows.  When using MS
*  Visual Studio IDE, command line arguments can be supplied by right clicking 
*  the project in solution explorer and then selecting properties -> debugging -> command line arguments
*/

#include <atomic>
#include <signal.h>
#include <thread>

// Contains command line parsing and utility functions.  Include this in your project to use these utility functions.
#include "cltool.h"
#include "cltool_cbor.h"

#include "core/msg_logger.h"

#include "protocol_nmea.h"
#include "CorrectionService.h"
#include "NtripCorrectionService.h"
#include "TcpPortFactory.h"
#include "ISmDnsPortFactory.h"
#include "RelayPortFactory.h"
#include "PortFactory.h"
#include "util/natsort.h"
#include "util/util.h"

#include "ISBootloaderThread.h"
#include "CorrectionService.h"
#include "Rtcm3CorrectionServer.h"

using namespace std;

#define XMIT_CLOSE_DELAY_MS    1000     // (ms) delay prior to cltool close to ensure data transmission

static bool g_killThreadsNow = false;
static bool g_cmdSuccessExitAppNow = false;
static bool g_enableDataCallback = false;
int g_devicesUpdating = 0;
InertialSense *g_inertialSenseInterface = NULL;
shared_ptr<CorrectionService> g_correctionInput = NULL;
shared_ptr<Rtcm3CorrectionServer> g_correctionOutput = NULL;

/// The command line cltool was started with, excluding the executable; the default relay annotation purpose.
static std::string g_commandLineText;

/// The relay port URLs cltool opened a device on, for explaining a refusal after the device has gone.
static std::set<std::string> g_relayPortNames;

/// @return the value of environment variable @p name, or an empty string if unset.
static std::string envOrEmpty(const char* name) {
    const char* v = getenv(name);
    return v ? std::string(v) : std::string();
}

/// What cltool tells a relay about its connections; see cltoolRelayIdentity().
struct cltool_relay_identity_t {
    std::string name;
    std::string purpose;
    RelayPortFactory::ClientPriority priority;
    std::string link;
};

/**
 * @return cltool's relay annotation: name "cltool", its command line as the purpose, and high priority for a
 *   firmware update (normal otherwise), each overridable by IS_RELAY_CLIENT_NAME, IS_RELAY_CLIENT_PURPOSE,
 *   IS_RELAY_CLIENT_PRIORITY and IS_RELAY_CLIENT_LINK.
 */
static cltool_relay_identity_t cltoolRelayIdentity(bool isFwUpdate)
{
    cltool_relay_identity_t id;
    id.priority = isFwUpdate ? RelayPortFactory::ClientPriority::High : RelayPortFactory::ClientPriority::Normal;
    std::string envPriority = envOrEmpty("IS_RELAY_CLIENT_PRIORITY");
    if (!envPriority.empty() && !RelayPortFactory::parsePriority(envPriority, id.priority))
        fprintf(stderr, "Ignoring unrecognized IS_RELAY_CLIENT_PRIORITY '%s'.\n", envPriority.c_str());
    id.name = envOrEmpty("IS_RELAY_CLIENT_NAME");
    id.purpose = envOrEmpty("IS_RELAY_CLIENT_PURPOSE");
    id.link = envOrEmpty("IS_RELAY_CLIENT_LINK");
    if (id.name.empty())    id.name = "cltool";
    if (id.purpose.empty()) id.purpose = g_commandLineText;
    return id;
}

/**
 * Replaces each comma-separated entry of the -c port specifier that is a udev-style symlink with its canonical device path, so that
 * utils::globToRegex() -- which escapes regex metacharacters -- cannot turn an alias such as "/dev/imx5.0" into "/dev/imx5\.0", which names no
 * file and so can no longer be resolved by SerialPortFactory::locatePorts(). Entries that are not symlinks ("*", "/dev/ttyACM*", URIs, an empty
 * entry) are left exactly as written. (SN-8661)
 * Only cltool needs this: EvalTool and InertialSense::OpenPorts() pass their pattern to discoverPorts() unescaped, where locatePorts() resolves a
 * literal alias itself (SN-8575).
 */
static std::string cltoolResolvePortAliases(const std::string& specifier)
{
    std::string out;
    for (size_t start = 0; start <= specifier.size(); ) {
        const size_t comma = specifier.find(',', start);
        const std::string entry = specifier.substr(start, (comma == std::string::npos) ? std::string::npos : comma - start);
        if (start > 0)
            out += ',';
        out += entry.empty() ? entry : SerialPortFactory::resolvePortName(entry);
        if (comma == std::string::npos)
            break;
        start = comma + 1;
    }
    return out;
}

/**
 * Annotates each relay connection cltool holds, so the relay shows who holds the device and why (see
 * cltoolRelayIdentity()). High priority during a firmware update protects the connection from an unforced
 * operator eject.
 *
 * Each connection is annotated once. The relay forgets an annotation when its TCP connection closes, so a
 * port is annotated again whenever RelayPortFactory::connectionId() changes. Cheap to call every loop: a
 * port only reaches the relay when it needs annotating.
 */
static void cltoolAnnotateRelayPorts(InertialSense& is)
{
    if (!g_commandLineOptions.useRelay)
        return;

    struct state_t { int connection = 0; uint32_t retryAfterMs = 0; };
    static std::map<port_handle_t, state_t> annotated;
    static const cltool_relay_identity_t id = cltoolRelayIdentity(
            (g_commandLineOptions.updateFirmwareTarget != fwUpdate::TARGET_HOST) && !g_commandLineOptions.fwUpdateCmds.empty());

    auto& rpf = RelayPortFactory::getInstance();
    std::map<port_handle_t, state_t> current;
    for (auto& device : is.getDevices()) {
        port_handle_t port = device ? device->port : nullptr;
        if (!port || !(portType(port) & PORT_TYPE__TCP))
            continue;

        state_t st = annotated.count(port) ? annotated[port] : state_t{};
        const int connection = RelayPortFactory::connectionId(port);
        if ((connection != 0) && (connection != st.connection) && (current_timeMs() >= st.retryAfterMs)) {
            auto result = rpf.annotatePort(port, id.name, id.purpose, id.priority, id.link);
            switch (result) {
                case RelayPortFactory::AnnotateResult::NotOpen:
                    st.retryAfterMs = current_timeMs() + 250;       // connect still in flight
                    break;
                case RelayPortFactory::AnnotateResult::Refused:
                case RelayPortFactory::AnnotateResult::Error:
                    st.retryAfterMs = current_timeMs() + 1000;      // may be transient; try this connection again
                    log_info(IS_LOG_PORT_FACTORY, "Relay annotation of '%s' not applied: %s", portName(port), RelayPortFactory::toString(result));
                    break;
                default:
                    st.connection = connection;                     // done for this connection
                    if ((result != RelayPortFactory::AnnotateResult::Ok) && (result != RelayPortFactory::AnnotateResult::NotARelayPort))
                        log_info(IS_LOG_PORT_FACTORY, "Relay annotation of '%s' not applied: %s", portName(port), RelayPortFactory::toString(result));
                    break;
            }
        }
        current[port] = st;
    }
    annotated.swap(current);    // forget ports that are gone, so a reallocated handle starts fresh
}

/**
 * Prints who holds each of cltool's relay devices. A relay slot held by another client or by an operator
 * accepts the connection and then closes it, so the refusal otherwise looks like a device disconnecting.
 */
static void cltoolReportRelayHolders()
{
    for (const auto& url : g_relayPortNames) {
        RelayPortFactory::RelayDeviceStatus dev;
        if (!RelayPortFactory::getInstance().getRelayDevice(url, dev))
            continue;
        std::string holder = RelayPortFactory::describeHolder(dev);
        if (!holder.empty())
            cerr << ISDevice::getIdAsString(dev.hint) << " (" << url << ") is " << holder << endl;
    }
}

/// Extract the hostname portion of a canonical "http://host:port" URL for hostname-based filtering.
static std::string hostnameFromUrl(const std::string& url) {
    return utils::parseUri(url).host;
}

/// Pre-warm RelayPortFactory: register manual URLs, then pump tick() for up to 3 s so
/// mDNS-discovered hosts surface. After warmup, enable hosts per CLI selection:
///   - `-use-relay=<url>,<url>` → relayUrls are added+enabled manually
///   - `-use-relay-only=<host>,<host>` → only mDNS-discovered hosts whose hostname
///     matches an entry in relayOnlyHosts are enabled
///   - bare `-use-relay` (no value) → all mDNS-discovered hosts are enabled
/// Prints a one-line-per-host summary.
static void cltoolWarmRelayDiscovery() {
    auto& rpf = RelayPortFactory::getInstance();

    // Progress goes to stderr so it cannot corrupt machine-readable output (e.g. -get YAML on stdout);
    // for -use-relay-list the host list IS the output.
    FILE* out = g_commandLineOptions.useRelayList ? stdout : stderr;

    // 1. Register any manually-provided URLs and enable them immediately.
    for (const auto& url : g_commandLineOptions.relayUrls) {
        if (url.empty()) continue;
        rpf.addRelayHost(url);
        rpf.setRelayHostEnabled(url, true);
    }

    fprintf(out, "Discovering relay hosts...\n");
    uint32_t deadline = current_timeMs() + 3000;

    const bool hasManualUrls = !g_commandLineOptions.relayUrls.empty();
    const bool hasOnlyFilter = !g_commandLineOptions.relayOnlyHosts.empty();

    while (current_timeMs() < deadline) {
        RelayPortFactory::tick();
        SLEEP_MS(50);

        // Auto-enable mDNS-discovered hosts unless manual URLs were supplied.
        // With -use-relay-only, only hosts whose hostname matches the whitelist are enabled.
        if (!hasManualUrls) {
            for (auto& host : rpf.getRelayHosts()) {
                if (host.enabled) continue;
                if (!host.viaMdns) continue;
                if (hasOnlyFilter) {
                    std::string hn = hostnameFromUrl(host.url);
                    bool match = false;
                    for (const auto& allowed : g_commandLineOptions.relayOnlyHosts) {
                        if (hn == allowed) { match = true; break; }
                    }
                    if (!match) continue;
                }
                rpf.setRelayHostEnabled(host.url, true);
            }
        }

        // Early-exit once we've got a stable picture: at least one enabled host has both
        // device entries AND its transport has resolved (stream connected or polling fallback).
        // Otherwise the "feed=Auto" badge would be the reported value for the short window
        // between the one-shot snapshot and the first SSE event.
        auto hosts = rpf.getRelayHosts();
        bool ready = false;
        for (const auto& h : hosts) {
            if (!h.enabled || h.deviceCount == 0) continue;
            if (h.streamConnected || h.feedType == RelayPortFactory::RelayFeedType::Polling) {
                ready = true;
                break;
            }
        }
        if (ready) break;
    }

    // Summary line per host, including transport badge.
    auto hosts = rpf.getRelayHosts();
    if (hosts.empty()) {
        fprintf(out, "  No relay hosts discovered.\n");
    } else {
        for (const auto& h : hosts) {
            const char* feed = (h.feedType == RelayPortFactory::RelayFeedType::SSE)     ? "SSE"
                             : (h.feedType == RelayPortFactory::RelayFeedType::Polling) ? "Polling"
                             :                                                            "Auto";
            fprintf(out, "  Relay: %s  enabled=%d  devices=%zu  feed=%s  %s\n",
                   h.url.c_str(), h.enabled, h.deviceCount, feed,
                   h.viaMdns ? "(mDNS)" : "(manual)");
        }
    }
}

static void display_server_client_status(bool showMessageSummary=false, bool refreshDisplay=false)
{
    const cInertialSenseDisplay::eDisplayMode mode = g_inertialSenseDisplay.GetDisplayMode();
    if (mode == cInertialSenseDisplay::DMODE_QUIET)
        return;     // -q: suppress host status output entirely

    static float serverKBps = 0;
    static uint64_t serverByteCount = 0;
    static uint64_t serverByteRateTimeMsLast = 0;
    static uint64_t serverByteCountLast = 0;
    static uint16_t numClients = 0;
    static uint16_t numClientsLast = 0;
    static stringstream outstream;

    port_stats_t correctionStats = {};
    if (g_correctionOutput && g_correctionOutput->getSourcePort()) {
        // remember, if we're a "BASE", we ARE a Correction SERVER
        correctionStats = *portStats(g_correctionOutput->getSourcePort());
        numClients = g_correctionOutput->getActiveClients();
    } else if (g_correctionInput && g_correctionInput->getSourcePort()) {
        // but, if we are a "ROVER", we're USING a Correction SERVICE
        correctionStats = *portStats(g_correctionInput->getSourcePort());
    }

    uint64_t newServerByteCount = correctionStats.rxBytes;  // bytes RECEIVED FROM the source device (forwarded to all connected clients)
    const bool bytesChanged   = (serverByteCount != newServerByteCount);
    const bool clientsChanged = (numClients != numClientsLast);

    // Recompute the data rate whenever the byte count advances (shared by all display modes)
    if (bytesChanged)
    {
        serverByteCount = newServerByteCount;
        uint64_t timeMs = getTickCount();
        uint64_t dtMs = timeMs - serverByteRateTimeMsLast;
        if (dtMs >= 1000)
        {
            serverKBps = ((float)(serverByteCount - serverByteCountLast) / (float)dtMs);
            serverByteCountLast = serverByteCount;
            serverByteRateTimeMsLast = timeMs;
        }
    }

    if (mode == cInertialSenseDisplay::DMODE_SCROLL)
    {   // -s: append a periodic single-line status - on a client-count change, or at most every 2s
        static uint64_t lastScrollMs = 0;
        uint64_t nowMs = getTickCount();
        if (clientsChanged || (nowMs - lastScrollMs >= 2000))
        {
            lastScrollMs = nowMs;
            numClientsLast = numClients;
            if (g_correctionOutput)
            {
                cout << "Base " << g_correctionOutput->getListenIpAddress() << ":" << g_correctionOutput->getListenIpPort()
                     << "  conns: " << numClients
                     << "  Tx: " << fixed << setprecision(1) << serverKBps << " KB/s, "
                     << (long long)(correctionStats.rxBytes / 1024.0) << " KiB" << endl;
            }
            else if (g_correctionInput)
            {
                port_handle_t srcPort = g_correctionInput->getSourcePort();
                cout << "Rover [" << portName(srcPort) << (!portIsOpened(srcPort) ? " (Closed)" : "") << "]"
                     << "  Rx: " << fixed << setprecision(1) << serverKBps << " KB/s, "
                     << (long long)(correctionStats.rxBytes / 1024.0) << " KiB" << endl;
            }
        }
        return;
    }

    // DMODE_PRETTY (default): full multi-line dashboard block, rebuilt only on a change
    if (bytesChanged || clientsChanged)
    {
        outstream.str("");    // clear
        outstream << "\n";
        if (g_correctionOutput)
        {
            outstream << "Corrections Output: " << g_correctionOutput->getListenIpAddress() << ":" << g_correctionOutput->getListenIpPort() << "     Tx: ";
        } else if (g_correctionInput) {
            port_handle_t srcPort = g_correctionInput->getSourcePort();
            outstream << "Corrections Input: [" << portName(srcPort) << (!portIsOpened(srcPort) ? " (Closed)" : "") << "]     Rx: ";
        }

        outstream << fixed << setw(3) << setprecision(1) << serverKBps << " KB/s, " << (long long)(correctionStats.rxBytes / 1024.0) << " KiB    \n";

        if (g_correctionOutput)
        {   // Server
            outstream << "Active Connections: " << numClients << "    \n";
            numClientsLast = numClients;    // consume the change so we only redraw on an actual count change, not every cycle
            if (showMessageSummary)
            {
                outstream << MessageStats::summary(*g_correctionOutput->getMessageStats());
            }
            refreshDisplay = true;
        }
        else
        {   // Client
            is_comm_instance_t* comm = comManagerGetIsComm(0);
            if (comm != NULLPTR && comm->rxErrorCount>2)
            {
                outstream << "Com errors: " << comm->rxErrorCount << "     \n";
            }
            if (showMessageSummary)
            {
                outstream << MessageStats::summary(*g_correctionInput->getMessageStats());
            }
        }
    }

    if (refreshDisplay)
    {
        cout << outstream.str();
    }
}

static void display_logger_status(InertialSense* i, bool refreshDisplay=false)
{
    if (!i || !refreshDisplay)
    {
        return;
    }

    cISLogger &logger = *(i->Logger());

    if (!logger.Enabled())
    {
        return;
    }

    logger.PrintLogDiskUsage();
}

static int cltool_errorCallback(void* ctx, port_handle_t port)
{
    #define BUF_SIZE    8192
    #define BLACK   "\u001b[30m"
    #define RED     "\u001b[31m"
    #define GREEN   "\u001b[32m"
    #define YELLOW  "\u001b[33m"
    #define BLUE    "\u001b[34m"
    #define MAGENTA "\u001b[35m"
    #define CYAN    "\u001b[36m"
    #define WHITE   "\u001b[37m"
    #define RESET   "\u001b[0m"

    if (g_commandLineOptions.displayMode != cInertialSenseDisplay::DMODE_RAW_PARSE)
        return 0;

    static const char* errorNames[] = {
            "INVALID_PREAMBLE",
            "INVALID_SIZE",
            "INVALID_CHKSUM",
            "INVALID_DATATYPE",
            "MISSING_EOS_MARKER",
            "INCOMPLETE_PACKET",
            "INVALID_HEADER",
            "INVALID_PAYLOAD",
            "RXBUFFER_FLUSHED",
            "STREAM_UNPARSABLE",
    };

    typedef union
    {
        uint16_t ck;
        struct
        {
            uint8_t a;    // Lower 8 bits
            uint8_t b;    // Upper 8 bits
        };
    } checksum16_u;

    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    int bytesPerLine = 32;

    is_comm_instance_t* comm = &(COMM_PORT(port)->comm);
    const packet_t* rxPkt = &(comm->rxPkt);
    const uint8_t* raw_data = rxPkt->data.ptr;

    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "ERROR:   " RED "%s\n", errorNames[comm->rxErrorType]);

    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "[PREAMB] " RED "%02x %02x ", ((rxPkt->preamble >> 8) & 0xFF), (rxPkt->preamble & 0xFF));
    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "[Flags: " YELLOW "%u" BLUE "] " RED "%02x ", rxPkt->flags, rxPkt->flags);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "[Id: " YELLOW "%s" BLUE "] " RED "%02x ", cISDataMappings::DataName(rxPkt->dataHdr.id), rxPkt->dataHdr.id);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "[Size: " YELLOW "%u" BLUE "] " RED "%02x %02x ", rxPkt->dataHdr.size, ((rxPkt->dataHdr.size >> 8) & 0xFF), (rxPkt->dataHdr.size & 0xFF));
    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "[Offset: " YELLOW "%u" BLUE "] " RED "%02x %02x", rxPkt->dataHdr.offset, ((rxPkt->dataHdr.offset >> 8) & 0xFF), (rxPkt->dataHdr.offset & 0xFF));

#if DISPLAY_DELTA_TIME==1
    static double lastTime[2] = { 0 };
    double dtMs = 1000.0*(wheel.timeOfWeek - lastTime[i]);
    lastTime[i] = wheel.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
#endif
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    int lines = (rxPkt->dataHdr.size / bytesPerLine) + 1;
    for (int j = 0; j < lines; j++) {
        int linelen = (j == lines-1) ? rxPkt->dataHdr.size % bytesPerLine : bytesPerLine;
        if (linelen > 0) {
            if (j == 0)
                ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "  [DATA] " RED);
            else
                ptr += SNPRINTF(ptr, ptrEnd - ptr, "         ");

            for (int i = 0; i < linelen; i++) {
                ptr += SNPRINTF(ptr, ptrEnd - ptr, "%02x ", (uint8_t) raw_data[(j * bytesPerLine) + i]);
            }
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
        }
    }

    // recalculated actual checksum
    packet_buf_t *isbPkt = (packet_buf_t*)(comm->rxBuf.head);
    uint16_t payloadSize = isbPkt->hdr.payloadSize;
    uint8_t *payload = comm->rxBuf.head + sizeof(packet_hdr_t);
    checksum16_u *cksum = (checksum16_u*)(payload + payloadSize);
    int bytes_cksum = rxPkt->size - 2;
    uint16_t calcCksum = is_comm_isb_checksum16(0, comm->rxBuf.head, bytes_cksum);

    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "[CHKSUM] " RED "%02x %02x ", ((calcCksum >> 8) & 0xFF), (calcCksum & 0xFF));
    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "  Expected: " RED "%02x %02x ", ((rxPkt->checksum >> 8) & 0xFF), (rxPkt->checksum & 0xFF));

    cout << buf << RESET << endl;
    return 0;
}

// [C++ COMM INSTRUCTION] STEP 5: Handle received data 
int CltoolDevice::onIsbDataHandler(p_data_t *data, port_handle_t port) {
    ISDevice::onIsbDataHandler(data, port);

    if (g_commandLineOptions.cborOut && data->hdr.id == DID_CBOR && data->hdr.offset == 0)
        cltool_cborOut("rx", data->ptr, data->hdr.size);

    if (!g_enableDataCallback)
    {   // Receive disabled
        return 0;
    }

    // If correctionInputs are on, and we've received an updated GNSS position, pass it on to the correction service, if needed.
    if (g_correctionInput && (data->hdr.id == DID_GNSS1_POS)) {
        gnss_pos_t gnssPos = *(gnss_pos_t*)data->ptr;
        if (std::shared_ptr<NtripCorrectionService> ntripPtr = std::dynamic_pointer_cast<NtripCorrectionService>(g_correctionInput)) {
            static uint32_t lastUpdate = current_timeMs();
            if (lastUpdate + 5000 < current_timeMs()) {     // Let's not flood the NTRIP caster with every position update...
                ntripPtr->updatePosition(gnssPos);
                lastUpdate = current_timeMs();
            }
        }
    }

    if (!g_commandLineOptions.outputOnceDid.empty())
    {
        if (g_commandLineOptions.getNode && !g_commandLineOptions.getNode.IsNull() && g_commandLineOptions.getNode.size() > 0)
        {   
            for (auto it = g_commandLineOptions.outputOnceDid.begin(); it != g_commandLineOptions.outputOnceDid.end(); )
            {
                if (data->hdr.id == *it)
                {
                    // Print the data to terminal
                    YAML::Node output;
                    if (!cISDataMappings::DataToYaml(data->hdr.id, data->ptr, output, g_commandLineOptions.getNode))
                    {
                        cout << "Error parsing: " << *it << "\n";
                    }
                    else
                    {
                        YAML::Emitter out;
                        out << output;
                        if (out.good()) {
                            std::cout << out.c_str() << std::endl;
                        } else {
                            std::cerr << "YAML emitter error: " << out.GetLastError() << std::endl;
                        }
                    }

                    // Erase the matched DID from the vector and move to next
                    it = g_commandLineOptions.outputOnceDid.erase(it);
                }
                else
                {
                    ++it;
                }
            }

            if (g_commandLineOptions.outputOnceDid.empty() && g_commandLineOptions.setAckDid.empty())
            {   // Exit cltool now and report success code
                std::exit(0);
                return 0;
            }

            // Prevent further processing if -get option is set
            return 0;
        }

        if (std::find(g_commandLineOptions.outputOnceDid.begin(), g_commandLineOptions.outputOnceDid.end(), data->hdr.id) == g_commandLineOptions.outputOnceDid.end())
        {   // Prevent further processing if this DID is not in the outputOnceDid list
            return 0;
        }
    }

    // track which DIDs we've received and when, and how frequently
    for (stream_did_t& did : g_commandLineOptions.datasets) {
        if (did.did == data->hdr.id) {
            did.rxStats.lastRxTime = current_timeMs();
            did.rxStats.rxCount++;
        }
    }

    // Print data to terminal - but only if we aren't doing a firmware update...
    if (g_devicesUpdating)
        cout.flush();
    else if (!g_inertialSenseDisplay.ExitProgram()) // don't process any additional data once we've been told to exit
        g_inertialSenseDisplay.ProcessData(data);

    return 0;
}

int CltoolDevice::onNmeaHandler(const unsigned char *msg, int msgSize, port_handle_t port) {
    ISDevice::onNmeaHandler(msg, msgSize, port);

    if (!g_enableDataCallback || !g_commandLineOptions.nmeaRx)
    {   // Receive disabled, or not displaying NMEA (-nmea)
        return 0;
    }

    // Display the received NMEA sentence, timestamped like the EvalTool message history.  Prefix the port name when
    // more than one device is open.
    std::string line((const char*)msg, msgSize);
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n'))
        line.pop_back();
    cout << MessageStats::getCurrentTimeString();
    if (DeviceManager::getInstance().DeviceCount() > 1)
        cout << "[" << portName(port) << "] ";
    cout << line << endl;
    return 0;
}

int CltoolDevice::onIsbAckHandler(p_ack_t* ack, unsigned char packetIdentifier, port_handle_t port) {
    ISDevice::onIsbAckHandler(ack, packetIdentifier, port);
    
    if (!g_enableDataCallback)
    {   // Receive disabled
        return 0;
    }

    if (!g_commandLineOptions.setAckDid.empty())
    {   
        for (auto it = g_commandLineOptions.setAckDid.begin(); it != g_commandLineOptions.setAckDid.end(); )
        {
            if (ack->body.dataHdr.id == *it)
            {   // Remove DID from the vector and move to next
                it = g_commandLineOptions.setAckDid.erase(it);
            }
            else
            {
                ++it;
            }
        }

        if (g_commandLineOptions.setAckDid.empty())
        {   // All expected acks have been received. Exit cltool now and report success code
            std::exit(0);
            return 0;
        }

        return 0;
    }

    return 0;
}

/**
 * requests any data which is not being actively received
 * @param inertialSenseInterface
 * @param datasets a vector of stream_did_t indicating the set of DIDs which should be requested and the rate to be requested at.
 * @return the number of did which were actually requested. This maybe less than the number of items in the specified dataset
 *  if those DIDs have already been recently received. If 0 is returned, it indicates that all requested DIDs are already
 *  streaming.
 */
void cltool_requestDataSets(InertialSense& inertialSenseInterface, std::vector<stream_did_t>& datasets) {
    unsigned int currentTime = current_timeMs();

    for (stream_did_t& dataItem : datasets)
    {   // Datasets to stream
        inertialSenseInterface.BroadcastBinaryData(dataItem.did, dataItem.periodMultiple);
        
        system_command_t cfg;
        switch (dataItem.did)
        {
            case DID_RTOS_INFO:
                cfg.command = SYS_CMD_ENABLE_RTOS_STATS;
                cfg.invCommand = ~cfg.command;
                inertialSenseInterface.SendData(DID_SYS_CMD, (uint8_t*)&cfg, sizeof(system_command_t), 0);
                break;
            case DID_GPX_RTOS_INFO:
                cfg.command = SYS_CMD_GPX_ENABLE_RTOS_STATS;
                cfg.invCommand = ~cfg.command;
                inertialSenseInterface.SendData(DID_SYS_CMD, (uint8_t*)&cfg, sizeof(system_command_t), 0);
                break;
        }
    }
}

/**
 * Configure communications for each connected device, send initial data or command requests, validating devices, etc.
 * @param inertialSenseInterface
 * @return true if successful, and further processing of any received data should occur, or false if the application should exit.
 */
static bool cltool_setupCommunications(InertialSense& inertialSenseInterface)
{
    // Stop streaming any messages, wait for buffer to clear, and enable Rx callback
    if (!g_commandLineOptions.listenMode)
    {   
        inertialSenseInterface.StopBroadcasts(false);
    }
    SLEEP_MS(100);
    g_enableDataCallback = true;

    if (inertialSenseInterface.DeviceCount() <= 0)
        return false;

    if (g_commandLineOptions.nmeaRx)
    {
        /**
         * NMEA mode: send the specified NMEA message (if any) to all connected devices, then only display received
         * NMEA (see CltoolDevice::onNmeaHandler).  Skip the binary data requests below.
         */
        if (!g_commandLineOptions.nmeaMessage.empty())
        {
            for (auto& device : inertialSenseInterface.getDevices())
            {
                if (device->SendNmea(g_commandLineOptions.nmeaMessage) < 0)
                    cout << "Failed to send NMEA message on " << device->getPortName() << endl;
            }
        }
        return true;
    }


    for (auto& device : inertialSenseInterface.getDevices())
        cltool_cborWatch(*device);

    // we can only display a single device at a time; so use the first available device.  - FIXME: This should be selectable while running
    device_handle_t activeDevice = inertialSenseInterface.getDevices().front();
    g_inertialSenseDisplay.setDevice(activeDevice);

    if (!g_commandLineOptions.disableDeviceValidation)
    {   // check for any compatible (protocol version 2) devices
        // FIXME: Device Validation Disabled would be performing a PortManager::discoverPorts, and then creating ISDevices from each directly
        //  IT WILL NOT involve calling DeviceManager::discoverDevices
    }

    // ask for device info every 2 seconds
    inertialSenseInterface.BroadcastBinaryData(DID_DEV_INFO, 2000);

    // depending on command line options. stream various data sets
    if (g_commandLineOptions.datasetEdit.did)
    {   // Dataset to edit
        g_inertialSenseDisplay.SelectEditDataset(g_commandLineOptions.datasetEdit.did);
        inertialSenseInterface.BroadcastBinaryData(g_commandLineOptions.datasetEdit.did, g_commandLineOptions.datasetEdit.periodMultiple);
    }
    else
    {
        if (g_commandLineOptions.datasets.size() > 0)
        {   // Select DID for generic display, which support viewing only one DID.
            g_inertialSenseDisplay.SelectEditDataset(g_commandLineOptions.datasets.front().did, true);
        }
        cltool_requestDataSets(inertialSenseInterface, g_commandLineOptions.datasets);
    }
    if (g_commandLineOptions.timeoutFlushLoggerSeconds > 0)
    {
        inertialSenseInterface.SetTimeoutFlushLoggerSeconds(g_commandLineOptions.timeoutFlushLoggerSeconds);
    }
    if (g_commandLineOptions.magRecal)
    {
        // Enable broadcase of DID_MAG_CAL so we can observe progress and tell when the calibration is done (i.e. DID_MAG_CAL.state: 200=in progress, 201=done).
        inertialSenseInterface.BroadcastBinaryData(DID_MAG_CAL, 100);
        // Also stream the coverage map, lifecycle and failure reason (DID_MAG_CAL_COVERAGE) so progress can be explained, not just counted.
        inertialSenseInterface.BroadcastBinaryData(DID_MAG_CAL_COVERAGE, 200);
        // Enable mag recal
        inertialSenseInterface.SendData(DID_MAG_CAL, (uint8_t*)&g_commandLineOptions.magRecalMode, sizeof(g_commandLineOptions.magRecalMode), offsetof(mag_cal_t, state));
    }
    if (g_commandLineOptions.surveyIn.state)
    {   // Enable mult-axis 
        inertialSenseInterface.SendData(DID_SURVEY_IN, (uint8_t*)&g_commandLineOptions.surveyIn, sizeof(survey_in_t), 0);
    }
    if (g_commandLineOptions.rmcPreset)
    {
        inertialSenseInterface.BroadcastBinaryDataRmcPreset(g_commandLineOptions.rmcPreset, RMC_OPTIONS_PRESERVE_CTRL);
    }
    if (g_commandLineOptions.persistentMessages)
    {   // Save persistent messages to flash
        cout << "Sending save persistent messages." << endl;
        inertialSenseInterface.SendRaw((uint8_t*)NMEA_CMD_SAVE_PERSISTENT_MESSAGES_TO_FLASH, NMEA_CMD_SIZE);
    }
    if (g_commandLineOptions.softwareReset)
    {   // Issue software reset
        cout << "Sending software reset." << endl;
        inertialSenseInterface.SendRaw((uint8_t*)NMEA_CMD_SOFTWARE_RESET, NMEA_CMD_SIZE);
        SLEEP_MS(XMIT_CLOSE_DELAY_MS);      // Delay to allow transmit time before port closes
        g_cmdSuccessExitAppNow = true; // Exit cltool now and report success code
    }
    if (g_commandLineOptions.sysCommand != 0)
    {   // Send system command to IMX
        cout << "Sending system command: " << g_commandLineOptions.sysCommand;
        bool manfUnlock = false;
        switch(g_commandLineOptions.sysCommand)
        {
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_USB_TO_GNSS1:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_USB_TO_GNSS2:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_USB_TO_SER0:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_USB_TO_SER1:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_USB_TO_SER2:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_SER0_TO_GNSS1:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_CUR_PORT_TO_GNSS1:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_CUR_PORT_TO_GNSS2:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_CUR_PORT_TO_USB:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_CUR_PORT_TO_SER0:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_CUR_PORT_TO_SER1:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_CUR_PORT_TO_SER2:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_USB_LOOPBACK:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_SER0_LOOPBACK:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_SER1_LOOPBACK:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_SER2_LOOPBACK:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_CUR_PORT_LOOPBACK:
            case SYS_CMD_ENABLE_SERIAL_PORT_BRIDGE_CUR_PORT_LOOPBACK_TESTMODE:
                cout << " Enable serial bridge"; break;
            case SYS_CMD_DISABLE_SERIAL_PORT_BRIDGE:
                cout << " Disable serial bridge"; break;
            case SYS_CMD_MANF_FACTORY_RESET:            manfUnlock = true;  cout << " Factory Reset";           break;
            case SYS_CMD_MANF_CHIP_ERASE:               manfUnlock = true;  cout << " Chip Erase";              break;
            case SYS_CMD_MANF_DOWNGRADE_CALIBRATION:    manfUnlock = true;  cout << " Downgrade Calibration";   break;
            case SYS_CMD_MANF_ENABLE_ROM_BOOTLOADER:    manfUnlock = true;  cout << " Enable ROM Bootloader";   break;
        }
        cout << endl;
        system_command_t cfg;

        if (manfUnlock)
        {
            cfg.command = SYS_CMD_MANF_UNLOCK;
            cfg.invCommand = ~cfg.command;
            inertialSenseInterface.SendData(DID_SYS_CMD, (uint8_t*)&cfg, sizeof(system_command_t), 0);
        }

        cfg.command = g_commandLineOptions.sysCommand;
        cfg.invCommand = ~cfg.command;
        inertialSenseInterface.SendData(DID_SYS_CMD, (uint8_t*)&cfg, sizeof(system_command_t), 0);
        SLEEP_MS(XMIT_CLOSE_DELAY_MS);      // Delay to allow transmit time before port closes
        g_cmdSuccessExitAppNow = true; // Exit cltool now and report success code
    }
    if (g_commandLineOptions.platformType >= 0 && g_commandLineOptions.platformType < PLATFORM_CFG_TYPE_COUNT)
    {
        const bool preflight = g_commandLineOptions.platformTypePreflight;
        if (preflight)
            cout << "Checking that platform type " << g_commandLineOptions.platformType << " can be written to OTP memory (nothing will be written).\n\n";
        else
            cout << "CAUTION!!!\n\nSetting the device(s) platform type in OTP memory.  This can only be done a limited number of times.\n\nPlatform: " << g_commandLineOptions.platformType << "\n\n";

        uint32_t manfKey = g_commandLineOptions.manfKey;
        if (!preflight && !g_commandLineOptions.manfKeySet)
        {   // The manufacturing key is supplied by the operator, never built in
            cout << "Enter manufacturing key: " << flush;
            std::string line;
            if (!std::getline(std::cin, line) || line.empty() || !isdigit((unsigned char)line[0]))
            {
                cout << "No manufacturing key entered; platform type not set.\n";
                std::exit(EXIT_CODE_PLATFORM_TYPE_NOT_SET);
            }
            manfKey = (uint32_t)strtoul(line.c_str(), NULL, 10);
        }

        bool allOk = true;
        int numImx = 0;
        for (auto& device : inertialSenseInterface.getDevices())
        {
            if (!device || (device->devInfo.hardwareType != IS_HARDWARE_TYPE_IMX))
                continue;

            numImx++;
            ISDevice::ManfPlatformResult result = device->setManufacturingPlatformType(g_commandLineOptions.platformType, manfKey, preflight);
            const manufacturing_info_t& manf = device->manfInfo;
            printf("SN%u: %s\n", device->devInfo.serialNumber, ISDevice::manfPlatformResultString(result));
            if (result == ISDevice::MANF_PLATFORM__FIRMWARE_TOO_OLD) {  // Refused before the OTP record is read, so report the version that caused it
                printf("    Firmware: %u.%u.%u\n", device->devInfo.firmwareVer[0], device->devInfo.firmwareVer[1], device->devInfo.firmwareVer[2]);
                allOk = false;
                continue;
            }
            printf("    OTP: platformType %d, write count %u, hardwareId 0x%04X, lot %u\n",
                   manf.platformType, manf.key, manf.hardwareId, manf.lotNumber);
            const bool bitRead = (result >= ISDevice::MANF_PLATFORM__WRITTEN && result != ISDevice::MANF_PLATFORM__ALREADY_SET) ||
                                 (result <= ISDevice::MANF_PLATFORM__HARDWARE_ID_MISMATCH);
            if (bitRead)
                printf("    BIT: detected hardwareId 0x%04X\n", device->imxBit.detectedHardwareId);
            if (result == ISDevice::MANF_PLATFORM__WRITTEN)
                printf("    Reset the device to apply the new platform configuration.\n");
            if (result < 0)
                allOk = false;
        }

        if (numImx == 0)
        {
            cout << "No IMX device found; platform type not set.\n";
            allOk = false;
        }
        if (!allOk)
        {   // Exit cltool now and report error code
            std::exit(EXIT_CODE_PLATFORM_TYPE_NOT_SET);
        }
        g_cmdSuccessExitAppNow = true;
    }
    if (g_commandLineOptions.roverConnection.length() != 0)
    {
        if (utils::parseUri(g_commandLineOptions.roverConnection).scheme == "ntrip") {
            g_correctionInput = std::make_shared<NtripCorrectionService>(g_commandLineOptions.roverConnection);
        } else {
            g_correctionInput = std::make_shared<CorrectionService>(g_commandLineOptions.roverConnection);
        }
        g_correctionInput->addDevices(std::vector<device_handle_t>{std::begin(inertialSenseInterface.getDevices()), std::end(inertialSenseInterface.getDevices())});
    }
    if (g_commandLineOptions.setNode && !g_commandLineOptions.setNode.IsNull() && g_commandLineOptions.setNode.size() > 0)
    {
        uDatasets d = {};
        std::vector<cISDataMappings::MemoryUsage> usageVec;

        // This code uploads only portion of each DID data set that has been set from the setNode yaml.
        for (auto it = g_commandLineOptions.outputOnceDid.begin(); it != g_commandLineOptions.outputOnceDid.end(); ++it )
        {
            int did = *it;
            if (!cISDataMappings::YamlToData(did, g_commandLineOptions.setNode, (uint8_t*)&d, &usageVec))
            {
                cout << "Failed to convert -set input " << g_commandLineOptions.setNode << endl;
                std::exit(-1);
            }

            for (auto& usage : usageVec)
            {   // Upload data to device
                uint32_t offset = usage.ptr - (uint8_t*)&d;
                cout << "Uploading " << cISDataMappings::DataName(did) << ", size: " << usage.size << ", offset: " << offset << endl;
                inertialSenseInterface.SendData(did, usage.ptr, usage.size, offset);
                g_commandLineOptions.setAckDid.push_back(did);
            }
        }
    }
    if ((g_commandLineOptions.cborGetNode && g_commandLineOptions.cborGetNode.size() > 0) ||
        (g_commandLineOptions.cborSetNode && g_commandLineOptions.cborSetNode.size() > 0))
    {
        if (!cltool_cborGetSet(inertialSenseInterface))
        {   // Exit cltool now and report error code
            std::exit(-4);
        }
        g_cmdSuccessExitAppNow = true;
    }
    if (g_commandLineOptions.imxflashCfgSet)
    {
        if (!cltool_updateImxFlashCfg(inertialSenseInterface, g_commandLineOptions.imxFlashCfg))
        {   // Exit cltool now and report error code
            std::exit(-1);
        }
        g_cmdSuccessExitAppNow = true;
    }
    if (g_commandLineOptions.gpxflashCfgSet)
    {
        if (!cltool_updateGpxFlashCfg(inertialSenseInterface, g_commandLineOptions.gpxFlashCfg))
        {   // Exit cltool now and report error code
            std::exit(-2);
        }
        g_cmdSuccessExitAppNow = true;
    }
    if (g_commandLineOptions.imxCalUploadFile.size() > 0)
    {
        if (!inertialSenseInterface.UploadImxCalibrationFromFile(g_commandLineOptions.imxCalUploadFile))
        {   // Exit cltool now and report error code
            std::exit(-3);
        }
        g_cmdSuccessExitAppNow = true;
    }

    if (g_cmdSuccessExitAppNow)
    {   // Exit cltool now and report success code.  Return false to tell cltool to close.
        return false;
    }

    return true;
}

std::vector<ISBootloader::cISBootloaderBase*> firmwareProgressContexts;

is_operation_result bootloadUpdateCallback(const std::any& obj, float percent, const std::string& stepName, int stepNo, int totalSteps);
is_operation_result bootloadVerifyCallback(const std::any& obj, float percent, const std::string& stepName, int stepNo, int totalSteps);

static int cltool_updateFirmware()
{
    // [BOOTLOADER INSTRUCTION] Update firmware
    if (g_commandLineOptions.updateBootloaderFilename.size() > 0)
    {
        cout << "Checking bootloader firmware:  " << g_commandLineOptions.updateBootloaderFilename << endl;
    }
    cout << "Updating application firmware: " << g_commandLineOptions.updateAppFirmwareFilename << endl;

    firmwareProgressContexts.clear();

    // Drive the legacy (ISv1) updater directly, passing EVERY explicitly-requested target in ONE call.
    //
    // ONE call, not one per target. cISBootloaderThread runs one worker per port per phase, so handing it
    // the full target list updates N devices CONCURRENTLY; serialising the calls would make an N-device
    // update take N times as long. It would also age the target list -- names are captured once, so a
    // device that re-enumerates while an earlier target is being flashed would then be looked for under a
    // port that no longer exists. One pass means one discovery window.
    //
    // The targets are established HERE and the updater treats them as an inclusion set rather than
    // re-expanding them to every enumerable port, so `-c <one device>` stays one device. update() reports
    // partial failure, which it must, since batching removes any per-target accounting here.
    std::vector<std::string> targets;
    if (g_commandLineOptions.comPort == "*")
        SerialPortFactory::getComPorts(targets);
    else
        splitString(g_commandLineOptions.comPort, ',', targets);

    if (targets.empty())
    {
        cout << "No target ports to update." << endl;
        return -1;
    }

    // The ISv1 updater opens each target's port itself, and reopens it from phase to phase, so there is no
    // port handle to annotate and each reopen drops the annotation. Name the slot instead, and restate it
    // for as long as the update runs.
    std::atomic<bool> updating{true};
    std::thread relayAnnotator;
    if (g_commandLineOptions.useRelay) {
        cltoolWarmRelayDiscovery();
        relayAnnotator = std::thread([&updating, targets]() {
            const cltool_relay_identity_t id = cltoolRelayIdentity(true);
            while (updating.load()) {
                for (const auto& target : targets)
                    RelayPortFactory::getInstance().annotatePort(target, id.name, id.purpose, id.priority, id.link);
                for (int i = 0; (i < 10) && updating.load(); i++)
                    SLEEP_MS(100);
            }
        });
    }

    ISBootloader::firmwares_t files;
    files.fw_uINS_3.path = g_commandLineOptions.updateAppFirmwareFilename;
    files.bl_uINS_3.path = g_commandLineOptions.updateBootloaderFilename;
    files.fw_IMX_5.path  = g_commandLineOptions.updateAppFirmwareFilename;
    files.bl_IMX_5.path  = g_commandLineOptions.updateBootloaderFilename;
    files.fw_EVB_2.path  = g_commandLineOptions.updateAppFirmwareFilename;
    files.bl_EVB_2.path  = g_commandLineOptions.updateBootloaderFilename;

    fwUpdate::pfnProgressCb verifyCb = (g_commandLineOptions.bootloaderVerify ? bootloadVerifyCallback : (fwUpdate::pfnProgressCb)0);

    std::vector<cISBootloaderThread::confirm_bootload_t> confirm_device_list;
    int result = 0;

    if (!cISBootloaderThread::set_mode_and_check_devices(targets, g_commandLineOptions.baudRate, files,
            bootloadUpdateCallback, verifyCb, cltool_bootloadUpdateInfo, cltool_firmwareUpdateWaiter,
            &confirm_device_list))
    {   // Error, or no updatable device on any requested target
        std::string targetList;
        joinStrings(targets, ',', targetList);
        cout << "No updatable device found on: " << targetList << endl;
        result = -1;
    }
    else if (cISBootloaderThread::update(targets, g_commandLineOptions.forceBootloaderUpdate,
                g_commandLineOptions.baudRate, files, bootloadUpdateCallback, verifyCb,
                cltool_bootloadUpdateInfo, cltool_firmwareUpdateWaiter) != IS_OP_OK)
    {   // update() reports per-device status and counts itself, and now returns non-OK for a partial
        // failure as well as a total one, so there is nothing to re-derive here.
        result = -1;
    }

    updating.store(false);
    if (relayAnnotator.joinable())
        relayAnnotator.join();

    printf("\n\r");
#if !PLATFORM_IS_WINDOWS
    fputs("\e[?25h", stdout);    // Turn cursor back on
#endif

    return result;
}

std::mutex print_mutex;

void printProgress()
{
    print_mutex.lock();

    int divisor = 0;
    float total = 0.0f;

    cISBootloaderThread::m_ctx_mutex.lock();

    for (size_t i = 0; i < cISBootloaderThread::ctx.size(); i++)
    {
        if (cISBootloaderThread::ctx[i] && cISBootloaderThread::ctx[i]->m_use_progress)
        {
            divisor++;

            if (!cISBootloaderThread::ctx[i]->m_verify)
            {
                total += cISBootloaderThread::ctx[i]->m_update_progress;
            }
            else
            {
                total += cISBootloaderThread::ctx[i]->m_update_progress * 0.5f;
                total += cISBootloaderThread::ctx[i]->m_verify_progress * 0.5f;
            }
        }
    }

    cISBootloaderThread::m_ctx_mutex.unlock();

    if (divisor)
    {
        total /= divisor;
        int display = (int)(total * 100);

        // Print progress in condensed format.
        static int displayLast = 0;
#define DISPLAY_RES    5
        if (display == displayLast && display!=0)
        {
            printf("%d%% ", display);
            if (display == 100)
                printf("\r\n");
        }
        fflush(stdout);

        while (display < displayLast)
        {   // Decrement
            displayLast -= DISPLAY_RES;
        }
        while (display >= displayLast)
        {   // Increment
            displayLast += DISPLAY_RES;
        }
    }

    print_mutex.unlock();
}

is_operation_result bootloadUpdateCallback(const std::any& obj, float percent, const std::string& stepName, int stepNo, int totalSteps)
{
    static std::string lastMsg;
    std::string msg;
    if (!stepName.empty()) msg += stepName;
    if (stepNo || totalSteps) msg += utils::string_format(" (%d of %d)", stepNo, totalSteps);
    if (percent != 0.0f) msg += utils::string_format(" : %d %%%%", (int)(percent * 100));
    if (!msg.empty() && msg.compare(lastMsg))
        cltool_firmwareUpdateInfo(obj, IS_LOG_LEVEL_MORE_INFO, msg.c_str());

    if (!msg.empty()) lastMsg = msg;
    return g_killThreadsNow ? IS_OP_CANCELLED : IS_OP_OK;
}

is_operation_result bootloadVerifyCallback(const std::any& obj, float percent, const std::string& stepName, int stepNo, int totalSteps)
{
    static std::string lastMsg;
    std::string msg;
    if (!stepName.empty()) msg += stepName;
    if (stepNo || totalSteps) msg += utils::string_format(" %d of %d)", stepNo, totalSteps);
    if (percent != 0.0f) msg += utils::string_format(" : %d %%%%", (int)(percent * 100));
    if (!msg.empty() && msg.compare(lastMsg))
        cltool_firmwareUpdateInfo(obj, IS_LOG_LEVEL_MORE_INFO, msg.c_str());

    lastMsg = msg;
    return g_killThreadsNow ? IS_OP_CANCELLED : IS_OP_OK;
}

void cltool_bootloadUpdateInfo(const std::any& obj, eLogLevel level, const char* str, ...)
{
    if (level > g_commandLineOptions.verboseLevel)
        return;

    static char buffer[256];
    print_mutex.lock();

    va_list ap;
    va_start(ap, str);
    vsnprintf(buffer, sizeof(buffer) - 1, str, ap);
    va_end(ap);

    ISBootloader::cISBootloaderBase* isblPtr = NULL;
    ISFirmwareUpdater* fwPtr = NULL;
    if (obj.has_value()) {
        try {
            isblPtr = std::any_cast<ISBootloader::cISBootloaderBase *>(obj);
        } catch (const std::bad_any_cast &e) {
            try {
                fwPtr = std::any_cast<ISFirmwareUpdater *>(obj);
            } catch (const std::bad_any_cast &e) {
                // std::cout << "EXCEPTION >> " << e.what() << ": " << obj.type().name() << '\n';
            }
        }
    }

    if ((isblPtr == NULL) && (fwPtr == NULL))
    {
        cout << buffer << endl;
        print_mutex.unlock();
        return;
    }

    if (isblPtr) {
        if ((isblPtr->m_sn != 0) && (isblPtr->m_sn != -1) && (isblPtr->m_port_name.size() != 0)) {
            printf("    | %s (%s):", isblPtr->m_port_name.c_str(), utils::serialNumberToString(isblPtr->m_sn).c_str());
        } else if ((isblPtr->m_sn != 0) && (isblPtr->m_sn != -1)) {
            printf("    | (%s):", utils::serialNumberToString(isblPtr->m_sn).c_str());
        } else if (isblPtr->m_port_name.size() != 0) {
            printf("    | %s:", isblPtr->m_port_name.c_str());
        } else {
            printf("    | SN?:");
        }
    }

    if (buffer[0])
        printf(" %s", buffer);

    cout << std::endl;
    print_mutex.unlock();
}

/**
 * @brief The wall-clock stamp prefixed to a firmware-update line on the CONSOLE only.
 *
 * Bracketed and shaped like msg_logger's, so there is one timestamp style to recognise rather than
 * several -- which matters to anything wrapping this output, since a wrapper that adds its own can
 * then strip a leading one it knows the shape of. No date: this is a live progress stream, and the
 * date is the same for every line of it.
 *
 * @return "[HH:MM:SS.mmm] "
 */
static std::string consoleTimestamp()
{
    return "[" + utils::getCurrentTimestamp(utils::TIMESTAMP_TIME | utils::TIMESTAMP_MILLIS) + "] ";
}

void cltool_firmwareUpdateInfo(const std::any& obj, eLogLevel level, const char* str, ...)
{
    print_mutex.lock();
    std::string msgOut;

    static char buffer[256];
    memset(buffer, 0, sizeof(buffer));
    if (str) {
        va_list ap;
        va_start(ap, str);
        vsnprintf(buffer, sizeof(buffer) - 1, str, ap);
        va_end(ap);
    }

    ISBootloader::cISBootloaderBase* isblPtr = NULL;
    ISFirmwareUpdater* fwPtr = NULL;
    if (obj.has_value()) {
        try {
            isblPtr = std::any_cast<ISBootloader::cISBootloaderBase *>(obj);
        } catch (const std::bad_any_cast &e) {
            try {
                fwPtr = std::any_cast<ISFirmwareUpdater *>(obj);
            } catch (const std::bad_any_cast &e) {
                // std::cout << "EXCEPTION >> " << e.what() << ": " << obj.type().name() << '\n';
            }
        }
    }

    // msgOut carries NO timestamp: it goes to two sinks with different needs. The console has
    // nothing else to date a line by, so it gets one prepended below; log_msg() already writes
    // its own (msg_logger.c, static_log_timestamp()), and a second one in the message body just
    // makes every logged line carry the same instant twice.
    if ((isblPtr == NULL) && (fwPtr == NULL) && (level <= g_commandLineOptions.verboseLevel)) {
        msgOut += buffer;
        cout << consoleTimestamp() << msgOut << endl;
        log_msg(IS_LOG_FWUPDATE, level, "%s", msgOut.c_str());
    } else if (fwPtr) {
        if ((buffer[0] && (level <= g_commandLineOptions.verboseLevel)) ||  // if there is a message, always handle it if its a high log-level priority
            ((g_commandLineOptions.verboseLevel >= IS_LOG_LEVEL_MORE_INFO) && (fwPtr->getUploadStatus() == fwUpdate::IN_PROGRESS))) {
            msgOut += utils::string_format("[%s > %s]", fwPtr->device->getIdAsString().c_str(), fwPtr->getActiveTargetName());
            if (fwPtr->getUploadStatus() == fwUpdate::IN_PROGRESS) {
                int tot, num;
                float percent = fwPtr->getProgress(&num, &tot) * 100.f;
                msgOut += utils::string_format(" :: Progress %d/%d (%0.1f%%)", num, tot, percent);
            } else if (g_commandLineOptions.verboseLevel > ::IS_LOG_LEVEL_MORE_INFO) {
                // printf(" :: %s", fwCtx->fwUpdate_getSessionStatusName());
            }
            if (buffer[0])
                msgOut += utils::string_format(" :: %s", buffer);

            cout << consoleTimestamp() << msgOut << endl;
            log_msg(IS_LOG_FWUPDATE, level, "%s", msgOut.c_str());
        }
    }

    print_mutex.unlock();
}

void cltool_firmwareUpdateWaiter()
{
    printProgress();
}

static int cltool_createHost()
{
    InertialSense inertialSenseInterface({}, {&CltoolDeviceFactory::getInstance()});
    g_inertialSenseInterface = &inertialSenseInterface;
    inertialSenseInterface.setErrorHandler(cltool_errorCallback);
    inertialSenseInterface.EnableDeviceValidation(!g_commandLineOptions.disableDeviceValidation);

    if (!inertialSenseInterface.Open(g_commandLineOptions.comPort.c_str(), g_commandLineOptions.baudRate))
    {
        cout << "Failed to open serial port at " << g_commandLineOptions.comPort.c_str() << endl;
        return -1;
    }
    else if (g_commandLineOptions.imxflashCfgSet && !cltool_updateImxFlashCfg(inertialSenseInterface, g_commandLineOptions.imxFlashCfg))
    {
        cout << "Failed to update IMX flash config" << endl;
        return -1;
    }
    else if (g_commandLineOptions.gpxflashCfgSet && !cltool_updateGpxFlashCfg(inertialSenseInterface, g_commandLineOptions.gpxFlashCfg))
    {
        cout << "Failed to update GPX flash config" << endl;
        return -1;
    }

    device_handle_t srcDevice = DeviceManager::getInstance().front();
    inertialSenseInterface.StopBroadcasts();

    g_correctionOutput = std::make_shared<Rtcm3CorrectionServer>(srcDevice, g_commandLineOptions.baseConnection);
    auto listenError = g_correctionOutput->getLastListenError();
    if (listenError.first != TCP_LISTEN_CTX__NONE)
    {
        cout << "Failed to start RTCM3 correction server on " << g_commandLineOptions.baseConnection
             << " (" << tcp_listen_error_context_names[listenError.first] << ": " << strerror(listenError.second) << ")" << endl;
        return -1;
    }
    MessageStats::mul_stats_t rtcm3Stats;
    g_correctionOutput->setMessageStats(&rtcm3Stats);

    const bool prettyDisplay = (g_inertialSenseDisplay.GetDisplayMode() == cInertialSenseDisplay::DMODE_PRETTY);
    unsigned int timeSinceClearMs = 0, curTimeMs;
    while (!g_inertialSenseDisplay.ExitProgram())
    {
        curTimeMs = current_timeMs();
        g_correctionOutput->step();
        inertialSenseInterface.Update();
        bool refresh = false;
        if (prettyDisplay)
        {   // full-screen dashboard: reposition the cursor and periodically clear.  In -s/-q modes we
            // leave the cursor alone so display_server_client_status() can scroll (or suppress) cleanly.
            if (((curTimeMs - timeSinceClearMs) > 2000) || (curTimeMs < timeSinceClearMs))
            {   // Clear terminal
                g_inertialSenseDisplay.Clear();
                timeSinceClearMs = curTimeMs;
                refresh = true;
            }
            g_inertialSenseDisplay.Home();
            cout << g_inertialSenseDisplay.Hello();
            display_logger_status(&inertialSenseInterface, refresh);
        }
        display_server_client_status(true, refresh);    // handles PRETTY / SCROLL / QUIET internally
    }
    cout << "Shutting down..." << endl;

    g_correctionOutput = nullptr;
    return 0;
}


void getMemoryEvent(InertialSense& inertialSenseInterface, uint32_t addrs, const std::string& destFolder, uint8_t addrCnts, bool IMX)
{
#define EVENT_MAX_SIZE (1024 + DID_EVENT_HEADER_SIZE)
    uint8_t data[EVENT_MAX_SIZE] = { 0 };

    did_event_t event;

    event.time = 123;
    event.senderSN = 0;
    event.senderHdwId = 0;
    event.length = sizeof(did_event_memReq_t);

    did_event_memReq_t memReq;

    //comManagerRegister(DID_EVENT, 0, testtesty, 0, 0, EVENT_MAX_SIZE, 0);

    if (IMX)
        event.msgTypeID = EVENT_MSG_TYPE_ID_IMX_MEM_READ;
    else
        event.msgTypeID = EVENT_MSG_TYPE_ID_GPX_MEM_READ;

    memcpy(data, &event, DID_EVENT_HEADER_SIZE);

    // Send STPB
    inertialSenseInterface.StopBroadcasts(true);
    
    // Set DID_EVENT
    inertialSenseInterface.GetData(DID_EVENT, 0, 0, 1);

    memReq.reqAddr = addrs;
    memcpy((void*)(data + DID_EVENT_HEADER_SIZE), &memReq, _MIN(sizeof(memReq), EVENT_MAX_SIZE - DID_EVENT_HEADER_SIZE));

    // if (!port)
    inertialSenseInterface.SendData(DID_EVENT, data, DID_EVENT_HEADER_SIZE + event.length, 0);

    SLEEP_MS(100);
}

static int cltool_dataStreaming()
{
    // [C++ COMM INSTRUCTION] STEP 1: Instantiate InertialSense Class
    // Create InertialSense object, passing in data callback function pointer.
    // Build explicit port factory list — only include ISmDnsPortFactory when -use-mdns is specified
    SerialPortFactory& spf = SerialPortFactory::getInstance();
    spf.portOptions.defaultBaudRate = g_commandLineOptions.baudRate;
    spf.portOptions.defaultBlocking = false;
    TcpPortFactory& tpf = TcpPortFactory::getInstance();
    tpf.portOptions.defaultBlocking = false;

    std::vector<PortFactory*> portFactories = {&spf, &tpf};
    if (g_commandLineOptions.useMdns) {
        ISmDnsPortFactory& mdpf = ISmDnsPortFactory::getInstance();
        mdpf.portOptions.defaultBlocking = false;
        mdpf.portOptions.resolvePreference = g_commandLineOptions.mdnsResolvePreference;
        portFactories.push_back(&mdpf);
    }
    if (g_commandLineOptions.useRelay) {
        portFactories.push_back(&RelayPortFactory::getInstance());
    }

    InertialSense inertialSenseInterface(portFactories, {&CltoolDeviceFactory::getInstance()});
    g_inertialSenseInterface = &inertialSenseInterface;
    inertialSenseInterface.setErrorHandler(cltool_errorCallback);
    inertialSenseInterface.EnableDeviceValidation(!g_commandLineOptions.disableDeviceValidation);

    // Pre-warm mDNS cache so network devices are discoverable when Open() calls discoverPorts()
    if (g_commandLineOptions.useMdns) {
        printf("Discovering mDNS devices...\n");
        uint32_t deadline = current_timeMs() + 3000;
        while (current_timeMs() < deadline) {
            ISmDnsPortFactory::tick();
            SLEEP_MS(50);
        }
    }

    // Pre-warm relay discovery: add/enable relay host(s) and pump tick() to populate the cache
    if (g_commandLineOptions.useRelay) {
        cltoolWarmRelayDiscovery();

        // -use-relay-list is a "print and exit" mode — skip device open.
        if (g_commandLineOptions.useRelayList) {
            return 0;
        }
    }

    // [C++ COMM INSTRUCTION] STEP 2: Open the requested port and validate a device
    if (!inertialSenseInterface.Open(g_commandLineOptions.comPort.c_str(), g_commandLineOptions.baudRate, g_commandLineOptions.disableBroadcastsOnClose, g_commandLineOptions.filterHdwType))
    {
        // InertialSense::Open returns false for several distinct reasons that the
        // original "Failed to open serial port at <url>" message conflated:
        //   (a) the URL didn't match any registered PortFactory — PortManager is empty;
        //   (b) a factory matched but the port couldn't actually be opened (access
        //       denied, port held by another process, TCP refused, DNS failed); or
        //   (c) the port opened fine, but no device responded to discovery in time.
        // For comPort = '*' or a comma-separated list, summarizing as a single
        // outcome is unhelpful — different ports can fail for different reasons.
        // Enumerate per-port state from PortManager so the user sees the OS-level
        // error code (perror, populated by tcpPort/serialPort drivers from errno)
        // and the validate/open status of each port that was discovered.
        if (PortManager::getInstance().empty())
        {
            cout << "Could not find a recognizable port for '" << g_commandLineOptions.comPort.c_str()
                 << "' (no PortFactory matched)." << endl;
        }
        else
        {
            cout << "Could not establish a device connection for '" << g_commandLineOptions.comPort.c_str()
                 << "':" << endl;
            DeviceManager& dm = DeviceManager::getInstance();
            for (auto port : PortManager::getInstance().locked_range())
            {
                if (!port) continue;
                const char* name = portName(port);
                uint16_t err = portError(port);
                bool opened = portIsOpened(port);
                bool valid = portIsValid(port);
                bool hasDevice = (dm.getDevice(port) != nullptr);

                cout << "  " << (name ? name : "<unnamed>") << ": ";
                if (hasDevice) {
                    cout << "device validated (this port is OK)";
                } else if (err != 0) {
                    cout << "port error (" << (int)(int16_t)err << ": " << strerror((int)(int16_t)err) << ")";
                } else if (!valid) {
                    cout << "port invalidated";
                } else if (!opened) {
                    cout << "port could not be opened";
                } else {
                    cout << "port opened but device did not respond to discovery";
                }
                // A relay slot accepts a second client and then closes it, so a held device looks like
                // one that will not answer. Say who holds it.
                RelayPortFactory::RelayDeviceStatus relayDev;
                if (!hasDevice && name && RelayPortFactory::getInstance().getRelayDevice(name, relayDev)) {
                    std::string holder = RelayPortFactory::describeHolder(relayDev);
                    if (!holder.empty())
                        cout << " -- " << holder;
                }
                cout << endl;
            }
        }
        // Not EXIT_CODE_INVALID_COMMAND_LINE (-1): the command line was fine, and that code also prints the help hint.
        return EXIT_CODE_FAILED_TO_SETUP_COMMUNICATIONS;
    }

    // A relay announces each device's identity, so discovery can register a device from that
    // announcement without opening its port. Everything below talks to the device, so open it now.
    if (g_commandLineOptions.useRelay && !g_commandLineOptions.list_devices) {
        for (auto device : inertialSenseInterface.getDevices()) {
            if (!device || !device->port)
                continue;
            g_relayPortNames.insert(device->getPortName());
            if (portIsOpened(device->port))
                continue;
            if (!device->connect()) {
                cerr << "Unable to open " << device->getPortName() << " for " << device->getIdAsString() << endl;
                continue;
            }
            // What InertialSense::Open() does for a device whose port it opened itself.
            device->GetData(DID_SYS_PARAMS);
            device->GetData(DID_FLASH_CONFIG);
            device->GetData(DID_GPX_FLASH_CFG);
            device->GetData(DID_GPX_STATUS);
            device->WaitForImxFlashCfgSynced();
        }
    }

    // With validation off, Open() binds a device to every port it finds but opens none of them (validation is what
    // normally opens a port), so open them here.  connect() without revalidating sends nothing to the device.  This
    // runs after the relay loop so relay devices keep the handling above.
    if (g_commandLineOptions.disableDeviceValidation) {
        bool anyConnected = false;
        for (auto device : inertialSenseInterface.getDevices()) {
            if (!device)
                continue;
            if (portIsOpened(device->port)) {
                anyConnected = true;
                continue;
            }
            if (g_relayPortNames.count(device->getPortName()))
                continue;   // the relay loop already tried this one and reported it
            if (device->connect())
                anyConnected = true;
            else
                cerr << "Unable to open " << device->getPortName() << endl;
        }
        if (!anyConnected)
            return EXIT_CODE_FAILED_TO_SETUP_COMMUNICATIONS;
    }

    if (g_commandLineOptions.list_devices) {
        /**
         * List discovered devices and exit
         */
        struct nat_cmp {
            bool operator()(const std::string& s1, const std::string& s2) const {
                return (utils::natcmp(s1, s2) <= 0);
            }
        };
        std::map<std::string, std::string, nat_cmp> portDevices;
        for (auto device : inertialSenseInterface.getDevices()) {
            if (ENCODE_DEV_INFO_TO_HDW_ID(device->devInfo) != 0) {
                std::string pName(portName(device->port));
                portDevices[pName] = "" + device->getName() + " " + device->getFirmwareInfo(1);
            }
        }
        for (auto i : portDevices) {
            printf("%s --> %s\n", i.first.c_str(), i.second.c_str());
        }
        return 0;
    }

    int exitCode = EXIT_CODE_SUCCESS;

    // Bootloader-state guard: if any of the connected devices is sitting in
    // HDW_STATE_BOOTLOADER, the data-streaming, NMEA, and DID flows below will all
    // hang indefinitely — bootloaders don't speak DID/NMEA. The exception is the
    // firmware-update path itself (which exists to recover this state); only block
    // when we're NOT about to update firmware. Provide a clear, actionable message
    // so the user doesn't sit watching "Tx 0, Rx 0".
    const bool isFwUpdateRun =
        (g_commandLineOptions.updateFirmwareTarget != fwUpdate::TARGET_HOST &&
         !g_commandLineOptions.fwUpdateCmds.empty()) ||
        (g_commandLineOptions.updateFirmwareTarget == fwUpdate::TARGET_HOST &&
         !g_commandLineOptions.updateAppFirmwareFilename.empty());
    if (!isFwUpdateRun) {
        for (auto device : inertialSenseInterface.getDevices()) {
            if (device && device->devInfo.hdwRunState == HDW_STATE_BOOTLOADER) {
                cout << "Device " << device->getIdAsString()
                     << " is in BOOTLOADER mode and will not respond to data, NMEA, or DID requests." << endl
                     << "  Reboot the device, or run a firmware update (-uf, -ufpkg, -uf-cmd) to recover." << endl;
                return EXIT_CODE_DEVICE_DISCONNECTED;
            }
        }
    }

    cltoolAnnotateRelayPorts(inertialSenseInterface);

    // [C++ COMM INSTRUCTION] STEP 3: Enable data broadcasting
    if (cltool_setupCommunications(inertialSenseInterface))
    {
        if (g_commandLineOptions.displayMode == cInertialSenseDisplay::DMODE_RAW_PARSE) {
            g_inertialSenseDisplay.showRawData(true);
        }

        // [LOGGER INSTRUCTION] Setup and start data logger
        if (!g_commandLineOptions.nmeaRx && !cltool_setupLogger(inertialSenseInterface))
        {
            cout << "Failed to setup logger!" << endl;
            // No need to Close() the InertialSense class interface; It will be closed when destroyed.
            return -1;
        }

        try
        {
            if ((g_commandLineOptions.updateFirmwareTarget != fwUpdate::TARGET_HOST) && !g_commandLineOptions.fwUpdateCmds.empty()) {
                // Inject policy override commands before the firmware update commands
                if (!g_commandLineOptions.fwPolicyOverrides.empty()) {
                    std::vector<std::string> combined;
                    for (auto& po : g_commandLineOptions.fwPolicyOverrides) {
                        auto colonPos = po.find(':');
                        if (colonPos != std::string::npos) {
                            // pattern-specific: "skip:GNSS" → "policy=skip,target=GNSS"
                            combined.push_back("policy=" + po.substr(0, colonPos) + ",target=" + po.substr(colonPos + 1));
                        } else {
                            // default: "force" → "policy=force"
                            combined.push_back("policy=" + po);
                        }
                    }
                    combined.insert(combined.end(), g_commandLineOptions.fwUpdateCmds.begin(), g_commandLineOptions.fwUpdateCmds.end());
                    g_commandLineOptions.fwUpdateCmds = combined;
                }

                if (inertialSenseInterface.updateFirmware(
                        g_commandLineOptions.updateFirmwareTarget,
                        g_commandLineOptions.fwUpdateCmds,
                        cltool_firmwareUpdateInfo,
                        cltool_firmwareUpdateWaiter
              ) != IS_OP_OK) {
                    // No need to Close() the InertialSense class interface; It will be closed when destroyed.
                    return -1;
                };
            }

            if (g_commandLineOptions.evFCont.sendEVF)
                inertialSenseInterface.SetEventFilter(g_commandLineOptions.evFCont.dest, 
                    g_commandLineOptions.evFCont.evFilter.eventMask.msgTypeIdMask,  
                    g_commandLineOptions.evFCont.evFilter.portMask,
                    g_commandLineOptions.evFCont.evFilter.eventMask.priorityLevel);

            // before we start, if we are doing a run-once, set a default runDurationMs, so we don't hang indefinitely
            if (g_commandLineOptions.outputOnceDid.size() && !g_commandLineOptions.runDurationMs)
                g_commandLineOptions.runDurationMs = 10000; // 10 second timeout, if none is specified

            // Main loop. Could be in separate thread if desired.
            uint32_t startTimeMs = current_uptimeMs();     // monotonic and wrap-safe, unlike current_timeMs()
            uint32_t requestDataSetsTimeMs = 0;

            // yield to allow comms
            SLEEP_MS(1);

            uint8_t loopCnt = 0;
            uint32_t nextPortCheck = current_timeMs() + 1000;

            // [C++ COMM INSTRUCTION] STEP 4: Read data
            while (!g_inertialSenseDisplay.ExitProgram() && (!g_commandLineOptions.runDurationMs || ((current_uptimeMs() - startTimeMs) < g_commandLineOptions.runDurationMs)))
            {
                // Re-discover ONLY the originally-specified port(s), not every port the
                // relay/mDNS factories know about. Default `discoverPorts()` uses pattern
                // "(.+)" which matches all known URLs — for a -ufpkg run targeting a single
                // TCP/relay device, that opened TCP sockets to every device the relay
                // exposed (16+ on a fixture testbed) and held them for the duration of the
                // run, blocking concurrent clients (the bridgeboard enforces "one client
                // per port"). Passing the resolved comPort scopes the periodic check to
                // the target we actually care about.
                if ((g_commandLineOptions.updateFirmwareTarget != fwUpdate::TARGET_HOST) && (current_timeMs() > nextPortCheck)) {
                    PortManager::getInstance().discoverPorts(utils::globToRegex(cltoolResolvePortAliases(g_commandLineOptions.comPort)));
                    nextPortCheck = current_timeMs() + 1500;
                }

                if (!inertialSenseInterface.Update())
                {   // device disconnected, exit
                    cltoolReportRelayHolders();
                    exitCode = EXIT_CODE_DEVICE_DISCONNECTED;
                    break;
                }

                cltoolAnnotateRelayPorts(inertialSenseInterface);

                if (g_correctionInput && (g_correctionInput->step() < 0)) {
                    // The NTRIP service cannot report a refusal from its constructor, so the reason (rejected
                    // credentials, unknown mount point) is only available here, once the service has given up.
                    if (auto ntrip = std::dynamic_pointer_cast<NtripCorrectionService>(g_correctionInput)) {
                        if (!ntrip->getLastResultString().empty()) cerr << "NTRIP: " << ntrip->getLastResultString() << endl;
                    }
                    exitCode = EXIT_CODE_DEVICE_DISCONNECTED;
                    break;
                }

                g_inertialSenseDisplay.GetKeyboardInput();

                if (g_inertialSenseDisplay.UploadNeeded())
                {
                    cInertialSenseDisplay::edit_data_t *edata = g_inertialSenseDisplay.EditData();
                    inertialSenseInterface.SendData(edata->did, edata->data, edata->info.elementSize, edata->info.offset + edata->selectionArrayIdx*edata->info.elementSize);
                }

                // If updating firmware, and all devices have finished, Exit
                if (g_commandLineOptions.updateFirmwareTarget != fwUpdate::TARGET_HOST) {
                    if (inertialSenseInterface.isFirmwareUpdateFinished()) {
                        exitCode = inertialSenseInterface.isFirmwareUpdateSuccessful() ? EXIT_CODE_SUCCESS : EXIT_CODE_FIRMWARE_UPDATE_FAILED;
                        break;
                    }
                } else {  // Only print the usual output if we AREN'T updating firmware...
                    bool refreshDisplay = g_inertialSenseDisplay.PrintData();

                    // Collect and print summary list of client messages received
                    display_logger_status(&inertialSenseInterface, refreshDisplay);
                    display_server_client_status(false, refreshDisplay);
                }

                if ((current_timeMs() - requestDataSetsTimeMs) > 1000) {
                    // Re-request data every 1s
                    requestDataSetsTimeMs = current_timeMs();
                    cltool_requestDataSets(inertialSenseInterface, g_commandLineOptions.datasets);
                }

                if (g_commandLineOptions.evMCont.sendEVM && loopCnt < 10)
                {
                    getMemoryEvent(inertialSenseInterface, g_commandLineOptions.evMCont.Addrs[loopCnt],
                        g_commandLineOptions.evMCont.outDir.c_str(),
                        g_commandLineOptions.evMCont.addrCnt,
                        g_commandLineOptions.evMCont.IMX);
                    loopCnt++;
                }

                // Prevent processor overload
                SLEEP_MS(1);
            }
 
            // Re-check device-level fwUpdate errors before reporting status. The earlier
            // exitCode at line ~1219 captures the state when the loop saw isFirmwareUpdateFinished(),
            // but additional CMD_ERROR statuses can land between then and now. Without this check
            // we'd print "Firmware update successful!" and then "Exit Status: -5" — contradictory.
            if ((g_commandLineOptions.updateFirmwareTarget != fwUpdate::TARGET_HOST) && g_commandLineOptions.updateAppFirmwareFilename.empty()) {
                for (auto device : inertialSenseInterface.getDevices()) {
                    if (device->fwUpdateState.hasErrors) {
                        exitCode = EXIT_CODE_FIRMWARE_UPDATE_FAILED;
                        break;
                    }
                }
            }

            // Only report firmware update status if a firmware update was actually initiated.
            if (g_commandLineOptions.updateFirmwareTarget != fwUpdate::TARGET_HOST && !g_commandLineOptions.fwUpdateCmds.empty())
            {
                if (exitCode == EXIT_CODE_SUCCESS)
                {
                    printf("Firmware update successful!\n");
                }
                else
                {
                    printf("Firmware update failed w/ exit code %d: %s\n", exitCode, getExitCodeDescription(exitCode));
                }
            }
       }
        // An escaped exception is a FAILURE, and it has to say what it was.
        //
        // Report the exception type and message, and set a failure exit code. A caller -- or a
        // manufacturing fixture -- must be able to tell an aborted run from a successful one without
        // attaching a debugger.
        catch (const std::exception& e)
        {
            cout << "Unhandled exception (" << typeid(e).name() << "): " << e.what() << endl;
            if (exitCode == EXIT_CODE_SUCCESS)
                exitCode = EXIT_CODE_FIRMWARE_UPDATE_FAILED;
        }
        catch (...)
        {
            cout << "Unknown exception (not derived from std::exception)..." << endl;
            if (exitCode == EXIT_CODE_SUCCESS)
                exitCode = EXIT_CODE_FIRMWARE_UPDATE_FAILED;
        }
    }
    else
    {   if (g_cmdSuccessExitAppNow)
        {   // Exit cltool now and report success code
            return EXIT_CODE_SUCCESS;
        }

        // Exit Failed to setup communications
        cout << "Failed to setup communications!" << endl;
        exitCode = EXIT_CODE_FAILED_TO_SETUP_COMMUNICATIONS;
    }

    return exitCode;
}

static void sigint_cb(int sig)
{
    g_killThreadsNow = true;
    cltool_bootloadUpdateInfo(NULL, IS_LOG_LEVEL_ERROR, "Update cancelled, killing threads and exiting...");
    signal(SIGINT, SIG_DFL);
}

/**
 * Discovers all available devices and resolves the target device ID to a port name.
 * On success, sets g_commandLineOptions.comPort to the resolved port and returns true.
 */
static bool cltool_resolveDeviceTarget()
{
    uint64_t targetId = g_commandLineOptions.targetDeviceId;
    uint32_t serialNo = (uint32_t)(targetId & 0xFFFFFFFFFFFF);
    is_hardware_t hdwId = (is_hardware_t)(targetId >> 48);

    // Build port factories identically to cltool_dataStreaming()
    SerialPortFactory& spf = SerialPortFactory::getInstance();
    spf.portOptions.defaultBaudRate = g_commandLineOptions.baudRate;
    spf.portOptions.defaultBlocking = false;
    TcpPortFactory& tpf = TcpPortFactory::getInstance();
    tpf.portOptions.defaultBlocking = false;

    std::vector<PortFactory*> portFactories = {&spf, &tpf};
    if (g_commandLineOptions.useMdns) {
        ISmDnsPortFactory& mdpf = ISmDnsPortFactory::getInstance();
        mdpf.portOptions.defaultBlocking = false;
        mdpf.portOptions.resolvePreference = g_commandLineOptions.mdnsResolvePreference;
        portFactories.push_back(&mdpf);
    }
    if (g_commandLineOptions.useRelay) {
        portFactories.push_back(&RelayPortFactory::getInstance());
    }

    {
        InertialSense is(portFactories, {&CltoolDeviceFactory::getInstance()});
        is.EnableDeviceValidation(true);

        // Pre-warm mDNS cache if needed
        if (g_commandLineOptions.useMdns) {
            printf("Discovering mDNS devices...\n");
            uint32_t deadline = current_timeMs() + 3000;
            while (current_timeMs() < deadline) {
                ISmDnsPortFactory::tick();
                SLEEP_MS(50);
            }
        }

        // Pre-warm relay discovery if needed (shared warmup + enable logic)
        if (g_commandLineOptions.useRelay) {
            cltoolWarmRelayDiscovery();
        }

        // Discover all devices using wildcard
        if (!is.Open("*", g_commandLineOptions.baudRate)) {
            printf("Failed to discover any devices.\n");
            return false;
        }

        // Search for matching device
        DeviceManager& dm = DeviceManager::getInstance();
        device_handle_t target = dm.getDevice(serialNo, hdwId);
        if (target) {
            g_commandLineOptions.comPort = target->getPortName();
            g_commandLineOptions.useMdns = false;   // Resolved to a concrete port URL; mDNS no longer needed
            printf("Resolved %s to %s\n", target->getIdAsString().c_str(), g_commandLineOptions.comPort.c_str());
        } else {
            printf("Device not found. Discovered devices:\n");
            for (auto& dev : dm) {
                printf("  %s --> %s\n", dev->getPortName().c_str(), dev->getIdAsString().c_str());
            }
            return false;
        }
    }   // InertialSense destructor closes all connections

    // Clear singleton state so the subsequent Open() starts fresh
    DeviceManager::getInstance().clear(true);
    PortManager::getInstance().clear();
    PortManager::getInstance().clearPortFactories();
    DeviceManager::getInstance().clearDeviceFactories();

    return true;
}

static int inertialSenseMain()
{
    g_inertialSenseDisplay.SetDisplayMode((cInertialSenseDisplay::eDisplayMode)g_commandLineOptions.displayMode);
    g_inertialSenseDisplay.SetKeyboardNonBlocking();
    // g_inertialSenseDisplay.Clear();     // clear display

    // Resolve -sn target to a port name before any other operations
    if (g_commandLineOptions.targetDeviceId != 0) {
        if (!cltool_resolveDeviceTarget()) {
            return EXIT_CODE_NO_DEVICES_FOUND;
        }
    }

    // if replay data log specified on command line, do that now and return
    if (g_commandLineOptions.replayDataLog)
    {
        // [REPLAY INSTRUCTION] 1.) Replay data log
        return cltool_replayDataLog() ? EXIT_CODE_SUCCESS : EXIT_CODE_INVALID_COMMAND_LINE;
    }

    // if event parsing return after completeing
    else if (g_commandLineOptions.evOCont.extractEv)
    {
        return cltool_extractEventData();
    }

    // if app firmware was specified on the command line, do that now and return
    else if ((g_commandLineOptions.updateFirmwareTarget == fwUpdate::TARGET_HOST) && (g_commandLineOptions.updateAppFirmwareFilename.length() != 0))
    {
        // FIXME: {{ DEPRECATED }} -- This is the legacy update method (still required by the uINS3 and IMX-5, but will go away with the IMX-6)

        // Set up signal handler for SIGINT too prevent ctrl+c from interrupting the update and still allowing cleanup
        signal(SIGINT, sigint_cb);
        
        return cltool_updateFirmware();
    }
    else if (g_commandLineOptions.updateBootloaderFilename.length() != 0)
    {
        cout << "option -uf [FILENAME] must be used with option -ub [FILENAME] " << endl;
        return EXIT_CODE_INVALID_COMMAND_LINE;
    }
        // if host was specified on the command line, create a tcp server
    else if (g_commandLineOptions.baseConnection.length() != 0)
    {
        return cltool_createHost();
    }
    else
    {   // open the device, start streaming data and logging if needed
        return cltool_dataStreaming();
    }

    return 0;
}


int main(int argc, char* argv[])
{

    // IS_LOG_OUTPUT(stdout);
    // IS_SET_LOG_LEVEL(IS_LOG_LEVEL_MORE_DEBUG);

    for (int i = 1; i < argc; i++)
        g_commandLineText += (i > 1 ? " " : "") + std::string(argv[i]);

    // Parse command line options
    if (!cltool_parseCommandLine(argc, argv))
    {   // parsing failed
        g_inertialSenseDisplay.ShutDown();
        return EXIT_CODE_PARSE_COMMAND_LINE_FAILED;
    }

    g_inertialSenseDisplay.setOutputOnceDid(g_commandLineOptions.outputOnceDid);

    // InertialSense class example using command line options
    int exitCode = inertialSenseMain();
    if (exitCode == EXIT_CODE_INVALID_COMMAND_LINE)
    {
        cltool_outputHelp();

        // Pause so user can read error
        SLEEP_MS(2000);
    }

    g_inertialSenseDisplay.ShutDown();

    // Display exit status
    if (exitCode != EXIT_CODE_SUCCESS)
    {
        fprintf(stderr, "Exit Status: %d - %s\n", exitCode, getExitCodeDescription(exitCode));
    }

    return exitCode;
}
