/*
MIT LICENSE

Copyright 2014-2018 Inertial Sense, Inc. - http://inertialsense.com

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files(the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions :

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

#include <stdio.h>
#include <string>
#include <memory>

// STEP 1: Add Includes
// Change these include paths to the correct paths for your project
#include "../../src/PortManager.h"
#include "../../src/DeviceManager.h"
#include "../../src/ISDevice.h"
#include "../../src/NtripCorrectionService.h"

// STEP 2:   Extend ISDevice to implement our capability, and specifically
//  override onIsbDataHandler() to parse the data we are interested in.
//  Technically, this is optional, but it simplifies the design by allowing
//  us to override onIsbDataHandler() to do our own processing.
class NtripRover : public ISDevice {

public:
    std::string ntripUrl;
    NtripCorrectionService ntrip;
    gnss_pos_t       gps = {};
    gnss_rtk_rel_t   rel = {};
    double lastImxUptime = 0;
    double lastGpxUptime = 0;
    bool ntripStarted = false;          // true once the initial ntrip.connect() has been attempted
    bool ntripWasConnected = false;
    std::string lastNtripMsg;           // last NTRIP status message printed (to avoid repeating it every loop)
    time_t lastNtripMsgTime = 0;

    NtripRover(const std::string& serPort, const std::string& ntrip_url) : ISDevice(), ntripUrl(ntrip_url) {
        // bind to the physical serial port (hardware) and assign to the device
        assignPort(SerialPortFactory::getInstance().bindPort(serPort, PORT_TYPE__UNKNOWN));

        // tell the NtripCorrectionService to forward the received corrections to this device's port
        ntrip.addPort(port);
    }

    ~NtripRover() override = default;

    bool configure() {
        if (!isConnected())
            return false;

        // Stop all message broadcasts from the device (in case any messaging was persistently enabled previously)
        if (StopBroadcasts(true)) {
            printf("Failed to send \"Stop Broadcasts\" request.\r\n");
            return -5;
        }

        // Enable message broadcasting
        GetData(DID_SYS_PARAMS, 0, 0, 100);         // Request SYS_PARAMS every 100 ms (SYS_PARAMS is ran on the 1ms "Maintenance Task")
        GetData(DID_GPX_STATUS, 0, 0, 100);         // Request GPX_STATUS every 100 ms (GPX_STATUS is ran on the 1ms "Maintenance Task")
        GetData(DID_GNSS1_POS, 0, 0, 1);             // Request GPS1_POS every nvm_flash_cfg_t.startupGnssDtMs * 1 period
        GetData(DID_GNSS1_RTK_POS_REL, 0, 0, 1);     // Request GPS1_RTK_POS_REL every nvm_flash_cfg_t.startupGnssDtMs * 1 period

        return true;
    }

    bool step() override {
        if ((GNSS_STATUS_FIX_MASK & gps.status) >= GNSS_STATUS_FIX_3D) {
            // Once we have a GNSS position, we can start to do NTRIP things...
            if (!ntripStarted) {
                ntripStarted = true;
                ntrip.connect(ntripUrl);    // connect once; if it fails, ntrip.step() below retries with its own backoff
            }
            ntrip.step();                   // process and forward received data; also reconnects (with backoff) if the connection is down
            reportNtripStatus();
        }

        return ISDevice::step();            // call the parent's step() function to do all the usual ISDevice functions
    }

    /**
     * Prints the NTRIP connection state when it changes, and repeats an unresolved failure at most
     * every NTRIP_REPORT_INTERVAL_S seconds, so a persistent failure is visible without flooding the console.
     */
    void reportNtripStatus() {
        static const int NTRIP_REPORT_INTERVAL_S = 10;
        time_t now = time(NULLPTR);
        if (ntrip.isConnected()) {
            if (!ntripWasConnected)
                printf("NTRIP: connected to caster\n");
            ntripWasConnected = true;
            lastNtripMsg.clear();
            return;
        }
        ntripWasConnected = false;
        const std::string& msg = ntrip.getLastResultString();
        if (!msg.empty() && ((msg != lastNtripMsg) || (now - lastNtripMsgTime >= NTRIP_REPORT_INTERVAL_S))) {
            printf("NTRIP: %s\n", msg.c_str());
            lastNtripMsg = msg;
            lastNtripMsgTime = now;
        }
    }

    int onIsbDataHandler(p_data_t* data, port_handle_t port) override {
        // printf("Received ISB message [%d]...\n", data->hdr.id);
        switch (data->hdr.id)
        {
            case DID_SYS_PARAMS:
                sysParams = *(sys_params_t*)data->ptr;
                if (lastImxUptime > sysParams.upTime) {
                    printf("IMX reset detected... \n");
                }
                lastImxUptime = sysParams.upTime;
                break;
            case DID_GPX_STATUS:
                gpxStatus = *(gpx_status_t*)data->ptr;
                if (lastGpxUptime > gpxStatus.upTime) {
                    printf("GPX reset detected... \n");
                }
                lastGpxUptime = gpxStatus.upTime;
                break;

            case DID_GNSS1_RTK_POS_REL:
                rel = *(gnss_rtk_rel_t*)data->ptr;
                break;

            case DID_GNSS1_POS:
                gps = *(gnss_pos_t*)data->ptr;

                std::string fix;
                switch (gps.status&GNSS_STATUS_FIX_MASK)
                {
                    default:                        fix = "None      ";        break;
                    case GNSS_STATUS_FIX_3D:         fix = "3D        ";        break;
                    case GNSS_STATUS_FIX_RTK_SINGLE: fix = "RTK-Single";        break;
                    case GNSS_STATUS_FIX_RTK_FLOAT:  fix = "RTK-Float ";        break;
                    case GNSS_STATUS_FIX_RTK_FIX:    fix = "RTK       ";        break;
                }

                auto stats = ntrip.getMessageStats();
                int baseMsgCount = 0;
                for (auto& [msgId, msgStats] : stats->rtcm3) {
                    baseMsgCount += msgStats.count;
                }

                printf("LL %12.9f %12.9f, hacc %4.2fm, age %3.1fs, fix-%s  %s\n",
                       gps.lla[0],
                       gps.lla[1],
                       gps.hAcc,
                       rel.differentialAge,    // time since last base message
                       fix.c_str(),
                       (gps.status&GNSS_STATUS_FLAGS_GNSS1_RTK_BASE_DATA_MISSING ? "BASE: No data" : (std::string("BASE: ")+std::to_string(baseMsgCount).c_str())).c_str()
                );

                // Forward our position via GGA every 5 seconds to the RTK base.
                static time_t lastTime;
                time_t currentTime = time(NULLPTR);
                if (abs(currentTime - lastTime) > 5)
                {   // Update every 5 seconds
                    lastTime = currentTime;
                    if ((gps.status&GNSS_STATUS_FIX_MASK) >= GNSS_STATUS_FIX_3D)
                    {   // GPS position is valid
                        ntrip.updatePosition(gps);
                        // printf("Sending position to Base: \n%s\n", std::string(rxBuf,n).c_str());
                    }
                    else
                    {
                        printf("Waiting for fix...\n");
                    }
                }
                break;
        }
        return ISDevice::onIsbDataHandler(data, port); // be sure to call the parent implementation so we don't break ISDevice functionality
    }
};

static void printUsage(const char* exeName)
{
    printf("Usage: %s <serial_port> <ntrip_url>\n", exeName);
    printf("       %s -h | --help\n\n", exeName);
    printf("Arguments:\n");
    printf("  serial_port   Serial port of the Inertial Sense device (e.g. /dev/ttyACM0, COM3)\n");
    printf("  ntrip_url     RTK base (NTRIP caster) connection string, in the form:\n");
    printf("                  ntrip://[username:password@]host:port/mountpoint\n\n");
    printf("Example:\n");
    printf("  %s /dev/ttyACM0 ntrip://myuser:mypass@192.168.1.100:7777/MOUNT\n\n", exeName);
    printf("Note: do not include angle brackets (< >) in the URL; the shell treats them as redirects.\n");
    printf("In Visual Studio IDE, set the arguments through: Project Properties -> Debugging -> Command Arguments\n");
}

int main(int argc, char* argv[])
{
    const char* exeName = (argc > 0 && argv[0]) ? argv[0] : "ISNtripRoverExample";

    for (int i = 1; i < argc; i++) {
        std::string arg(argv[i]);
        if (arg == "-h" || arg == "--help") {
            printUsage(exeName);
            return 0;
        }
    }

    if (argc != 3)
    {
        printf("Error: expected 2 arguments (serial port and NTRIP URL), but got %d.\n\n", argc - 1);
        printUsage(exeName);
        return -1;
    }

    std::string serialPort(argv[1]);
    std::string ntripUrl(argv[2]);

    if (ntripUrl.rfind("ntrip://", 0) != 0) {
        printf("Error: invalid NTRIP URL \"%s\" (must start with \"ntrip://\").\n\n", ntripUrl.c_str());
        printUsage(exeName);
        return -1;
    }

    // ISDevice uses shared_from_this(), so it must be owned by a shared_ptr (not stack-allocated)
    auto myRover = std::make_shared<NtripRover>(serialPort, ntripUrl);   // instantiate our custom ISDevice

    if (!myRover->connect()) {
        printf("Unable to connect to the specified port.\r\n");
        return -2;
    }

    myRover->configure();    // Once we're connected, we need to configure the device

    // Main loop
    while (1) {
        myRover->step();
        SLEEP_MS(1);
    }
}

