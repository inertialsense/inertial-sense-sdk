# SDK: NTRIP Rover Example Project

## Introduction
This [ISNtripRoverExample](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/6_Precision_Positioning/1_RTK_Rover_NTRIP) project demonstrates how to implement a TCP NTRIP connection to and receive corrections from an RTK base station.  This example supplies RTK corrections to the <a href="https://inertialsense.com">InertialSense</a> products using the Inertial Sense SDK.  **This example requires one Inertial Sense device with a GNSS antenna to be connected to your workstation by a serial port, and an NTRIP caster (RTK base station) that you have a connection URL, and an account if the caster needs one, for.**

## Purpose and Design
This project is constructed as both a walk-through and a template for users wishing to make a rover that receives RTK corrections over the network.  It makes use of three modules of the SDK.

One is the `ISDevice`, the C++ class that represents a single Inertial Sense device bound to a port.  The example extends it as `NtripRover`, so that it can bind to the physical serial port and override `onIsbDataHandler()` to parse the messages it is interested in.  The second is the `NtripCorrectionService`, which connects to the NTRIP caster, receives the RTCM3 corrections and forwards them to the port of the device.  It also sends the rover's position to the caster.  Finally, the `SerialPortFactory` is used to bind to the serial port given on the command line.

In this example, `main()` creates the `NtripRover` from the serial port and NTRIP URL on the command line, connects to the device, configures which messages it broadcasts, and then calls `step()` in a loop.  Once the device reports a 3D fix, the `NtripRover` starts the NTRIP connection, and the corrections received are forwarded to the device.  See this dependency (dashed) and process (solid) diagram for an overview:

```mermaid
graph TD
   A[[main]] --> B[[step loop]]
   A -.-> C(NtripRover)
   C -.-> D(ISDevice)
   C -.-> E(NtripCorrectionService)
   C -.-> F(SerialPortFactory)
   B <--> C
   E <--> G[(NTRIP caster)]
   E --> D
   %%comment
```

## Documentation Usage and Project Navigation
In the [Implementation](#implementation) section of this README, you will find a series of sub-sections called Steps, which you may follow in order.  They provide a guided tour of the project file by reference and sample.

Steps 1 and 2 correspond to commented sections in [ISNtripRoverExampleV3.cpp](./ISNtripRoverExampleV3.cpp), tagged like this:
```C++
// STEP 2:   Extend ISDevice to implement our capability, and specifically
```

The later Steps have no STEP marker in the source.  Please refer to the source file code directly and **treat the snippets in this README as orientation only**.

## Files

#### Project Files

* [ISNtripRoverExampleV3.cpp](./ISNtripRoverExampleV3.cpp)

Note these are local to this folder.

#### SDK Files

* [PortManager.h](../../../src/PortManager.h)
* [DeviceManager.h](../../../src/DeviceManager.h)
* [ISDevice.h](../../../src/ISDevice.h)
* [NtripCorrectionService.h](../../../src/NtripCorrectionService.h)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Add Includes

```C++
// Change these include paths to the correct paths for your project
#include "../../src/PortManager.h"
#include "../../src/DeviceManager.h"
#include "../../src/ISDevice.h"
#include "../../src/NtripCorrectionService.h"
```

### Step 2: Extend ISDevice

Extend `ISDevice` to bind to the physical serial port and wire up an `NtripCorrectionService` that forwards received corrections to the device's port. Overriding `onIsbDataHandler()` lets you parse the messages you care about (position, RTK status, etc.) as they arrive.

```C++
class NtripRover : public ISDevice {

public:
    std::string ntripUrl;
    NtripCorrectionService ntrip;
```

The constructor binds the port and registers it with the NTRIP service:

```C++
    NtripRover(const std::string& serPort, const std::string& ntrip_url) : ISDevice(), ntripUrl(ntrip_url) {
        // bind to the physical serial port (hardware) and assign to the device
        assignPort(SerialPortFactory::getInstance().bindPort(serPort, PORT_TYPE__UNKNOWN));

        // tell the NtripCorrectionService to forward the received corrections to this device's port
        ntrip.addPort(port);
    }
```

### Step 3: Connect and configure the device

`ISDevice` uses `shared_from_this()`, so it must be owned by a `shared_ptr` rather than allocated on the stack.

```C++
    // ISDevice uses shared_from_this(), so it must be owned by a shared_ptr (not stack-allocated)
    auto myRover = std::make_shared<NtripRover>(serialPort, ntripUrl);   // instantiate our custom ISDevice

    if (!myRover->connect()) {
        printf("Unable to connect to the specified port.\r\n");
        return -2;
    }

    myRover->configure();    // Once we're connected, we need to configure the device
```

`configure()` stops existing broadcasts and enables the messages we need (SYS_PARAMS, GPX_STATUS, GNSS1_POS, GNSS1_RTK_POS_REL):

```C++
        // Enable message broadcasting
        GetData(DID_SYS_PARAMS, 0, 0, 100);         // Request SYS_PARAMS every 100 ms (SYS_PARAMS is ran on the 1ms "Maintenance Task")
        GetData(DID_GPX_STATUS, 0, 0, 100);         // Request GPX_STATUS every 100 ms (GPX_STATUS is ran on the 1ms "Maintenance Task")
        GetData(DID_GNSS1_POS, 0, 0, 1);             // Request GPS1_POS every nvm_flash_cfg_t.startupGnssDtMs * 1 period
        GetData(DID_GNSS1_RTK_POS_REL, 0, 0, 1);     // Request GPS1_RTK_POS_REL every nvm_flash_cfg_t.startupGnssDtMs * 1 period
```

### Step 4: Connect to the RTK base (NTRIP caster)

The `NtripCorrectionService` handles the HTTP GET / basic-auth handshake and RTCM3 forwarding once a 3D fix is available.  The connection string is the second command line argument, and follows the NTRIP URL format `ntrip://[username:password@]host:port/mountpoint`.

```C++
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
```

### Step 5: Main loop

```C++
    // Main loop
    while (1) {
        myRover->step();
        SLEEP_MS(1);
    }
```

`step()` drives both the device and, once there is a 3D fix, the NTRIP correction service.

### Step 6: Handle the received data

`onIsbDataHandler()` stores the messages the device sends, prints the position and fix status when `DID_GNSS1_POS` arrives, and forwards the rover's position to the base every 5 seconds once there is a 3D fix:

```C++
                // Forward our position via GGA every 5 seconds to the RTK base.
                static time_t lastTime;
                time_t currentTime = time(NULLPTR);
                if (abs(currentTime - lastTime) > 5)
                {   // Update every 5 seconds
                    lastTime = currentTime;
                    if ((gps.status&GNSS_STATUS_FIX_MASK) >= GNSS_STATUS_FIX_3D)
                    {   // GPS position is valid
                        ntrip.updatePosition(gps);
```

See [ISNtripRoverExampleV3.cpp](./ISNtripRoverExampleV3.cpp) for the full, working example, including printing fix status/RTK stats.

## Compile & Run (Linux)

1. Install necessary dependencies
   ``` bash
   # For Debian/Ubuntu linux, install libusb-1.0-0-dev from packages
   sudo apt update && sudo apt install libusb-1.0-0-dev
   ```
2. Create build directory
   ``` bash
   cd inertial-sense-sdk/ExampleProjects/6_Precision_Positioning/1_RTK_Rover_NTRIP
   mkdir build
   ```
3. Run cmake from within build directory
   ``` bash
   cd build
   cmake ..
   ```
4. Compile using make
   ``` bash
   make
   ```
5. If necessary, add current user to the "dialout" group to read and write to the USB serial communication ports.  In some cases the Modem Manager must be disabled to prevent interference with serial communication.
   ```bash
   sudo usermod -a -G dialout $USER
   sudo usermod -a -G plugdev $USER
   sudo systemctl disable ModemManager.service && sudo systemctl stop ModemManager.service
   (reboot computer)
   ```
6. Run executable
   ``` bash
   ./ISNtripRoverExample /dev/ttyUSB0 ntrip://user:password@192.168.1.100:7777/mount
   ```
   Both arguments are required. Run with `-h` or `--help` to print the usage guide. Do not wrap URL parts in `< >` (the shell treats them as redirects).
7. View output from the application.  This is the form of what the program prints, with illustrative values.  A position line is printed each time a `DID_GNSS1_POS` message arrives, and the NTRIP status lines are printed when the connection state changes:
   ```
   Waiting for fix...
   LL  40.000000000 -111.000000000, hacc 1.20m, age 0.0s, fix-3D          BASE: No data
   NTRIP: connected to caster
   LL  40.000000000 -111.000000000, hacc 0.02m, age 1.0s, fix-RTK         BASE: 120
   ```
   The `NTRIP:` line is also printed with the caster's last result text when a connection attempt fails.  Exit the application with ctrl-c.

## Compile & Run (Windows MS Visual Studio)

1. **Open Visual Studio:** Start Microsoft Visual Studio.
2. **Open the CMake Project:**

   - Go to **File** > **Open** > **CMake...**.
   - Navigate to the folder containing your CMake project (where the **CMakeLists.txt** file is located).
   - Select the **CMakeLists.txt** file and click **Open**.

3. **Build the Project:** (F7)

4. **Run the Executable:** run `ISNtripRoverExample.exe` from the build output folder, passing the COM port and NTRIP URL as arguments, for example `ISNtripRoverExample.exe COM3 ntrip://user:password@192.168.1.100:7777/mount`.

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
