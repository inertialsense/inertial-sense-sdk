# SDK: Simple Device Discovery Example Project

## Introduction
This [Simple Discovery Example](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/2_Devices/2_Simple_Discovery) project demonstrates how to find an Inertial Sense IMX device automatically, with `PortManager` and `DeviceManager`, instead of naming the port yourself.  It builds on the [Minimal ISDevice](../1_Minimal_ISDevice) example, and needs one Inertial Sense IMX device connected to the computer through a serial or USB serial port.

## Purpose and Design
In the previous example the application named the port, created the port handle with `SerialPortFactory`, and constructed the `ISDevice` itself.  That works when you know where the device is.  When the port or device is dynamic or unknown, the SDK can find them for you:

* `PortManager` asks each `PortFactory` that you register with it to locate its possible ports (`locatePorts()`), and keeps the list of ports it finds.  Here the only factory is `SerialPortFactory`.
* `DeviceManager` tries each known port, and for every port that answers in the Inertial Sense protocol it asks the `DeviceFactory` objects that you register to construct an `ISDevice`.  Here the only factory is `ImxDeviceFactory`.

Our example registers those two factories, then makes up to a few attempts to discover ports and then devices, with a short pause between attempts, because some discovery mechanisms need more than one call before ports show up.  When an IMX is found, the first device in the manager's list is used.  From there the flow is the same as in the minimal example: connect, stop the default broadcasts, register a data handler, request `DID_INS_1`, and call `step()` in a loop.  If no device is found the program says so and exits normally.

See this dependency (dashed) and process (solid) diagram for an overview:
```mermaid
graph TD
   A[[main_discovery]] --> F[[discovery retry loop]]
   A --> G[[step loop]]
   A -.-> B(PortManager)
   A -.-> C(DeviceManager)
   B -.-> D(SerialPortFactory)
   C -.-> E(ImxDeviceFactory)
   F --> B
   F --> C
   C -.-> H(ISDevice)
   G <--> H
```

## Files

#### Project Files

* [Example-2_Device-Discovery.cpp](./Example-2_Device-Discovery.cpp)

Note these are local to this folder.

#### SDK Files

* [DeviceFactory.h](../../../src/DeviceFactory.h)
* [DeviceManager.h](../../../src/DeviceManager.h)
* [ISDevice.h](../../../src/ISDevice.h)
* [ISDisplay.h](../../../src/ISDisplay.h)
* [PortFactory.h](../../../src/PortFactory.h)
* [PortManager.h](../../../src/PortManager.h)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Add Includes
Include the two managers in addition to the device and display headers used by the minimal example.

```C++
#include "PortManager.h"
#include "DeviceManager.h"
#include "ISDevice.h"
#include "ISDisplay.h"
```

### Step 2: Register the Factories
Both managers are singletons.  Neither has any factories registered by default, so tell the `PortManager` that you are interested in serial ports and the `DeviceManager` that you are interested in IMX devices.

```C++
    PortManager& pm = PortManager::getInstance();
    pm.addPortFactory(&SerialPortFactory::getInstance());   // tell the PortManager that we are interested in Serial Ports  // TODO: this should probably be a default option

    DeviceManager& dm = DeviceManager::getInstance();
    dm.addDeviceFactory(&ImxDeviceFactory::getInstance());  // tell the DeviceManager that we are interested in IMX Devices // TODO: this should probably be a default option
```

### Step 3: Discover Ports and Devices
`discoverPorts()` takes a regular expression that is matched against the port names, so the pattern given on the command line (default `(.+)`, which matches everything, on Linux) limits which ports are tried.  If any ports are known, `discoverDevices()` probes them for IMX devices, waiting up to 1.5 seconds per port to negotiate, and closes a port again if no device answers on it.

```C++
        pm.discoverPorts(portPattern);  // first let's attempt to discover ports - returns true, if the list of known ports changed (either added or removed), otherwise false
        if (!pm.empty()) {              // so let's also check that there is at least one port available
```

```C++
            dm.discoverDevices(IS_HARDWARE_IMX, 1500, DeviceManager::DISCOVERY__CLOSE_PORT_ON_FAILURE);
            if (!dm.empty()) {                      // again, we're checking here that we have at least one known device which matched our selection criteria (ANY)
```

### Step 4: Select the Device
The `DeviceManager` keeps every device it detected.  `getDevices()` returns all of them and `getDevice()` returns a specific one.  This example takes the first.

```C++
                device = dm.getDevices().front();
                break;  // we're done, so we'll break out of our retry loop.
```

If nothing was found, the program reports it and exits without an error code:

```C++
        std::cout << "No Inertial Sense devices were found after 3 attempts. Exiting." << std::endl;
        exit(0);    // this is NOT an error
```

### Step 5: Connect and Stream
The rest is the same as the minimal example.  Validation is already done by the `DeviceManager` during discovery, so `validate()` is not called again.  Here the example requests `DID_INS_1` at 1/25th of its base rate.

```C++
    device->registerIsbDataHandler(isbDataHandler);

    // Devices can be configured to stream data by default on powerup - lets stop all other messages before enabling ours
    device->StopBroadcasts(true);

    // Let's stream DID_INS_1
    device->BroadcastBinaryData(DID_INS_1, 25);         // Stream at 1/25th the default DID_INS_1 rate (device dependent, but approx 1x = 7ms)

    while (portIsOpened(device->port)) {                // and then spin as long as the port is open
        device->step();                                 // process incoming data
        SLEEP_MS(10);                                   // we can sleep for spell and keep our CPU happy
    }
```

## Compile & Run (Linux)

1. Install necessary dependencies
   ``` bash
   # For Debian/Ubuntu linux, install libusb-1.0-0-dev from packages
   sudo apt update && sudo apt install libusb-1.0-0-dev
   ```
2. Create build directory
   ``` bash
   cd inertial-sense-sdk/ExampleProjects/2_Devices/2_Simple_Discovery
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
6. Run executable.  The optional argument is a regular expression matched against port names; on Linux the default `(.+)` matches every port.
   ``` bash
   ./Example2_DeviceDiscovery
   ./Example2_DeviceDiscovery "/dev/ttyACM.*"
   ```
7. The program prints this first line, and then the `DID_INS_1` data from the device, formatted by `cInertialSenseDisplay`, until the port closes or you end it with Ctrl+C.
   ```
   Simple Discovery started
   ```
   If no IMX device is found, it instead prints the following and exits:
   ```
   No Inertial Sense devices were found after 3 attempts. Exiting.
   ```

## Compile & Run (Windows MS Visual Studio)

1. Install Visual Studio with the "Desktop development with C++" workload, which includes the CMake tools.
2. Open the folder `inertial-sense-sdk/ExampleProjects/` in Visual Studio (Open a local folder).
3. Build All.
4. Run the executable, optionally passing a port name pattern, for example
   ``` bash
   C:\inertial-sense-sdk\ExampleProjects\build\...\Example2_DeviceDiscovery.exe COM3
   ```

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
