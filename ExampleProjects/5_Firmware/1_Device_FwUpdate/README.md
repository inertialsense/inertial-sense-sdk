# SDK: Device Firmware Update Example Project

## Introduction
This [Device Firmware Update Example](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/5_Firmware/1_Device_FwUpdate) project demonstrates how to update the firmware of an Inertial Sense IMX-5 over a serial connection using the `ISDevice` class and a firmware package (`.fpkg`) with the Inertial Sense SDK.  It needs one Inertial Sense IMX-5 device connected through a serial or USB serial port, and a firmware package file.  **Running it flashes the device.**

## Purpose and Design
`ISDevice::updateFirmware()` applies a firmware package to a device.  The package describes which target (IMX, GPX and so on) each image is for, and the update framework carries out the steps.  Partway through an update the device reboots into its serial bootloader.  On a USB connection the device then appears as a new port, which the SDK discovers.  On a fixed serial port, such as a UART, the operating system device name does not change, so the SDK has to re-associate the device with that same port.

For that reason the example does not bind a port handle directly, as the [Minimal ISDevice](../../2_Devices/1_Minimal_ISDevice) example does.  It registers `SerialPortFactory` with the `PortManager` and `ImxDeviceFactory` with the `DeviceManager`, and takes the `ISDevice` from the `DeviceManager`, as in the [Simple Discovery](../../2_Devices/2_Simple_Discovery) example.  Because the `DeviceManager` owns the device, the updater can attach the same device object to the new port that discovery produces after the reboot.  While the update runs, the application keeps calling `ISDevice::step()` on a background thread, and re-scans the target port about every 1.5 seconds on the main thread.  A callback that you pass to `updateFirmware()` receives the progress messages.  At the end the program reads the result from the device's firmware update state.

[ISDeviceFwUpdate.cpp](./ISDeviceFwUpdate.cpp) contains two versions of this flow.  `main_explained()` documents each call in comments, and is the one that is built, because the source defines `EXPLAINED`.  `main_minimal()` is the same flow condensed, and is used if that definition is removed.  The Steps below follow `main_explained()`.

See this dependency (dashed) and process (solid) diagram for an overview:
```mermaid
graph TD
   A[[main_explained]] --> B[[wait for update]]
   A --> C[[step_thread]]
   A -.-> D(PortManager)
   A -.-> E(DeviceManager)
   D -.-> F(SerialPortFactory)
   E -.-> G(ImxDeviceFactory)
   E -.-> H(ISDevice)
   A -.-> I(fwUpdateCb)
   H -.-> I
   C --> H
   B --> D
```

## Files

#### Project Files

* [ISDeviceFwUpdate.cpp](./ISDeviceFwUpdate.cpp)
* [CMakeLists.txt](./CMakeLists.txt)
* [CMakeSettings.json](./CMakeSettings.json)
* [setup_debug.sh](./setup_debug.sh)

Note these are local to this folder.

#### SDK Files

* [DeviceFactory.h](../../../src/DeviceFactory.h)
* [DeviceManager.h](../../../src/DeviceManager.h)
* [ISDevice.h](../../../src/ISDevice.h)
* [ISDisplay.h](../../../src/ISDisplay.h)
* [ISFirmwareUpdater.h](../../../src/ISFirmwareUpdater.h)
* [PortFactory.h](../../../src/PortFactory.h)
* [PortManager.h](../../../src/PortManager.h)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Add Includes
Include the managers, the factories, the device class and the display helper.

```C++
#include "PortFactory.h"      // SerialPortFactory - allocates/enumerates serial port handles
#include "PortManager.h"      // PortManager - discovers ports (via registered PortFactories)
#include "DeviceManager.h"    // DeviceManager - owns ISDevice instances, matches them across reboots
#include "DeviceFactory.h"    // ImxDeviceFactory - constructs an ISDevice for a discovered IMX
#include "ISDevice.h"         // ISDevice - a single connected device (comms, validation, fw update)
```

### Step 2: Create the Progress Callback
The updater calls this function for every step of the update.  The example prints only messages at `FW_MSG_THRESHOLD` or more severe.  A lower `eLogLevel` value is more severe, so `IS_LOG_LEVEL_INFO` keeps the milestones and errors and hides the fine-grained progress.

```C++
static const eLogLevel FW_MSG_THRESHOLD = IS_LOG_LEVEL_INFO;
```

```C++
void fwUpdateCb(const std::any& obj, eLogLevel level, const char* fmt, ...) {
    if (level > FW_MSG_THRESHOLD)   // less severe than our threshold -> skip it
        return;

    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    std::cout << "[FW] " << buf << std::endl;
}
```

### Step 3: Service the Device on a Thread
The SDK is cooperatively scheduled.  `ISDevice::step()` has to be called continuously to service the port and to advance the firmware update, including across the bootloader reboot.  The example does this on a background thread, so the main thread can wait for the update to finish.

```C++
void step_thread() {
    while (!stop.load() && (device->isConnected() || device->fwUpdateInProgress() || (device->getUpdateStatus() >= 0))) {
        device->step();
        SLEEP_MS(1);
    }
}
```

### Step 4: Register the Factories
Neither manager has any factories by default.  Register the serial port factory and the IMX device factory, and set the serial baud rate.

```C++
    portManager.addPortFactory((PortFactory*)&SerialPortFactory::getInstance());
    deviceManager.addDeviceFactory(&ImxDeviceFactory::getInstance());
```

```C++
    SerialPortFactory::getInstance().setBaudRate(BAUDRATE_921600);
```

### Step 5: Discover the Device
Discover only the requested port, by passing the exact port name as the pattern, and then ask the `DeviceManager` to probe it.  Discovery fetches the device information and flash configuration, so no separate `validate()` call is needed.  `getDevice()` returns the `ISDevice` bound to the port, or `nullptr` if nothing answered.

```C++
    portManager.discoverPorts(portStr);
```

```C++
    deviceManager.discoverDevices(IS_HARDWARE_ANY, 3000);
```

```C++
    device = deviceManager.getDevice(portManager.getPort(portStr));
    if (!device) {
        std::cerr << "No Inertial Sense device found on " << portStr << std::endl;
        return 1;
    }
    std::cout << "Discovered device " << device->getDescription() << std::endl;
```

### Step 6: Start the Update
Start the step thread, optionally register a data handler and quiet the device's broadcasts, and build the command list.  `force=true` applies the package even if the device already runs that version, and `package=<path>` names the `.fpkg`.  `TARGET_UNKNOWN` lets the package decide which device or devices to update.

```C++
    std::thread t(step_thread);
```

```C++
    device->registerIsbDataHandler(isbDataHandler);
    device->StopBroadcasts(true);
```

```C++
    std::vector<std::string> cmds;
    cmds.push_back("force=true");
    cmds.push_back(std::string("package=") + fwPackage);
```

```C++
    if (device->updateFirmware(fwUpdate::TARGET_UNKNOWN, cmds, fwUpdateCb, nullptr) != IS_OP_OK) {
        std::cerr << "Failed to start firmware update." << std::endl;
        stop.store(true);
        t.join();
        return 1;
    }
    std::cout << "Starting update..." << std::endl;
```

### Step 7: Wait for the Update
While the update runs, re-scan the target port about every 1.5 seconds so the SDK can re-associate the device after it reboots into the bootloader.

```C++
    uint32_t nextPortCheck = 0;
    while (device->fwUpdateInProgress()) {
        if (current_timeMs() > nextPortCheck) {
            portManager.discoverPorts(portStr);
            nextPortCheck = current_timeMs() + 1500;
        }
        SLEEP_MS(10);
    }

    stop.store(true);
    t.join();
```

### Step 8: Report the Result
The outcome is kept in the device's `ISFwUpdateState`.  Take a snapshot of it and treat `UPDATER_SUCCESSFUL` or `SUCCESS_WITH_NOTIFICATIONS` as success.  Messages are tagged with the target that produced them, so for a package that updates more than one device the example prints each warning or error with its target.

```C++
    ISFwUpdateState result = device->fwUpdateState.getSnapshot();
    bool success = (result.state == ISFwUpdateState::UPDATER_SUCCESSFUL) ||
                   (result.state == ISFwUpdateState::SUCCESS_WITH_NOTIFICATIONS);
    std::cout << (success ? "Firmware update finished successfully." : "Firmware update FAILED.") << std::endl;
```

```C++
    for (const ISFwUpdateState::message& m : result.messages) {
        if (m.severity <= IS_LOG_LEVEL_WARN)
            std::cout << "  [" << (m.target.empty() ? "(host)" : m.target) << "] " << m.msg << std::endl;
    }

    return success ? 0 : 1;
```

## Compile & Run (Linux)

1. Install necessary dependencies
   ``` bash
   # For Debian/Ubuntu linux, install libusb-1.0-0-dev from packages
   sudo apt update && sudo apt install libusb-1.0-0-dev
   ```
2. Create build directory
   ``` bash
   cd inertial-sense-sdk/ExampleProjects/5_Firmware/1_Device_FwUpdate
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
6. Run executable with two arguments: the serial port the device is on, and the firmware package to apply.  This flashes the device.  With fewer than two arguments the program prints `Usage: <program> <port> <firmware.fpkg>` and exits.
   ``` bash
   ./ISDevice_FwUpdate /dev/ttyACM0 /path/to/firmware.fpkg
   ```
7. The program prints lines in this form.  The device description, the `[FW]` progress messages and any warnings depend on the device and the package.
   ```
   Discovered device <device description>
   Starting update...
   [FW] <progress message>
   ...
   Firmware update finished successfully.
   ```
   If the update fails it prints `Firmware update FAILED.`, followed by any warning or error messages tagged with their target, and the exit code is 1.

## Compile & Run (Windows MS Visual Studio)

1. Install Visual Studio with the "Desktop development with C++" workload, which includes the CMake tools.
2. Open the folder `inertial-sense-sdk/ExampleProjects/` in Visual Studio (Open a local folder).
3. Build All.
4. Run the executable, passing the COM port and the firmware package as the arguments, for example
   ``` bash
   C:\inertial-sense-sdk\ExampleProjects\build\...\ISDevice_FwUpdate.exe COM3 C:\firmware\firmware.fpkg
   ```

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
