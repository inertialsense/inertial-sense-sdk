# Custom Device (RobotDevice)

Shows how to extend the SDK's `ISDevice` with your own device class and have the `DeviceManager` create it. `RobotDevice` is an `ISDevice` subclass that streams `DID_INS_1` from an IMX and prints the heading, ground speed and INS status as the data arrives. `RobotDeviceFactory` is the `DeviceFactory` that makes the `DeviceManager` build a `RobotDevice` instead of a plain `ISDevice`.

## What you learn

- Subclassing `ISDevice` ([RobotDevice.h](RobotDevice.h)) with a constructor that takes a `dev_info_t` and a `port_handle_t`.
- Overriding `ISDevice::onIsbDataHandler()` to receive each decoded data set ([RobotDevice.cpp](RobotDevice.cpp)). The override calls the base handler first, which keeps the device's own state current, then copies `DID_INS_1` into a member with `copyDataPToStructP()`. A return value of 0 means the message was handled here; the base class returns 1 to let other handlers continue.
- Configuring a device from your own class: `StopBroadcasts(true)` to stop all existing streams on all ports, then `BroadcastBinaryData(DID_INS_1, 25)` to request `DID_INS_1` at a period multiple of 25.
- Subclassing `DeviceFactory` and implementing `allocateDevice()` ([RobotDeviceFactory.h](RobotDeviceFactory.h)). It returns a `RobotDevice` when `devInfo.hardwareType` is `IS_HARDWARE_TYPE_IMX` and `nullptr` otherwise, so devices of other types are not claimed by this factory.
- Registering the factories and discovering hardware ([main.cpp](main.cpp)): `PortManager::addPortFactory()` with the SDK's `SerialPortFactory`, `DeviceManager::addDeviceFactory()` with `RobotDeviceFactory`, `PortManager::discoverPorts()` and `DeviceManager::discoverDevices()`, then `DeviceManager::getDevices()` and `ISDevice::as<RobotDevice>()` to get the discovered device as your own type.
- Driving the device: `connect()`, your `configure()`, and `step()` in a loop, which reads the port and calls the handlers.

## Builds on

[1_Custom_Port](../1_Custom_Port), which extends the port layer with a custom `PortFactory`. This example keeps the SDK's serial port factory and extends the device layer instead.

## Hardware

1 Inertial Sense device with IMX hardware (IMX-5 or similar) on a serial port. The factory only claims devices whose hardware type is IMX.

## Build

Prerequisite on Linux: `sudo apt install libusb-1.0-0-dev`. Reading a serial port also needs membership of the `dialout` group on Linux (`sudo usermod -a -G dialout $USER`, then log in again).

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `RobotDevice`, under `build/3_Extending/2_Custom_Device/`.

Or on its own:

```bash
cmake -S 3_Extending/2_Custom_Device -B build
cmake --build build
```

## Run

```
RobotDevice [port pattern]
```

| Argument | Meaning |
| --- | --- |
| none | Discover serial ports automatically. The port pattern defaults to `(.+)`, which matches every port. |
| `[port pattern]` | A regular expression matched against port names, for example `/dev/ttyACM0`. At most one argument is accepted; more prints a usage line and returns -1. |

```bash
./RobotDevice /dev/ttyACM0
```

The program runs until you press ctrl+C or the port closes.

## Expected output

On start it prints one of two lines, depending on whether you gave a pattern:

```
RobotDevice example application started (ctrl+C to quit), attempting port discovery
RobotDevice example application started (ctrl+C to quit), attempting to use port /dev/ttyACM0
```

It then retries port and device discovery, pausing 500 ms between passes. If no IMX device is found it prints `No Inertial Sense devices were found after 3 attempts. Exiting.` and returns 0.

When a device is found and connected it lists the discovered devices, one line each from `ISDevice::getDescription()`, and then prints one line per `DID_INS_1` message. The values below are illustrative:

```
Found and connected device, port: 
 <device description>

heading: 12.3 deg  speed: 0.02 m/s  insStatus: 0x30005
heading: 12.4 deg  speed: 0.01 m/s  insStatus: 0x30005
```

`heading` is the third element of `theta` converted to degrees, `speed` is the length of the horizontal part of `uvw` (the first two elements) in metres per second, and `insStatus` is printed in hexadecimal. If `configure()` fails the program prints `Configuration fail` and returns -3; if `connect()` fails it prints `Could not connect to device on port <name>` to standard error and returns -2.

## Test

No automated test exists yet for this example. It needs a connected IMX device. To check it by hand, run it against a device and confirm that the `heading:` lines keep appearing.

## SDK files used

- [ISDevice.h](../../../src/ISDevice.h): the `ISDevice` base class, `StopBroadcasts()`, `BroadcastBinaryData()`, `connect()`, `step()` and `as<T>()`.
- [DeviceFactory.h](../../../src/DeviceFactory.h): the `DeviceFactory` base class and its `allocateDevice()` hook.
- [DeviceManager.h](../../../src/DeviceManager.h): `DeviceManager`, `addDeviceFactory()` and `discoverDevices()`.
- [PortFactory.h](../../../src/PortFactory.h): `SerialPortFactory`.
- [PortManager.h](../../../src/PortManager.h): `PortManager`, `addPortFactory()` and `discoverPorts()`.
- [ISComm.h](../../../src/ISComm.h): `copyDataPToStructP()` and `p_data_t`.
- [data_sets.h](../../../src/data_sets.h): `ins_1_t`, `DID_INS_1`, `dev_info_t` and `IS_HARDWARE_IMX`.
- [core/msg_logger.h](../../../src/core/msg_logger.h): `log_msg()` and `IS_SET_LOG_LEVEL()`.
- [ISUtilities.h](../../../src/ISUtilities.h): utility helpers used by the example.
