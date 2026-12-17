# Simple Discovery

Finds an Inertial Sense IMX on its own instead of being told the port name. It uses `PortManager` to find serial ports and `DeviceManager` to find which of them has an IMX, then connects to the first one, streams `DID_INS_1` and prints it. Use this approach when the port of the device changes between runs or is not known in advance.

## What you learn

- Registering a port source with `PortManager::addPortFactory(&SerialPortFactory::getInstance())` and finding ports with `discoverPorts(pattern)`. The pattern is a regular expression matched against port names.
- Registering a device type with `DeviceManager::addDeviceFactory(&ImxDeviceFactory::getInstance())` and finding devices with `discoverDevices(IS_HARDWARE_IMX, 1500, DeviceManager::DISCOVERY__CLOSE_PORT_ON_FAILURE)`. The arguments are the hardware type to accept, a timeout in milliseconds, and option flags.
- Taking a device from the manager's list (`getDevices().front()`). The managers have already created the `ISDevice` and its port and validated the device, so the example calls only `connect()` and does not call `validate()`.
- Retrying: some discovery mechanisms need more than one pass, so the example loops with a 500 ms pause between attempts.
- Everything after the device is found is the same as in [1_Minimal_ISDevice](../1_Minimal_ISDevice): `registerIsbDataHandler()`, `StopBroadcasts(true)`, `BroadcastBinaryData(DID_INS_1, 25)` and a loop calling `step()`.

## Builds on

[1_Minimal_ISDevice](../1_Minimal_ISDevice). Read it first; this example replaces its hard-coded port name with discovery.

## Hardware

1 Inertial Sense IMX device (IMX-5 or similar) connected to a serial port or USB serial port. No external service. Discovery tries each port that matches the pattern, so other serial devices on the machine are probed too.

## Build

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `build/2_Devices/2_Simple_Discovery/Example2_DeviceDiscovery`.

Or on its own:

```bash
cmake -S 2_Devices/2_Simple_Discovery -B build
cmake --build build
```

On Linux install the libusb development package first (`sudo apt install libusb-1.0-0-dev`), and add your user to the `dialout` group to open serial ports (`sudo usermod -a -G dialout $USER`, then log out and in).

## Run

```
Example2_DeviceDiscovery [port-pattern]
```

| Argument | Meaning |
| --- | --- |
| `port-pattern` | A regular expression for the port names to consider. Optional. The default is `(.+)` (every port) on Linux and `COMM1` on other platforms. |

```bash
./Example2_DeviceDiscovery
./Example2_DeviceDiscovery "/dev/ttyACM.*"
```

The program prints `Simple Discovery started`. If it finds no IMX it prints `No Inertial Sense devices were found after 3 attempts. Exiting.` and exits with 0. If a device is found but `connect()` fails it prints `Could not connect to device on port <name>` and exits with 1. Otherwise it runs while the port is open, so stop it with Ctrl+C.

## Expected output

```
Simple Discovery started
```

followed by the text that `cInertialSenseDisplay::DataToString()` produces for each `DID_INS_1` message, at 1/25 of the data set's base rate. The display layout and values depend on the device and the SDK version, so none is shown here.

## Test

No automated test exists yet for this example.

## SDK files used

- [PortManager.h](../../../src/PortManager.h): `PortManager`, `addPortFactory()` and `discoverPorts()`.
- [DeviceManager.h](../../../src/DeviceManager.h): `DeviceManager`, `addDeviceFactory()`, `discoverDevices()` and the `DISCOVERY__*` options.
- [DeviceFactory.h](../../../src/DeviceFactory.h): `ImxDeviceFactory`.
- [PortFactory.h](../../../src/PortFactory.h): `SerialPortFactory`.
- [ISDevice.h](../../../src/ISDevice.h): `ISDevice`.
- [ISDisplay.h](../../../src/ISDisplay.h): `cInertialSenseDisplay`.
