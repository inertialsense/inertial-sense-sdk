# Minimal ISDevice

Connects to an Inertial Sense IMX-5 on a named serial port through the SDK's `ISDevice` class, asks it for `DID_SYS_PARAMS` at a regular interval and prints what arrives. `ISDevice` takes over the work the earlier examples do by hand: opening the port, identifying the device, parsing and dispatching messages.

## What you learn

- Creating a port handle with `SerialPortFactory::getInstance().bindPort()`.
- Creating an `ISDevice` bound to that port. It must be owned by a `std::shared_ptr` (`std::make_shared<ISDevice>(IS_HARDWARE_IMX_5_0, port)`), because `connect()`, `validate()` and `step()` call `shared_from_this()` internally.
- `ISDevice::connect()`, which opens the port if needed and checks that the device speaks an Inertial Sense protocol, and `ISDevice::validate()`, which waits for the device information and flash configuration.
- Stopping the streams the device had running with `StopBroadcasts(true)` (all ports), then requesting one data set with `BroadcastBinaryData(DID_SYS_PARAMS, 500)`. The second argument is a multiple of the data set's base period.
- Receiving data with `registerIsbDataHandler()`. The callback `isbDataHandler()` passes each message to `ISDevice::onIsbDataHandler()` through its context pointer, then prints it with `cInertialSenseDisplay::DataToString()`.
- Driving the device from a loop that calls `ISDevice::step()` about every millisecond.

The source holds two versions of `main`. `main_minimal()` is the one that is built. `main_explained()` is the same program with the port steps written out (`portIsValid()`, `portIsOpened()`, `portOpen()`, then `validate(3000)`) and comments on each; it is compiled only when `EXPLAINED` is defined, which the `CMakeLists.txt` does not do. It streams `DID_SYS_PARAMS` every 5000 periods instead of 500.

## Builds on

[1_ISComm](../../1_Protocols/1_ISComm), which opens the same kind of port and parses the protocol by hand. `ISDevice` wraps those steps.

## Hardware

1 Inertial Sense IMX-5 device connected to a serial port or USB serial port. The example constructs the device as `IS_HARDWARE_IMX_5_0`, so other device types are not what it is written for. No external service.

## Build

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `build/2_Devices/1_Minimal_ISDevice/ISDeviceBasics1`.

Or on its own:

```bash
cmake -S 2_Devices/1_Minimal_ISDevice -B build
cmake --build build
```

On Linux install the libusb development package first (`sudo apt install libusb-1.0-0-dev`), and add your user to the `dialout` group to open serial ports (`sudo usermod -a -G dialout $USER`, then log out and in).

## Run

```
ISDeviceBasics1 [port]
```

| Argument | Meaning |
| --- | --- |
| `port` | The serial port of the device. Optional. The default is `/dev/ttyACM0` on Linux and `COMM1` on other platforms. |

```bash
./ISDeviceBasics1 /dev/ttyACM0
```

If `connect()` fails the program prints `Could not connect to device on port <name>` and exits with 1. Otherwise it runs while the port is open, so stop it with Ctrl+C.

## Expected output

The callback prints the text from `cInertialSenseDisplay::DataToString()` for `DID_SYS_PARAMS`, `DID_GNSS1_POS` and `DID_INS_1` messages. Only `DID_SYS_PARAMS` is requested, so that is the one that appears, about every 500 base periods. The display class formats it as a block of text; its exact layout and values depend on the device and the SDK version, so none is shown here. To see the other two, add `BroadcastBinaryData()` calls for them.

## Test

No automated test exists yet for this example.

## SDK files used

- [ISDevice.h](../../../src/ISDevice.h): `ISDevice` and the `connect()`, `validate()`, `step()`, `StopBroadcasts()`, `BroadcastBinaryData()` and `registerIsbDataHandler()` methods.
- [PortFactory.h](../../../src/PortFactory.h): `SerialPortFactory` and `bindPort()`.
- [ISDisplay.h](../../../src/ISDisplay.h): `cInertialSenseDisplay` and `DataToString()`.
- [data_sets.h](../../../src/data_sets.h): `DID_SYS_PARAMS`, `DID_GNSS1_POS` and `DID_INS_1`.
