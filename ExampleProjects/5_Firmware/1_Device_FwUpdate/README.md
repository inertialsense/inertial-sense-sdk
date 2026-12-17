# Device Firmware Update

Updates the firmware of an Inertial Sense IMX-5 over a serial (UART) connection. It applies a firmware package (`.fpkg`) to the device with `ISDevice::updateFirmware()` and reports the outcome. This is the SDK's firmware update example.

It is written for a fixed serial port such as a Raspberry Pi's `/dev/ttyAMA0` or a USB-serial bridge, where the operating system's device node does not change when the device reboots into its bootloader partway through an update. The connection is routed through the `PortManager` and `DeviceManager` so the SDK can find the device again on the same port after that reboot.

## What you learn

- Registering how ports and devices are discovered: `PortManager::addPortFactory()` with `SerialPortFactory`, and `DeviceManager::addDeviceFactory()` with `ImxDeviceFactory`. Neither is registered automatically.
- Setting the serial baud rate with `SerialPortFactory::setBaudRate()`.
- Scoping discovery to one port with `PortManager::discoverPorts()`, which takes a regular expression, then identifying the device with `DeviceManager::discoverDevices()`.
- Getting the `ISDevice` for a port with `DeviceManager::getDevice()` and `PortManager::getPort()`.
- Servicing the device: `ISDevice::step()` must be called continuously, because it moves both port I/O and the update state machine forward. The example runs it on a background thread (`step_thread()`).
- Starting an update with `ISDevice::updateFirmware()`, passing a command list (`force=true`, `package=<path>`) and a progress callback (`fwUpdateCb()`), and waiting on `ISDevice::fwUpdateInProgress()`.
- Re-scanning the target port every 1.5 seconds during the update so the device is re-associated after it reboots.
- Reading the result from `ISDevice::fwUpdateState.getSnapshot()` (`ISFwUpdateState`): the final state and the per-target message log.
- Optionally registering a data handler with `ISDevice::registerIsbDataHandler()` and silencing the device's broadcasts with `ISDevice::StopBroadcasts()`.
- Controlling SDK log output with `IS_SET_LOG_LEVEL()` and `IS_LOG_OUTPUT()`.

`ISDeviceFwUpdate.cpp` contains the same flow twice: `main_explained()` with a comment on every step, and `main_minimal()` without them. The `EXPLAINED` macro, defined above `main()`, selects which one runs. It is defined in the file, so `main_explained()` runs unless you remove that line.

## Builds on

[2_Simple_Discovery](../../2_Devices/2_Simple_Discovery), which introduces the same `PortManager` and `DeviceManager` discovery. This is the first example in the `5_Firmware` group; the one before it in learning order is [3_Log_Read](../../4_Logging/3_Log_Read).

## Hardware

1 Inertial Sense IMX-5 device connected to the computer over a serial port (USB-serial or a hardware UART). The update flashes the device, so use a device you can afford to have offline for the duration of the update.

You also need a firmware package (`.fpkg`) for the device. The example does not download one.

## Build

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `build/5_Firmware/1_Device_FwUpdate/ISDevice_FwUpdate`.

Or on its own:

```bash
cmake -S 5_Firmware/1_Device_FwUpdate -B build
cmake --build build
```

On Linux, install the libusb development package first (`sudo apt install libusb-1.0-0-dev`) and make sure your user can open serial ports (member of the `dialout` group). See [ExampleProjects/README.md](../../README.md).

## Run

```
ISDevice_FwUpdate <port> <firmware.fpkg>
```

| Argument | Meaning |
| --- | --- |
| `<port>` | Serial port the device is on, for example `/dev/ttyAMA0`, `/dev/ttyUSB0` or `COM3` |
| `<firmware.fpkg>` | Path to the firmware package to apply |

Both arguments are required; with fewer the example prints the usage line and exits with status 1. Passing only the port is also rejected. The process exits with 0 if the update succeeded and 1 otherwise.

```bash
./ISDevice_FwUpdate /dev/ttyAMA0 IS-firmware.fpkg
```

The update uses `force=true`, so it is applied even if the device already runs the same version. The target is left as `TARGET_UNKNOWN`, which lets the steps in the package decide which device or devices are updated.

## Expected output

The output looks like this. The device description, message text and SDK log lines depend on the device and the package; the values below are illustrative.

```
Discovered device <description of the device>
Starting update...
[FW] <milestone message from the updater>
[FW] <milestone message from the updater>
Firmware update finished successfully.
```

- Lines starting with `[FW]` come from `fwUpdateCb()`, which prints messages at `IS_LOG_LEVEL_INFO` or more severe and hides the finer-grained progress. Change `FW_MSG_THRESHOLD` in the source to see more.
- SDK log output at the INFO level is also written to standard output, interleaved with these lines.
- When the update ends, any message at warning severity or worse is printed as `  [<target>] <message>`, with `(host)` as the target when the message has none.
- On failure the summary line reads `Firmware update FAILED.` If no device answers on the port, the example prints `No Inertial Sense device found on <port>` and exits with 1.

## Test

No automated test exists yet for this example. It needs a device and a firmware package.

## SDK files used

- [ISDevice.h](../../../src/ISDevice.h): `ISDevice`, `updateFirmware()`, `fwUpdateInProgress()`, `fwUpdateState`, `registerIsbDataHandler()`, `StopBroadcasts()`.
- [ISFirmwareUpdater.h](../../../src/ISFirmwareUpdater.h): `ISFwUpdateState`, the update result and message log.
- [PortManager.h](../../../src/PortManager.h): port discovery.
- [PortFactory.h](../../../src/PortFactory.h): `SerialPortFactory`.
- [DeviceManager.h](../../../src/DeviceManager.h): device discovery and lookup.
- [DeviceFactory.h](../../../src/DeviceFactory.h): `ImxDeviceFactory`.
- [ISDisplay.h](../../../src/ISDisplay.h): `cInertialSenseDisplay`, used by the optional data handler.
