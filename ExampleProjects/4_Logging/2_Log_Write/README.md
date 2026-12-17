# Log Write (ISLoggerWrite)

Writes a log from raw serial bytes using `cISLogger` directly, without the `InertialSense` class. The example opens a serial port itself, asks the device to stream data, and passes every chunk of bytes it reads to the logger, which stores them in a `.raw` log.

## What you learn

- Setting up a logger for writing: `cISLogger::InitSave()` with a `cISLogger::sSaveOptions` whose `logType` is `LOGTYPE_RAW`, `registerDevice()` to create the log for one device, and `EnableLogging(true)` ([ISLoggerWriteExample.cpp](ISLoggerWriteExample.cpp)).
- Writing bytes to the log with `cISLogger::LogData(devLog, len, buf)`. With `LOGTYPE_RAW` the logger stores the byte stream as received, without decoding it, so it also keeps any other protocols the device sends.
- Closing the log with `cISLogger::CloseAllFiles()`, which writes out the remaining data.
- Opening a serial port with `serialPortPlatformInit()`, `serialPortOpen()` and reading it with `serialPortRead()`.
- Starting a data stream without the `InertialSense` class: `is_comm_data()` sends a `DID_RMC` request with `RMC_PRESET_IMX_PPD` and `RMC_OPTIONS_PRESERVE_CTRL`, and a raw `$ASCE` NMEA command enables the `PINS1`, `PPIMU` and `GNGGA` messages.
- Showing progress with `cISLogger::PrintLogDiskUsage()` and `cInertialSenseDisplay`.

## Builds on

[1_Logger](../1_Logger), which logs through the `InertialSense` class. This example uses the lower-level `cISLogger` class and your own port handling.

## Hardware

1 Inertial Sense device (IMX-5 or similar) on a serial port.

## Build

Prerequisite on Linux: `sudo apt install libusb-1.0-0-dev`. Reading a serial port also needs membership of the `dialout` group on Linux (`sudo usermod -a -G dialout $USER`, then log in again).

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `ISLoggerWrite`, under `build/4_Logging/2_Log_Write/`.

Or on its own:

```bash
cmake -S 4_Logging/2_Log_Write -B build
cmake --build build
```

## Run

```
ISLoggerWrite <port>
```

| Argument | Meaning |
| --- | --- |
| `<port>` | The device's serial port, for example `/dev/ttyACM0` or `COM3`. Required. |

The baud rate (921600), the log directory (`test_log`) and the log format (raw) are fixed in the source. Quit with ctrl-c or by pressing `q`.

```bash
./ISLoggerWrite /dev/ttyACM0
```

The log goes to a timestamped subdirectory of `test_log` in the working directory. The registered device uses the serial number 12345, which the source says need not match the real hardware, so the files are named `LOG_SN12345_<date>_<time>_<index>.raw`. The next example, [3_Log_Read](../3_Log_Read), reads that subdirectory back.

## Expected output

`Started logger.  Press ctrl-c to quit.` is printed once. While data arrives, each pass of the loop clears the screen (`cInertialSenseDisplay::Clear()` and `Home()`) and calls `cISLogger::PrintLogDiskUsage()`. The disk-usage line looks like this, with illustrative values:

```
Logging 0:00:12s   1.84 MB to: test_log/20261217_101530
```

When a disk-usage limit is set, which it is by default (50% of the drive), the line continues with the root directory and its usage against the limit. On exit the program prints `Log files closed.`

`cISLogger::PrintStatistics()` is also called each pass, but its body is commented out in the SDK, so it prints nothing.

## Test

No automated test exists yet for this example. It needs a connected device. To check it by hand, run it for a few seconds, press ctrl-c, and confirm that a `.raw` file with a non-zero size exists in the new subdirectory of `test_log`.

## SDK files used

- [ISLogger.h](../../../src/ISLogger.h): `cISLogger`, `InitSave()`, `registerDevice()`, `LogData()`, `PrintLogDiskUsage()` and `CloseAllFiles()`.
- [DeviceLog.h](../../../src/DeviceLog.h): `cDeviceLog`, the per-device log returned by `registerDevice()`.
- [serialPortPlatform.h](../../../src/serialPortPlatform.h) and [serialPort.h](../../../src/serialPort.h): the serial port functions.
- [ISComm.h](../../../src/ISComm.h): `is_comm_port_init()` and `is_comm_data()`.
- [data_sets.h](../../../src/data_sets.h): `rmc_t`, `DID_RMC`, `RMC_PRESET_IMX_PPD` and `RMC_OPTIONS_PRESERVE_CTRL`.
- [ISDisplay.h](../../../src/ISDisplay.h): `cInertialSenseDisplay`, used for ctrl-c and keyboard handling and the status display.
- [ISUtilities.h](../../../src/ISUtilities.h): `SLEEP_MS()`.
