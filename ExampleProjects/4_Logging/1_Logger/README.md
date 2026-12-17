# Logger (ISLoggerExample)

Logs a device's data to disk through the high-level `InertialSense` class. The class owns the serial port, the device and a logger thread, so the example is a short program: open the port, enable the logger, request a data stream and call `Update()` until you press ctrl-c.

## What you learn

- Creating an `InertialSense` object with a binary-data callback, `InertialSense(msgHandlerIsb)`, and opening a port with `InertialSense::Open()` ([ISLoggerExample.cpp](ISLoggerExample.cpp)).
- Choosing a log format with `cISLogger::sSaveOptions` and `cISLogger::ParseLogType()`, and starting logging with `InertialSense::EnableLogger()`.
- Requesting data: `StopBroadcasts()` to stop existing streams, then `BroadcastBinaryDataRmcPreset(RMC_PRESET_INS)` for the standard set of INS messages. The source also shows, commented out, `BroadcastBinaryData(DID_IMU, 10)` for a single data set at a chosen period.
- Running the processing loop with `InertialSense::Update()` until `cInertialSenseDisplay::ExitProgram()` reports ctrl-c, then `InertialSense::Close()`, which stops logging and flushes the files.
- The binary data callback signature `int (void* ctx, p_data_t* data, port_handle_t port)`. The example's handler only counts the messages it receives.

## Builds on

[3_Extending/2_Custom_Device](../../3_Extending/2_Custom_Device), which receives device data through an `ISDevice` subclass. This example uses the `InertialSense` class, which wraps the port, device and data handling, and adds logging.

## Hardware

1 Inertial Sense device (IMX-5 or similar) on a serial port.

## Build

Prerequisite on Linux: `sudo apt install libusb-1.0-0-dev`. Reading a serial port also needs membership of the `dialout` group on Linux (`sudo usermod -a -G dialout $USER`, then log in again).

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `ISLoggerExample`, under `build/4_Logging/1_Logger/`.

Or on its own:

```bash
cmake -S 4_Logging/1_Logger -B build
cmake --build build
```

## Run

```
ISLoggerExample <port> [log type]
```

| Argument | Meaning |
| --- | --- |
| `<port>` | The device's serial port, for example `/dev/ttyACM0` or `COM3`. Required. |
| `[log type]` | `raw`, `csv`, `kml` or `json`. Any other value, or no value, selects the default `dat` format. |

```bash
./ISLoggerExample /dev/ttyACM0 raw
```

Press ctrl-c to stop.

The log goes to a timestamped subdirectory of `IS_logs` in the working directory, because the example passes an empty log path and the default `sSaveOptions`. Each file is named `LOG_SN<serial>_<date>_<time>_<index>` with the extension of the chosen format.

## Expected output

The program prints a count of the data sets received, updated in place with a carriage return, after the line `Started logger...`. The count is illustrative:

```
Started logger...
Data count: 18342
```

On ctrl-c, `InertialSense::Close()` disables the logger and prints `Disabling logger...`. If the port cannot be opened the program prints `Failed to open com port at <port>` and carries on, so it then runs without a device and logs nothing.

## Test

No automated test exists yet for this example. It needs a connected device. To check it by hand, run it for a few seconds and confirm that a new subdirectory with log files appeared under `IS_logs`.

## SDK files used

- [InertialSense.h](../../../src/InertialSense.h): the `InertialSense` class (`Open()`, `EnableLogger()`, `StopBroadcasts()`, `BroadcastBinaryDataRmcPreset()`, `Update()`, `Close()`).
- [ISLogger.h](../../../src/ISLogger.h): `cISLogger`, `cISLogger::sSaveOptions` and `cISLogger::ParseLogType()`.
- [ISDisplay.h](../../../src/ISDisplay.h): `cInertialSenseDisplay`, used here for ctrl-c handling.
- [data_sets.h](../../../src/data_sets.h): `RMC_PRESET_INS` and the data IDs.
- [ISComm.h](../../../src/ISComm.h): `p_data_t`.
