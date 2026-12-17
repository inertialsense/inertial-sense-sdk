# Log Read (ISLoggerRead)

Reads a log back from disk with `cISLogger`. It loads a log directory, then walks every device log in it and reads the data sets one at a time until each log is exhausted. It needs no device.

## What you learn

- Loading a log with `cISLogger::LoadFromDirectory()`. It looks for files with the extension of one log type in the directory and creates one device log for each serial number it finds in the file names ([ISLoggerReadExample.cpp](ISLoggerReadExample.cpp)).
- Listing the loaded devices with `cISLogger::DeviceLogs()`, which returns a vector of `cDeviceLog` pointers.
- Reading data with `cDeviceLog::ReadData()`, which returns a pointer to a `p_data_buf_t` (the data header in `hdr`, and the payload) for each data set, and a null pointer at the end of the log.
- Closing with `cISLogger::CloseAllFiles()`.

The source also contains three `#if 0` blocks inside the read loop that show what you can do with each data set: pass it to `cInertialSenseDisplay::ProcessData()` and `PrintData()` for a replay display, print its data ID, or call `cISLogger::PrintStatistics()`. They are disabled, so the example as built reads the data and discards it.

## Builds on

[2_Log_Write](../2_Log_Write), which writes the kind of log this example reads.

## Hardware

None. It needs a log directory on disk, for example one written by [2_Log_Write](../2_Log_Write).

## Build

Prerequisite on Linux: `sudo apt install libusb-1.0-0-dev`.

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `ISLoggerRead`, under `build/4_Logging/3_Log_Read/`.

Or on its own:

```bash
cmake -S 4_Logging/3_Log_Read -B build
cmake --build build
```

## Run

```
ISLoggerRead <log directory>
```

| Argument | Meaning |
| --- | --- |
| `<log directory>` | The directory that contains the log files themselves, which is the timestamped subdirectory, for example `test_log/20261217_101530`, not its parent. Required. |

```bash
./ISLoggerRead test_log/20261217_101530
```

The example calls `LoadFromDirectory()` with its default log type, `LOGTYPE_RAW`, so it only finds `.raw` files. That matches the logs written by [2_Log_Write](../2_Log_Write). A `.dat` log, which is the default format of [1_Logger](../1_Logger), is not found unless you pass `LOGTYPE_DAT` as the second argument in the source.

## Expected output

With the disabled `#if 0` blocks as shipped, the only line the program prints is:

```
Started CISLogger read.  Press ctrl-c to quit.
```

It then reads every data set in the log and exits. Reading is not paced, so it finishes as fast as the disk allows. The example does not check the return value of `LoadFromDirectory()`, so a directory with no matching files gives the same output and an empty read. To see the data, enable one of the `#if 0` blocks in the source and rebuild.

## Test

No automated test exists yet for this example. To check it by hand, run it on a log directory written by [2_Log_Write](../2_Log_Write) and confirm it prints the line above and exits. Enable the `printf("ID: ...")` block to see the data IDs in the log.

## SDK files used

- [ISLogger.h](../../../src/ISLogger.h): `cISLogger`, `LoadFromDirectory()`, `DeviceLogs()` and `CloseAllFiles()`.
- [DeviceLog.h](../../../src/DeviceLog.h): `cDeviceLog` and `ReadData()`.
- [ISDisplay.h](../../../src/ISDisplay.h): `cInertialSenseDisplay`, used for the display mode and keyboard handling.
- [ISComm.h](../../../src/ISComm.h): `p_data_buf_t`.
