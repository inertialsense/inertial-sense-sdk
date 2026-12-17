# log_regcmp

A command-line utility that reads a recorded log directory and extracts the `DID_EVENT` messages in it into files. Register dumps from the IMX and GPX are written as readable text; event payloads that carry raw streams (receiver data and similar) are written as binary files. It exists to compare peripheral register state (UART, DMA and GPIO) captured on a device. It is an internal diagnostic tool, not a teaching example. The CMake project name, and the executable name, is `LogReader_RegCmp`; the source is [LogReader_RegCmp.cpp](LogReader_RegCmp.cpp).

`DID_EVENT` is marked internal use only in [data_sets.h](../../src/data_sets.h), so the logs this tool reads come from firmware builds that record those events.

## What it does

1. Loads the log directory given on the command line with `cISLogger::LoadFromDirectory()` as a raw log (`LOGTYPE_RAW`), for all serial numbers.
2. Creates an output directory `out/` in the current working directory, and inside it one `SN-<serial number>` directory per device found in the log.
3. Reads every message of each device with `cISLogger::ReadData()`. For each `DID_EVENT` message it looks at the event's `msgTypeID`:
   - Register and configuration events are decoded into local copies of the register structures and written as text, one `0x%08x` value per line with the register name. The files are `IMX_GPIO.txt`, `IMX_DMA0_chan.txt`, `IMX_DMA0_inst.txt`, `IMX_Ser0_reg.txt`, `IMX_Ser0_cfg.txt`, `GPX_DMA0_reg.txt`, `GPX_DMA0_chan.txt`, `GPX_Ser0_reg.txt`, `GPX_Ser0_cfg.txt` and `GPX_GPIO_Rx0_reg.txt`.
   - Raw and ASCII events are appended to `out.raw` and `out.txt`.
   - Receiver streams are appended to `rcvr1.rtcm`, `rcvr2.rtcm`, `rcvr_ext.rtcm`, `rcvr1.sbp` and `rcvr2.sbp`.
   - Any other event type is appended to `UNKNOWN_<type>.Bin`, and a message `Event type <n> found but is not supported` is printed.
4. Prints progress every 5000 messages.

The register structures in the source are local copies of the IMX and GPX peripheral layouts. Event payloads whose size is larger than the local structure are skipped.

Files are opened in append mode. Run the tool with an empty or absent `out/` directory, or delete the old files first; a second run on the same directory adds to the files from the first.

## Builds on

Nothing. It reads logs with `cISLogger`, which [3_Log_Read](../../ExampleProjects/4_Logging/3_Log_Read) shows as an example.

## Hardware

None. It reads a log directory from disk. The log must contain `DID_EVENT` messages from a device, or the output directory will be empty.

## Build

The tool is built as part of the examples build. From the `ExampleProjects` directory:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `build/tools_log_regcmp/LogReader_RegCmp`.

Or on its own from the SDK root:

```bash
cmake -S tools/log_regcmp -B build
cmake --build build
```

Its [CMakeLists.txt](CMakeLists.txt) includes `../../ExampleProjects/cmake/is_example.cmake`, so it needs the same prerequisites as the examples: on Linux, `sudo apt install libusb-1.0-0-dev`.

## Run

```
LogReader_RegCmp <log_directory>
```

| Argument | Meaning |
| --- | --- |
| `<log_directory>` | Path of the data log directory, for example one of the timestamped folders the SDK logger creates |

With no argument the tool prints a request for the log directory path and exits with a non-zero status. The output directory is always `out/` relative to where you run the tool.

```bash
./LogReader_RegCmp ~/Logs/20180716_172323
```

## Expected output

```
Created output dir: out/
Parsing log files: out/
Created output dir: out/SN-<serial number>
Read 5000 msgs from <serial number>
Done parsing log files: <log_directory>
Output dir: out/SN-<serial number>
```

The first line reads `Found output dir: out/` if the directory already exists. The values are illustrative. `Failed to load log files: ...` is printed if the directory cannot be loaded.

## Test

No automated test exists yet for this tool.

## SDK files used

- [InertialSense.h](../../src/InertialSense.h): the umbrella include; the tool uses `cISLogger` through it.
- [ISLogger.h](../../src/ISLogger.h): `cISLogger::LoadFromDirectory()`, `DeviceLogs()` and `ReadData()`.
- [data_sets.h](../../src/data_sets.h): `DID_EVENT`, `did_event_t` and the `EVENT_MSG_TYPE_ID_*` constants.
- [ISComm.h](../../src/ISComm.h): `is_comm_instance_t` and `is_comm_parse_timeout()`, used in the RTCM3 receiver 1 case.
