# SDK: Arduino Example Projects

## Introduction
This [Arduino examples folder](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/7_Embedded/Arduino) holds two Arduino sketches that use the SDK's ISComm protocol code on a microcontroller, and one header that wraps an Arduino serial port as an SDK port.  They are not built by CMake or by the ExampleProjects build: you open a sketch in the Arduino IDE, copy the SDK files in with the sketch's import script, and upload it to a board.

## Purpose and Design
The folder has three entries:

| Directory | What it is |
| --- | --- |
| [ReadIS](./ReadIS) | A sketch that requests `DID_INS_1` from a device on `Serial1` and prints it to the serial monitor |
| [IS-Datalogger](./IS-Datalogger) | A sketch that configures a device to stream data and writes the raw bytes it receives to an SD card, started and stopped with a button |
| [SerialDriver](./SerialDriver) | A header, `IsSerialPort.h`, that wraps an Arduino `Serial` object as an SDK port; no sketch in the repository includes it |

Each sketch needs one Inertial Sense device and an Arduino-compatible board.  See each entry's README for its wiring.

### Importing the SDK files
The Arduino IDE compiles files that are inside the sketch folder or an installed library, so the SDK sources are copied into place before the first build.  Each sketch has an `ImportSdkFiles.sh` (Linux and macOS) and an `ImportSdkFiles.bat` (Windows).  Run the one for your system from inside the sketch's own directory, because both find the SDK through the relative path `../../../../src`.  The two sketches need different files and different destinations, and the scripts differ, so they are not interchangeable:

| Script | Copies | Destination |
| --- | --- | --- |
| `ReadIS/ImportSdkFiles.sh` | `data_sets.c`, `data_sets.h`, `ISComm.h`, `ISComm.c`, `ISConstants.h`, `rtk_defines.h`; `core/types.h`; `hw-libs/printf/printf.c` and `printf.h` | `src/ISsdk`, `src/ISsdk/core` and `src/hw-libs/printf` inside the sketch directory |
| `ReadIS/ImportSdkFiles.bat` | the same files | the same folders |
| `IS-Datalogger/ImportSdkFiles.sh` | `data_sets.h`, `data_sets.c`, `ISComm.h`, `ISComm.c`, `ISConstants.h`, `rtk_defines.h`; `core/base_port.c`, `base_port.h`, `msg_logger.h`, `types.h` | `~/Arduino/libraries/IS_SDK` and `~/Arduino/libraries/IS_SDK/core`, an Arduino library folder |
| `IS-Datalogger/ImportSdkFiles.bat` | `data_sets.h`, `ISComm.h`, `ISComm.c`, `ISConstants.h`, `rtk_defines.h` | `src\ISsdk` inside the sketch directory |

`ReadIS.ino` includes `src/ISsdk/ISComm.h`, which matches the destination of its scripts.  `IS-Datalogger.ino` includes plain `ISComm.h`, which the Arduino IDE can find in the `IS_SDK` library folder that its `.sh` script creates.  Its `.bat` script copies a shorter list into `src\ISsdk` instead.  Re-run the script after updating the SDK to refresh the copies.

## Files

#### Project Files

* [ReadIS](./ReadIS)
* [IS-Datalogger](./IS-Datalogger)
* [SerialDriver](./SerialDriver)

Note these are local to this folder.

#### SDK Files

* [ISComm.h](../../../src/ISComm.h)
* [data_sets.h](../../../src/data_sets.h)
* [core/base_port.h](../../../src/core/base_port.h)

Note files/paths list entries relative to SDK `src/` folder.  Each sketch's README lists the full set of SDK files it uses.

## Known Problems
Neither sketch compiles with its import scripts as they are.  See the Known Problems section of the [ReadIS](./ReadIS/README.md) and [IS-Datalogger](./IS-Datalogger/README.md) READMEs for the compile errors.

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
