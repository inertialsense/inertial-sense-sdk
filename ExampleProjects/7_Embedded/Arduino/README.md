# Arduino Examples

Arduino sketches that use the SDK's ISComm protocol code on a microcontroller. They are not built by CMake or by the ExampleProjects build: open each sketch in the Arduino IDE (version 2 or later), import the SDK files with the sketch's script, and upload it to a board.

| Directory | What it is |
| --- | --- |
| [ReadIS](ReadIS) | Reads `DID_INS_1` from a device on a serial port and prints it to the serial monitor |
| [IS-Datalogger](IS-Datalogger) | Logs a device's raw serial stream to an SD card, started and stopped with a button |
| [SerialDriver](SerialDriver) | A header that wraps an Arduino `Serial` object as an SDK port; no sketch uses it yet |

## Importing the SDK files

The Arduino IDE can only compile files inside the sketch folder or an installed library, so the SDK sources are copied into place before the first build. Each sketch has an `ImportSdkFiles.sh` (Linux and macOS) and an `ImportSdkFiles.bat` (Windows). Run the one for your system from inside the sketch's own directory, because both find the SDK through the relative path `../../../../src`. The sketches need different files and different destinations, so the two scripts are not interchangeable:

| Script | Copies | Destination |
| --- | --- | --- |
| `ReadIS/ImportSdkFiles.sh` | `data_sets.c`, `data_sets.h`, `ISComm.h`, `ISComm.c`, `ISConstants.h`, `rtk_defines.h`; `core/types.h`; `hw-libs/printf/printf.c` and `printf.h` | `src/ISsdk`, `src/ISsdk/core` and `src/hw-libs/printf` inside the sketch directory |
| `ReadIS/ImportSdkFiles.bat` | the same files | the same folders |
| `IS-Datalogger/ImportSdkFiles.sh` | `data_sets.h`, `data_sets.c`, `ISComm.h`, `ISComm.c`, `ISConstants.h`, `rtk_defines.h`; `core/base_port.c`, `base_port.h`, `msg_logger.h`, `types.h` | `~/Arduino/libraries/IS_SDK` and `~/Arduino/libraries/IS_SDK/core`, an Arduino library shared by all sketches |
| `IS-Datalogger/ImportSdkFiles.bat` | `data_sets.h`, `ISComm.h`, `ISComm.c`, `ISConstants.h`, `rtk_defines.h` | `src\ISsdk` inside the sketch directory |

`ReadIS.ino` includes `src/ISsdk/ISComm.h`, matching its scripts. `IS-Datalogger.ino` includes plain `ISComm.h`, which the Arduino IDE finds in the `IS_SDK` library that its `.sh` script creates. Re-run the script after updating the SDK to refresh the copies.

## Builds on

[1_ISComm](../../1_Protocols/1_ISComm), which shows the same ISComm parser with the SDK's C++ port classes.

## Hardware

See each sketch's README. Both sketches need 1 Inertial Sense device and an Arduino-compatible board.

## Known problems

Compiling the imported files for an Adafruit Feather M0 with the current SDK fails for both sketches:

- `ReadIS`: `ImportSdkFiles` copies only `core/types.h` from `src/core`, but `data_sets.h` includes `core/base_port.h` and `ISComm.c` includes `core/msg_logger.h`, so the compiler stops with `fatal error: core/base_port.h: No such file or directory`.
- `IS-Datalogger`: `core/base_port.c` includes `ISUtilities.h`, which the `.sh` script does not copy (`fatal error: ISUtilities.h: No such file or directory`). `IS-Datalogger/ImportSdkFiles.bat` also copies a different file set to a different place than the `.sh`, and has not been tried.

## Test

No automated test exists yet for these sketches. They need a board.
