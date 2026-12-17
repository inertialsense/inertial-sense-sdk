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
| `ReadIS/ImportSdkFiles.sh` | `data_sets.c`, `data_sets.h`, `ISComm.h`, `ISComm.c`, `ISConstants.h`, `rtk_defines.h`; `core/types.h`, `core/base_port.h`, `core/msg_logger.h`; `hw-libs/printf/printf.c` and `printf.h` | `src/ISsdk`, `src/ISsdk/core` and `src/hw-libs/printf` inside the sketch directory |
| `ReadIS/ImportSdkFiles.bat` | the same files | the same folders |
| `IS-Datalogger/ImportSdkFiles.sh` | `data_sets.h`, `data_sets.c`, `ISComm.h`, `ISComm.c`, `ISConstants.h`, `ISUtilities.h`, `rtk_defines.h`; `core/base_port.c`, `base_port.h`, `msg_logger.h`, `types.h` | `~/Arduino/libraries/IS_SDK` and `~/Arduino/libraries/IS_SDK/core`, an Arduino library shared by all sketches |
| `IS-Datalogger/ImportSdkFiles.bat` | `data_sets.h`, `ISComm.h`, `ISComm.c`, `ISConstants.h`, `rtk_defines.h` | `src\ISsdk` inside the sketch directory |

`ReadIS.ino` includes `src/ISsdk/ISComm.h`, matching its scripts. `IS-Datalogger.ino` includes plain `ISComm.h`, which the Arduino IDE finds in the `IS_SDK` library that its `.sh` script creates. Re-run the script after updating the SDK to refresh the copies.

## Builds on

[1_Simple_Comms_C](../../1_Protocols/1_Simple_Comms_C), which shows the same ISComm parser in plain C.

## Hardware

See each sketch's README. Both sketches need 1 Inertial Sense device and an Arduino-compatible board.

## Test

The sketches cannot be run in automated tests, because there is no board. They are compiled, for the Adafruit Feather M0, by `ExampleProjects/tests/compile_arduino_examples.py`, which CI runs on Linux. For each sketch it runs `ImportSdkFiles.sh` with a temporary `HOME`, then `pio run` using the sketch's `platformio.ini`. The only thing the machine needs is Python 3 with `venv`: PlatformIO is installed into a virtual environment and downloads the board toolchain on first use.

```bash
python3 ../../tests/compile_arduino_examples.py
```

The `platformio.ini` files exist for this check; the Arduino IDE does not use them. `ReadIS/platformio.ini` adds `-Isrc/ISsdk` to the include path, because the copied `base_port.h` includes `ISConstants.h` and `core/types.h` relative to `src/ISsdk`. The Arduino IDE has no equivalent setting, and whether `ReadIS` compiles in the IDE has not been checked.
