# IS-Datalogger

A stand-alone data logger. An Arduino sketch asks an Inertial Sense IMX or GPX to stream data sets over a UART and writes the raw bytes it receives to an SD card, for processing later. It is similar to recording PPD logs with the EvalTool, but the bytes are stored unparsed. It is written for an Adafruit Feather M0 Adalogger, which has an SD card slot, and is not built by CMake.

## What you learn

- Sending a Realtime Message Controller request, `DID_RMC` with an `rmc_t` (bits and options), built into a buffer with `is_comm_data_to_buf()` and written to `Serial1`. Sending zero bits and zero options turns the streaming off.
- Selecting what to stream with RMC bits, set in `rmc_t::bits` and `rmc_t::options`.
- Logging without parsing: the sketch uses ISComm only to build the request and stores the received bytes as they arrive.
- Buffered SD writes, a long-press button, status LEDs and a JSON configuration file on the SD card.

## Builds on

[ReadIS](../ReadIS), which introduces the ISComm calls on an Arduino. This sketch uses far less of the parser than ReadIS does.

## Hardware

- 1 Inertial Sense IMX or GPX, with a UART connected to the board's `Serial1`. Connect the board's TX to the device's RX, the board's RX to the device's TX, and share ground. The sketch opens `Serial1` at 921600 baud, so the device's UART must run at that rate. Check your board's pinout for the `Serial1` pins.
- An Adafruit Feather M0 Adalogger, or another Arduino with an SD card on the default pins. The sketch uses these pins: push button on `A0` (to ground), second LED on pin 8, SD card-detect on pin 7, SD chip select on pin 4, and the built-in LED as the red LED.
- A push button between `A0` and ground. The sketch's pin setup uses `INPUT_PULLUP`.
- A microSD card formatted FAT16 or FAT32.
- The earlier documentation recommended a Class 10 card of 8 GB or more.

## Build

1. From this directory run `ImportSdkFiles.sh` (Linux, macOS), which copies the SDK files into `~/Arduino/libraries/IS_SDK`. See the [Arduino overview](../README.md) for the file lists. `ImportSdkFiles.bat` for Windows copies a shorter list into `src\ISsdk` in this directory instead, so it does not set up the `IS_SDK` library that the sketch's `#include "ISComm.h"` relies on.
2. In the Arduino IDE's Library Manager install the `SD` library and the `ArduinoJson` library. The earlier documentation gave the versions `SD` above 1.2.4 and `ArduinoJson` above 7.0.3.
3. Install the board package for your board (for the Adalogger, Adafruit's SAMD package).
4. Open `IS-Datalogger.ino`, select the board and port, then build and upload.

## Run

There are no command-line arguments. Insert the card, power the board and wait a few seconds. The sketch reads `_logger.cfg` from the card root; if the file is missing it writes one with the default values below.

### Configuration

`_logger.cfg` is a JSON file. The default file written by the sketch is:

```json
{"rmc_bits":"0xc000009001353ce2","rmc_options":"0x0","max_file_size":512000,"log_on_startup":true}
```

| Key | Meaning |
| --- | --- |
| `rmc_bits` | Which data sets to stream, as a hexadecimal string or a number. The sketch's default is `0xc000009001353ce2` |
| `rmc_options` | RMC option flags (`RMC_OPTION_*` in [data_sets.h](../../../../src/data_sets.h)), as a hexadecimal string or a number |
| `max_file_size` | Size in bytes after which a new log file is started |
| `log_on_startup` | `true` to start logging at power-up |

If a key is missing from an existing file, the sketch's code falls back to `max_file_size` 4096000 and `log_on_startup` false.

### Operation

- The green LED mirrors the SD card-detect pin and goes off briefly during writes.
- While idle (not logging) the red LED blinks on for about 50 ms once per second.
- Hold the button for longer than 1.2 seconds and release to start or stop logging. When logging starts the sketch increments the log number stored in `_last.mta`, sends the RMC request and opens a new file. When it stops it closes the file and sends the RMC request with zero bits.
- While logging, the red LED is on and flickers off as data arrives. The RMC request is sent again every 60 seconds.
- Data received while not logging is discarded.
- Stop logging before removing power or the card; the earlier documentation warns that turning the device off while logging risks data loss and card corruption.

Log files are written to `log_NNNN/NNNNNNNN.raw` on the card, with a new file number each time `max_file_size` is exceeded.

To see debug messages on the USB serial port, define `DEBUG_LOGGING` at the top of the sketch. The logger then waits for the USB serial port to open before it starts, so do not enable it for stand-alone use.

## Expected output

The sketch prints nothing by default. Its output is the `.raw` files on the card, which contain the bytes the device sent, in the ISB protocol (and anything else sent on that UART).

## Test

Nothing runs this sketch automatically, since it needs a board and an SD card. CI compiles it for the Feather M0 with PlatformIO (`ExampleProjects/tests/compile_arduino_examples.py`); see the [Arduino overview](../README.md). The `platformio.ini` takes the SDK files from `~/Arduino/libraries/IS_SDK`, where `ImportSdkFiles.sh` puts them.

## SDK files used

- [ISComm.h](../../../../src/ISComm.h) and [ISComm.c](../../../../src/ISComm.c): `is_comm_data_to_buf()`.
- [data_sets.h](../../../../src/data_sets.h) and [data_sets.c](../../../../src/data_sets.c): `DID_RMC`, `rmc_t`.
- [ISConstants.h](../../../../src/ISConstants.h) and [rtk_defines.h](../../../../src/rtk_defines.h): definitions used by the headers above.
- [base_port.h](../../../../src/core/base_port.h), [base_port.c](../../../../src/core/base_port.c), [msg_logger.h](../../../../src/core/msg_logger.h) and [types.h](../../../../src/core/types.h): copied by the `.sh` import script.
