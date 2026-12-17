# ReadIS

An Arduino sketch that reads Inertial Sense binary (ISB) data from a device and prints the `DID_INS_1` position and attitude to the serial monitor. It is the smallest sketch for the ISComm parser on a microcontroller. It is not built by CMake.

## What you learn

- Initialising the parser with `is_comm_init()` and a static receive buffer, then enabling ISB and NMEA parsing with `is_comm_enable_protocol()`.
- Building a request into a buffer with `is_comm_get_data_to_buf()` and sending it with `Serial1.write()`.
- Feeding received bytes to `is_comm_parse_byte()` one at a time and acting on `_PTYPE_INERTIAL_SENSE_DATA`.
- Reading the decoded message from `comm.rxPkt` (`dataHdr.id` and `data.ptr`) and casting it to `ins_1_t`.
- Checking that `double` is 64 bits wide, which the SDK requires.

## Builds on

[1_Simple_Comms_C](../../../1_Protocols/1_Simple_Comms_C), which uses the same parser in plain C.

## Hardware

- 1 Inertial Sense device, connected to the board's `Serial1`. The sketch's header comment names port H4 of the device.
- An Arduino-compatible board with a second serial port (`Serial1`) and the USB serial port (`Serial`) for the monitor. The sketch does not name a board.
- Both ports run at 115200 baud, so the device's serial port must be set to 115200.

## Build

1. From this directory run `ImportSdkFiles.sh` (Linux, macOS) or `ImportSdkFiles.bat` (Windows). It copies the SDK files into `src/ISsdk` and `src/hw-libs/printf` in this folder. See the [Arduino overview](../README.md) for the file lists.
2. Open `ReadIS.ino` in the Arduino IDE, select your board and port, then build and upload.

## Run

There are no arguments. After upload, open the Serial Monitor at 115200 baud. The sketch prints `initializing`, stops all broadcasts on the device, then requests `DID_INS_1`.

## Expected output

After `initializing`, one line per `DID_INS_1` message. The values are illustrative.

```
Lat: 40.123456	, Lon: -111.123456	, Alt: 1400.00	, roll: 0.10	, pitch: -0.20	, yaw: 	90.00
```

The code prints `, yaw: ` followed by a tab and then the value. A message with another data ID prints `Got an unexpected message DID: <n>`. If `double` is not 8 bytes the sketch prints `Inertial Sense SDK requires 64 bit double support` and stops.

## Test

Nothing runs this sketch automatically, since it needs a board. CI compiles it for the Feather M0 with PlatformIO (`ExampleProjects/tests/compile_arduino_examples.py`); see the [Arduino overview](../README.md). To run the same compile by hand, run `ImportSdkFiles.sh` here and then `pio run`.

## SDK files used

- [ISComm.h](../../../../src/ISComm.h) and [ISComm.c](../../../../src/ISComm.c): the parser and request encoder.
- [data_sets.h](../../../../src/data_sets.h) and [data_sets.c](../../../../src/data_sets.c): `ins_1_t` and the `DID_*` constants.
- [ISConstants.h](../../../../src/ISConstants.h) and [rtk_defines.h](../../../../src/rtk_defines.h): definitions used by the headers above.
- [types.h](../../../../src/core/types.h), [base_port.h](../../../../src/core/base_port.h) and [msg_logger.h](../../../../src/core/msg_logger.h): copied into `src/ISsdk/core`. `data_sets.h` and `ISComm.c` include them.
- [printf.h](../../../../hw-libs/printf/printf.h) and [printf.c](../../../../hw-libs/printf/printf.c): copied by the import script.
