# Atmel SAMD21 SPI Bridge

An Atmel Start / Microchip Studio project for a SAMD21 microcontroller that reads an Inertial Sense IMX over SPI and forwards what it receives to a computer over USB as a virtual serial (CDC) port. It is bare-metal C that uses the SDK's ISComm parser on a microcontroller that has no operating system. It is not built by CMake or by the ExampleProjects build.

Read "Known limitation" before starting: the ISComm calls in `IS_SPI_Example.c` use an older form of the API than the current `ISComm.h`.

## What you learn

- Driving the IMX's SPI interface from a microcontroller with chip select under software control, in two modes chosen by a pin: fixed-size reads (`SPIReadNoDR()`) or reads gated by the data-ready line (`SPIReadDR()`).
- Why the data-ready reader performs one extra read: the example's comment says data ready goes low one byte early.
- Feeding SPI bytes to the ISComm parser with `is_comm_buffer_parse_messages()` and `is_comm_callbacks_t`, with one callback for ISB data (`parse_isb()`) and one for NMEA (`loadUSBOutBuff()`).
- Re-encoding a parsed ISB packet with `is_comm_write()` for output.
- Encoding a data request with `is_comm_get_data()` (used only in `readEveryXms_requestDIDs()`, which the main loop does not call).
- Bridging to USB with the Atmel Start CDC ACM driver: bytes the computer sends are queued and clocked out to the IMX over SPI.
- Passing bytes through unparsed by defining `DIRECT_PASSTHROUGH`.

## Known limitation

The ISComm calls in `IS_SPI_Example.c` do not match the signatures in the current [ISComm.h](../../../src/ISComm.h):

- `is_comm_init()` is called with three arguments; the header declares four (the last is a packet handler).
- `is_comm_get_data()` and `is_comm_write()` are called with a write-callback and a `comm` instance; the header's versions take a `port_handle_t` first.
- `is_comm_buffer_parse_messages()` is called with a callbacks structure as a fourth argument; the header's version takes three arguments, and `is_comm_callbacks_t` has no `nmea` member.
- `parse_isb()` has the signature `(unsigned int, p_data_t*)`; the header's ISB handler type is `(void*, p_data_t*, port_handle_t)`.

Following the steps below with the current SDK sources will therefore not compile as is. The pin, SPI and USB configuration in the `.atstart` file, and the structure of the main loop, are still the reference for what the example does. Updating the example to the current API is not done yet.

## Builds on

[Linux_SPI_RPi5](../Linux_SPI_RPi5), which reads the same device over SPI from Linux, and [1_Simple_Comms_C](../../1_Protocols/1_Simple_Comms_C), which shows the plain-C ISComm parser.

## Hardware

- 1 Inertial Sense IMX device with its SPI interface wired to the SAMD21.
- A SAMD21G18A board. The previous documentation named the SparkFun SAMD21 Mini Breakout.
- An Atmel-ICE (or other SWD programmer) to flash the board.
- A USB cable from the SAMD21 board to the computer.

Pins configured in `IS_SPI_example.atstart` (device `SAMD21G18A-AF`):

| Label | Pin | Direction | Notes |
| --- | --- | --- | --- |
| `SPI_MOSI` | PA16 | output | SERCOM1 pad 0 |
| `SPI_CLK` | PA17 | output | SERCOM1 pad 1 |
| `SPI_CS` | PA18 | output | driven by software, initially high |
| `SPI_MISO` | PA19 | input | SERCOM1 pad 3 |
| `DATA_READY` | PB09 | input | the IMX's data-ready output |
| `MODE_SELECT` | PA04 | input, pull-down | low: fixed-size reads; high: data-ready reads |
| `USB_DM`, `USB_DP` | PA24, PA25 | USB | CDC ACM virtual serial port |

The SPI master runs at 2 MHz, 8 bit characters, MSB first, clock high when idle and data sampled on the trailing edge (SPI mode 3).

## Build

The project is generated from the `.atstart` file, then the SDK files are added. These steps come from the earlier documentation for this example; they use tools outside this repository and are not re-verified here.

Requirements: Microchip Studio.

1. On <https://start.atmel.com/> choose Load Project From File and select `IS_SPI_example.atstart`, then Export Project, name it `IS_SPI_example` and download the pack (`IS_SPI_example.atzip`). Open it in Microchip Studio.
2. In the project directory delete `atmel_start.h`, `main.c`, `usb_start.c` and `usb_start.h`.
3. Copy these files into the project directory:
   - from this directory: [IS_SPI_Example.h](IS_SPI_Example.h), [IS_SPI_Example.c](IS_SPI_Example.c), [atmel_start.h](atmel_start.h) and [main.c](main.c);
   - from the SDK `src` directory: [ISComm.c](../../../src/ISComm.c), [ISComm.h](../../../src/ISComm.h), [ISConstants.h](../../../src/ISConstants.h), [data_sets.c](../../../src/data_sets.c), [data_sets.h](../../../src/data_sets.h) and [rtk_defines.h](../../../src/rtk_defines.h).
4. Open `IS_SPI_example.atsln`. In Solution Explorer remove `usb_start.c` and `usb_start.h`, then add the copied files with Add, Existing Item.
5. In the project properties under Toolchain, ARM/GNU C Compiler, Symbols, add the symbols `SAMD_ZERO` and `ARM`.
6. Build the solution and program the board with the Atmel-ICE.

Current SDK headers also include `core/types.h` and `core/base_port.h` (from [data_sets.h](../../../src/data_sets.h)), which this file list does not include.

## Run

There are no command-line arguments. Power the SAMD21 and connect its USB port to a computer, where it appears as a serial port. Open that port with a terminal or any program that speaks the Inertial Sense protocol.

The main loop in `IS_SPI_Example()` does the following each pass:

1. Moves bytes received from USB into the SPI output buffer (`checkUSB()`).
2. If `MODE_SELECT` is low, reads 100 bytes from the IMX with `SPIReadNoDR()`. If it is high and `DATA_READY` is high, reads with `SPIReadDR()`, which takes 10 bytes at a time while data ready stays high.
3. Sends any queued output bytes to the IMX over SPI (`unloadSpiOutBuff()`).
4. Parses the received bytes and writes the results to the USB port (`unloadSpiInBuff()`). ISB packets are re-encoded with `is_comm_write()`, NMEA output is copied through, and with `DIRECT_PASSTHROUGH` defined the raw bytes are copied instead.

The 10 ms and 1 ms timer callbacks set a read flag and a millisecond counter used only by the unused `readEveryXms*()` functions.

To get data, send a request from the computer through the USB port, for example an ISB `GET_DATA` request or an NMEA stop-broadcasts command. The example does not request any data itself.

## Expected output

The example prints nothing. Whatever the IMX returns over SPI appears on the USB serial port: re-encoded ISB packets, or NMEA text, or raw bytes with `DIRECT_PASSTHROUGH`.

## Test

No automated test exists yet for this example. It needs a SAMD21 board and an IMX.

## SDK files used

- [ISComm.h](../../../src/ISComm.h) and [ISComm.c](../../../src/ISComm.c): the parser and packet encoder.
- [ISConstants.h](../../../src/ISConstants.h): platform and constant definitions; it tests for `SAMD_ZERO`, one of the symbols the build adds.
- [data_sets.h](../../../src/data_sets.h) and [data_sets.c](../../../src/data_sets.c): data IDs and structures (`DID_INS_1`, `DID_PIMU`, `p_data_t`).
- [rtk_defines.h](../../../src/rtk_defines.h): RTK definitions included by `data_sets.h`.
