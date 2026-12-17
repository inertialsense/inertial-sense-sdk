# Ascii

Talks to an Inertial Sense device with the ASCII (NMEA-style) protocol over a raw serial port. It stops the device's broadcasts, enables the `PINS1` ASCII message, and prints each ASCII sentence it receives. No binary ISB parsing and no device object is involved: the example sends and reads text sentences only.

## What you learn

- Opening a serial port directly with `serialPortPlatformInit()` and `serialPortOpen()`, with no port factory.
- Sending an ASCII command with `portWriteAscii()`. It adds the leading `$`, the checksum and the trailing `\r\n`, so the example passes only the sentence body, for example `"STPB"`.
- The commands used: `STPB` (stop all broadcasts) and `ASCE` (enable ASCII broadcasts). The `ASCE` fields are an options value followed by pairs of message ID and period; the source comments list the message IDs (`PIMU`, `PINS1`, `PGPSP`, `GNGGA` and others). `PERS` (save persistent messages) is in the source inside an `#if 0` block.
- Reading validated sentences with `serialPortReadAscii()`, which returns a sentence that starts with `$`, ends with CR LF and has a correct checksum, and ignores sentences that fail the checksum.

## Builds on

[1_ISComm](../1_ISComm), which uses the binary protocol on the same kind of serial port. This example does the equivalent over the ASCII protocol.

## Hardware

1 Inertial Sense device (IMX-5 or similar) connected to a serial port or USB serial port. No external service.

## Build

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `build/1_Protocols/2_Ascii/ISAsciiExample`.

Or on its own:

```bash
cmake -S 1_Protocols/2_Ascii -B build
cmake --build build
```

On Linux install the libusb development package first (`sudo apt install libusb-1.0-0-dev`), and add your user to the `dialout` group to open serial ports (`sudo usermod -a -G dialout $USER`, then log out and in).

## Run

```
ISAsciiExample <port>
```

| Argument | Meaning |
| --- | --- |
| `<port>` | The serial port of the device, for example `/dev/ttyACM0` or `COM5`. Required. |

The baud rate is fixed in the source at `IS_BAUDRATE_921600`. Without the argument the program prints a usage line and exits with -1. It exits with -2 if the port cannot be opened, -3 if the `STPB` write fails and -4 if the `ASCE` write fails.

```bash
./ISAsciiExample /dev/ttyACM0
```

The program does not exit by itself: the read loop runs while a variable that nothing clears is set, so stop it with Ctrl+C.

The command to enable is the string `asciiMessage` in `main()`. It is `ASCE,0,3,1`: options 0 (the port the command arrives on), message ID 3 (`PINS1`) with a period of 1. The source holds two other `ASCE` strings as comments (`PINS1` and `PGPSP`, and `PIMU` with `GNGGA`) that you can swap in.

## Expected output

Each received sentence is printed on its own line as received. With the default `ASCE` command the lines are `PINS1` sentences, which have the form:

```
$PINS1,<fields>*<checksum>
```

The field list and units of each sentence are in the Inertial Sense user manual; the example does not decode them.
## Test

No automated test exists yet for this example.

## SDK files used

- [serialPortPlatform.h](../../../src/serialPortPlatform.h): `serialPortPlatformInit()`.
- [serialPort.h](../../../src/serialPort.h): `serialPortOpen()` and `serialPortReadAscii()`.
- [core/base_port.h](../../../src/core/base_port.h): `portWriteAscii()`.
- [ISComm.h](../../../src/ISComm.h): `IS_BAUDRATE_921600`.
- [protocol_nmea.h](../../../src/protocol_nmea.h): the NMEA message encoders and the `$STPB` and `$PERS` command definitions the commands correspond to.
