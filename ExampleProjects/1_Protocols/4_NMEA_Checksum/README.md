# NMEA Checksum

Reads a text file of NMEA sentences, one per line, recomputes each sentence's checksum and reports every line whose stored checksum does not match. It needs no device and no serial port, and it does not call the SDK; it shows how the NMEA checksum is calculated.

## What you learn

- How an NMEA checksum is formed: `ASCIIComputeChecksum()` XORs every byte between the leading `$` and the `*`.
- How `main()` picks the checksum out of a sentence: the two hex digits at the end of the line, converted with `strtol()` in base 16. The bytes that are summed are everything after the `$` up to, but not including, the `*` and the two digits.
- Checking a capture of device output offline, for example to find corrupted lines.

## Builds on

[3_Ascii](../3_Ascii), which sends and receives NMEA sentences, and where the SDK adds and validates the checksum for you.

## Hardware

None. The example reads files only.

## Build

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `build/1_Protocols/4_NMEA_Checksum/IS_NMEAProtocolCheckSum`.

Or on its own:

```bash
cmake -S 1_Protocols/4_NMEA_Checksum -B build
cmake --build build
```

On Linux install the libusb development package first (`sudo apt install libusb-1.0-0-dev`); the example is built like the others, although it does not use a port.

## Run

```
IS_NMEAProtocolCheckSum [file]
```

| Argument | Meaning |
| --- | --- |
| `file` | The text file to check. Optional. |

The default is the path `../../../NMEAReads/Serial38400.txt`, relative to the directory the program is started from. It does not point at the `NMEAReads` directory from the build locations above, so pass the path explicitly. From this directory, after the standalone build:

```bash
./build/IS_NMEAProtocolCheckSum NMEAReads/Serial38400.txt
```

The [NMEAReads](NMEAReads) directory holds six captures of device output, one sentence per line, named by connection type and baud rate: `Serial38400.txt`, `Serial230400.txt`, `Serial921600.txt`, `USB38400.txt`, `USB230400.txt` and `USB921600.txt`.

The program has no check that the file opened. A path that does not exist behaves as an empty file and reports no mismatches.

## Expected output

The program prints the file name, then one block for each mismatching line, then a summary. The formats in the source are:

```
File name: NMEAReads/Serial38400.txt
Mismatch 1:
Line: 123 Expected: 15 Calculated: 21
String:
$GPGSV,...*0F

Run finished with 32370 lines run with 1 checksum mismatches!
```

The mismatch block is printed only when a line fails, and the numbers above are illustrative; `Expected` and `Calculated` are printed in decimal. The line counter starts at 1, so the count in the summary is one more than the number of lines read. A file with no bad lines prints only the file name and the summary with 0 mismatches.

## Test

`ctest` runs `example.nmea_checksum.Serial38400`. It runs the example on `NMEAReads/Serial38400.txt` from this directory and requires the output to equal `ExampleProjects/tests/expected/nmea_checksum_Serial38400.txt`. That capture's last line is cut off mid-sentence, with no checksum and no line ending, so the expected output holds one mismatch.

## SDK files used

None. The example includes only standard library headers. The SDK's own NMEA code is in [protocol_nmea.h](../../../src/protocol_nmea.h).
