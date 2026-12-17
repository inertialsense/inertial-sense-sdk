# Simple Comms (pure C)

The smallest example of the SDK's protocol layer. It receives Inertial Sense binary (ISB) data, parses it with the ISComm parser and prints the decoded messages. It is plain C99, so it shows how to use the protocol on constrained systems (embedded targets and similar) that have no modern C++ compiler.

## What you learn

- Initialising the ISComm parser with `is_comm_init()` and a receive buffer, and enabling only the ISB protocol with `is_comm_set_protocol_mask()`.
- Feeding received bytes to the parser one at a time with `is_comm_parse_byte()` and acting on a completed packet (`_PTYPE_INERTIAL_SENSE_DATA`).
- Reading a decoded message with `is_comm_to_isb_p_data()` and `is_comm_copy_to_struct()`.
- Asking a device for data with `is_comm_get_data_to_buf()`, which encodes the request into a plain buffer so no SDK port object is needed.

All byte I/O is in two functions, `readBytes()` and `writeBytes()`, in `simple_comms.c`. Porting the example to another target means replacing those two.

## Pure C

- Every file this example compiles is `.c` or `.h`: `simple_comms.c` plus the SDK's `src/ISComm.c` and `src/data_sets.c`. The SDK library, which is C++, is not linked.
- The CMake project is declared `LANGUAGES C`, so no C++ compiler is needed to build it, and a source that is not a `.c` file fails the configure.
- It is built as C99 with compiler extensions off (`-std=c99`). C99 is the lowest standard the SDK's C sources compile under: `ISComm.c` does not compile as C89, because of `//` comments, declarations mixed with code and trailing enum commas.
- The example makes no heap allocations.

## Builds on

Nothing. It is the first example. [2_ISComm](../2_ISComm) shows the same protocol in C++ with the SDK's port classes, and the examples after it use the SDK's `ISDevice` and port classes.

## Hardware

None to replay a recording. A live run needs one Inertial Sense device (IMX-5 or similar) on a serial port, or reachable over a TCP connection.

## Build

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

Or on its own, with only a C compiler:

```bash
cmake -S 1_Protocols/1_Simple_Comms_C -B build
cmake --build build
```

Or directly, with no CMake, from the SDK root:

```bash
gcc -std=c99 -Wall -Wextra -Isrc ExampleProjects/1_Protocols/1_Simple_Comms_C/simple_comms.c src/ISComm.c src/data_sets.c -lm -o simple_comms
```

## Run

```
simple_comms <source> [-n <ins count>] [-t <seconds>] [-b <baud>] [-r <record file>]
```

| Argument | Meaning |
| --- | --- |
| `<source>` | A file of recorded device bytes (`-` for standard input), a serial device such as `/dev/ttyACM0`, or `tcp://host:port` |
| `-n` | Stop after this many `DID_INS_1` messages (default: no limit) |
| `-t` | Seconds to read from a live source (default 10) |
| `-b` | Serial baud rate: 115200, 230400, 460800 or 921600 (default 921600) |
| `-r` | Also write the received bytes to this file, so they can be replayed later |

Serial and TCP sources use POSIX calls and have been tested on Linux only. On Windows the example reads recorded files only.

Replay the recording that ships with the example:

```bash
./simple_comms ../../tests/data/imx5_ins_stream.bin
```

Read from a live device and record what it sends:

```bash
./simple_comms /dev/ttyACM0 -n 10 -r my_capture.bin
```

## Expected output

Replaying `ExampleProjects/tests/data/imx5_ins_stream.bin`, a recording of an IMX-5 sitting on a bench, prints one `DEV_INFO` line, one `INS_1` line for each of the 12 messages, and a summary:

```
DEV_INFO serial=827017254 hardware=5.0.5 firmware=3.2.0.221
INS_1 tow=1080.433 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.36,0.10,12.29
INS_1 tow=1081.133 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.36,0.10,12.58
INS_1 tow=1081.833 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.37,0.10,11.95
INS_1 tow=1082.533 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.37,0.10,12.35
INS_1 tow=1083.233 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.37,0.09,12.30
INS_1 tow=1083.933 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.37,0.09,12.42
INS_1 tow=1084.633 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.36,0.09,12.47
INS_1 tow=1085.333 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.36,0.09,12.31
INS_1 tow=1086.033 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.35,0.09,12.47
INS_1 tow=1086.733 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.36,0.10,12.50
INS_1 tow=1087.433 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.36,0.10,12.37
INS_1 tow=1088.133 lla=0.0000000,0.0000000,0.00 rpy_deg=-0.36,0.10,12.15
Done: 13 ISB packets, 12 INS_1 messages, 0 parse errors
```

The `lla` values are zero because the device had no GNSS position when it was recorded. A live run prints the same kinds of lines with the device's own values.

## Test

`ctest` runs two tests from the build directory:

- `example.simple_comms_c_replay` replays `tests/data/imx5_ins_stream.bin` and requires the output to equal `tests/expected/simple_comms_c.txt`.
- `example.simple_comms_c_is_pure_c` configures the example and requires that every compiled source is a `.c` file built with `-std=c99` and that no C++ compiler is configured.

## SDK files used

- [ISComm.h](../../../src/ISComm.h) and [ISComm.c](../../../src/ISComm.c): the parser and the request encoder.
- [data_sets.h](../../../src/data_sets.h) and [data_sets.c](../../../src/data_sets.c): the data IDs and structures, here `DID_DEV_INFO` (`dev_info_t`) and `DID_INS_1` (`ins_1_t`).
