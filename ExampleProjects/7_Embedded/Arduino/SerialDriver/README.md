# SerialDriver

`IsSerialPort.h` is a header-only class, `ISArduinoSerialPort`, that wraps an Arduino `Serial` object so it can be used as an SDK port (`base_port_t`). The idea is that SDK calls such as `portWrite()` and `portRead()` work on an Arduino serial port the same way they do on any other port. It is not an example sketch and is not built by CMake.

No sketch in this repository includes it. [ReadIS](../ReadIS) and [IS-Datalogger](../IS-Datalogger) call `Serial1` directly. The header's own comment says it may not be functional, because the constructor relies on a common `Serial_` base class that not every Arduino core provides.

## What it contains

- A port class derived from `base_port_t`, with static functions for validate, name, free space, available bytes, read, write, open and close, which it installs as the port's function pointers.
- A constructor taking a `Serial_` reference, a baud rate (default 921600) and a line configuration (default `SERIAL_8N1`).
- The port types it reports: `PORT_TYPE__UART | PORT_TYPE__HDW`.

## Builds on

Nothing in this directory. It uses the port interface in [base_port.h](../../../../src/core/base_port.h), which the [Arduino overview](../README.md) copies for IS-Datalogger.

## Hardware

None to compile it. Using it needs an Arduino-compatible board with a hardware serial port.

## Test

No automated test exists yet.

## SDK files used

- [base_port.h](../../../../src/core/base_port.h): `base_port_t`, `port_handle_t` and the port function-pointer types.
