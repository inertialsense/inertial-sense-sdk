# Custom Port (CustomVirtual)

Shows how to add your own transport to the SDK. It implements a `base_port_t` port backed by a ring buffer, wraps it in a `PortFactory`, registers the factory with the `PortManager`, and runs a write and read-back test through the port. The port is a loopback, so the example needs no hardware.

## What you learn

- Extending `base_port_t` with your own struct (`custom_port_t` in [custom_virtual_port.h](custom_virtual_port.h)) and filling in its function pointers: `portRead`, `portWrite`, `portFree`, `portAvailable`, `portName` and `portValidate`. `initCustomPort()` in [custom_virtual_port.cpp](custom_virtual_port.cpp) does this and sets `PORT_FLAG__VALID` and `PORT_FLAG__OPENED`.
- Backing a port with the SDK ring buffer: `ringBufInit()`, `ringBufWrite()`, `ringBufRead()`, `ringBufUsed()` and `ringBufFree()`.
- Subclassing `PortFactory` ([CustomVirtualPortFactory.h](CustomVirtualPortFactory.h)) and implementing its four required methods in [CustomVirtualPortFactory.cpp](CustomVirtualPortFactory.cpp): `locatePorts()`, `validatePort()`, `bindPort()` and `releasePort()`.
- Registering the factory with `PortManager::addPortFactory()`, finding ports with `PortManager::discoverPorts()` and fetching one by name with `PortManager::getPort()` ([main.cpp](main.cpp)).
- Using the port through the generic handle API instead of the concrete type: `portIsValid()`, `portIsOpened()`, `portFree()`, `portWrite()`, `portAvailable()`, `portRead()` and `portName()`.
- Writing SDK log messages with `log_msg(IS_LOG_PORT_FACTORY, ...)` and setting the verbosity with `IS_SET_LOG_LEVEL()`.

## How it fits together

`main()` registers `CustomVirtualPortFactory` with the `PortManager` and asks the manager to discover ports. The factory reports two virtual ports, `TEST0` and `TEST1`, and the manager calls `bindPort()` for each. `bindPort()` allocates a `custom_port_t` and initialises it as a loopback. `main()` looks up the port named on the command line, writes a message to it and reads the same bytes back.

```mermaid
graph TD
   A[[main]] --> F[[loopback test]]
   A -.-> D(base_port_t)
   A -.-> B(CustomVirtualPortFactory)
   B -.-> C(custom_port_t)
   B-.-> E(PortFactory)
   C -.-> D
   C -.-> G(ring_buf_t)
   A -.-> H(PortManager)
   B ~~~ H
   F <--> D
```

Points worth knowing before you copy the pattern:

- `validatePort()` accepts only the port type `PORT_TYPE__LOOPBACK | PORT_TYPE__COMM` and names that match the regular expression `^TEST([0-9]+)$` with an index below the number of entries in the factory's `portNames` array (two). `locatePorts()` passes the same type to the `PortManager`.
- `locatePorts()` only reports ports whose name fully matches the regular expression it is given. `main()` uses the `PortManager::discoverPorts()` default pattern, `(.+)`, which matches both names.
- `customPortWrite()` writes into the port's own ring buffer and `customPortRead()` reads from it, which is what makes the port a loopback. A write that does not fit returns `PORT_ERROR__WRITE_FAILURE`.
- `main()` never calls `releasePort()` itself. The `PortManager` destructor closes and releases every port it knows about when the program exits.
- The example uses `PortManager` and `PortFactory` only. It does not create an `ISDevice`, so no device protocol runs over the port; the next example, [3_Extending/2_Custom_Device](../2_Custom_Device), adds a device on top of the SDK's serial ports.

## Builds on

[2_Devices/2_Simple_Discovery](../../2_Devices/2_Simple_Discovery), which uses `PortManager` and `DeviceManager` with the SDK's own serial port factory. This example replaces the serial factory with one you write.

## Hardware

None. The port is a software loopback.

## Build

Prerequisite on Linux: `sudo apt install libusb-1.0-0-dev`.

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `CustomVirtual`, under `build/3_Extending/1_Custom_Port/`.

Or on its own:

```bash
cmake -S 3_Extending/1_Custom_Port -B build
cmake --build build
```

## Run

```
CustomVirtual <port name>
```

| Argument | Meaning |
| --- | --- |
| `<port name>` | The virtual port to use: `TEST0` or `TEST1`. Required. |

```bash
./CustomVirtual TEST0
```

Without an argument the program prints a usage line and returns -1. A name the factory did not report (for example `TEST5`) prints `Failed to allocate port` and returns -2.

## Expected output

The output does not depend on any external state. For `TEST0` it is:

```
Attempting to bind and use virtual port TEST0
Attempting to send msg 'IMPORTANT MESSAGE'
Loopback test good on comm port 'TEST0', 17 bytes sent/recvd
Program complete, see inertial_sense.log for more results details
```

The program sleeps for one second between the write and the read, so the third line appears about a second after the second. If the bytes read back differ from the bytes written, the third line is instead `Loopback test FAIL on comm port 'TEST0', wrote <n>, read <n>`.

The factory's `log_msg()` calls (locating ports, binding and releasing each port) go to the SDK logger, whose default output on Linux and Windows is the file `inertial_sense.log` in the working directory, not the console.

## Test

`ctest` runs `example.custom_port_loopback.TEST0`. It runs the example on `TEST0` from the build directory, where the program writes `inertial_sense.log`, and requires the output to equal `ExampleProjects/tests/expected/custom_port_TEST0.txt`.

## SDK files used

- [core/base_port.h](../../../src/core/base_port.h): `base_port_t`, the `PORT_TYPE__*`, `PORT_FLAG__*` and `PORT_ERROR__*` constants, and the `port*()` handle functions.
- [PortFactory.h](../../../src/PortFactory.h): the `PortFactory` base class.
- [PortManager.h](../../../src/PortManager.h): `PortManager`, which keeps the list of discovered ports.
- [ring_buffer.h](../../../src/ring_buffer.h): the ring buffer behind the virtual port.
- [com_manager.h](../../../src/com_manager.h): `comm_port_t`, which `custom_port_t` includes in a union with `base_port_t`.
- [core/msg_logger.h](../../../src/core/msg_logger.h): `log_msg()` and `IS_SET_LOG_LEVEL()`.
- [ISUtilities.h](../../../src/ISUtilities.h): `SLEEP_MS()` and the time helpers.
