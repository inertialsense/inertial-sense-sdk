# SDK: Arduino Serial Driver Header

## Introduction
This [Arduino Serial Driver](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/7_Embedded/Arduino/SerialDriver) folder holds a single header, [IsSerialPort.h](./IsSerialPort.h), which provides an SDK compatible port implementation that wraps the Arduino `Serial` class.  It is a code sample, not a sketch: there is no `.ino` file and nothing to compile or run.

## Purpose and Design
`IsSerialPort.h` defines the class `ISArduinoSerialPort`, which derives from the SDK's `base_port_t`.  The constructor takes an Arduino serial object (`Serial_&`), a baud rate (default 921600) and a line configuration (default `SERIAL_8N1`), and assigns static functions to the `base_port_t` function pointers: `portValidate`, `portName`, `portFree`, `portAvailable`, `portRead`, `portWrite`, `portOpen` and `portClose`.  Each of those calls the matching method of the wrapped Arduino serial object, so that SDK code can use the generic port API such as `portWrite()` on an Arduino serial port in the same way it does on any other port.  The comment in the file says this is meant as a model for implementing other derived port types in C++, with type-specific functions such as open and close kept as member functions of the class.

For a full walk-through of writing your own `base_port_t` implementation, see the [Custom Port example](../../../3_Extending/1_Custom_Port).

### Status
No sketch in this repository includes `IsSerialPort.h`.  The comment at the top of the header says about it:

```
 * This may not be functional - The constructor relies on a common base class implementation of Serial_ which
 * may or may not exist.  It seems different implementations for different hardware Implement Serial[n] in a
 * variety of ways which are not all derived from a common Serial class.
```

It has not been compiled as part of this documentation.

## Files

#### Project Files

* [IsSerialPort.h](./IsSerialPort.h)

Note these are local to this folder.

#### SDK Files

* [core/base_port.h](../../../../src/core/base_port.h)

Note files/paths list entries relative to SDK `src/` folder.  The header includes `base_port.h` without the `core/` prefix, so the include path of the project that uses it must reach the SDK `core` folder.

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
