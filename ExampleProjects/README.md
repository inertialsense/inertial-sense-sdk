# SDK Example Projects

Examples of using the Inertial Sense SDK with <a href="https://inertialsense.com">Inertial Sense</a> products (IMX, GPX and related devices). They are numbered in learning order: each group builds on the one before it, introducing more of the SDK.

## Examples

| Example | What it shows | Devices needed |
| --- | --- | --- |
| [1_Protocols/1_Simple_Comms_C](1_Protocols/1_Simple_Comms_C) | Parse ISB data with ISComm in pure C99, for constrained systems | None to replay a recording, 1 to run live |
| [1_Protocols/2_ISComm](1_Protocols/2_ISComm) | The same ISB protocol in C++ with the SDK's ports | 1 |
| [1_Protocols/3_Ascii](1_Protocols/3_Ascii) | NMEA (ASCII) communications over a serial port | 1 |
| [1_Protocols/4_NMEA_Checksum](1_Protocols/4_NMEA_Checksum) | NMEA checksum verification on recorded data | None |
| [2_Devices/1_Minimal_ISDevice](2_Devices/1_Minimal_ISDevice) | Bind one port to one `ISDevice` and stream data | 1 (IMX-5) |
| [2_Devices/2_Simple_Discovery](2_Devices/2_Simple_Discovery) | Find ports and devices with `PortManager` and `DeviceManager` | 1 (IMX) |
| [3_Extending/1_Custom_Port](3_Extending/1_Custom_Port) | A custom port and `PortFactory` (a loopback virtual port) | None |
| [3_Extending/2_Custom_Device](3_Extending/2_Custom_Device) | A custom `ISDevice` and `DeviceFactory` | 1 (IMX) |
| [4_Logging/1_Logger](4_Logging/1_Logger) | Log device data with the `InertialSense` class | 1 |
| [4_Logging/2_Log_Write](4_Logging/2_Log_Write) | Write a log with `cISLogger` from a raw port | 1 |
| [4_Logging/3_Log_Read](4_Logging/3_Log_Read) | Read a log back with `cISLogger` | None (needs a log) |
| [5_Firmware/1_Device_FwUpdate](5_Firmware/1_Device_FwUpdate) | Update the firmware of an IMX-5 | 1 (IMX-5), plus a `.fpkg` |
| [6_Precision_Positioning/1_RTK_Rover_NTRIP](6_Precision_Positioning/1_RTK_Rover_NTRIP) | An RTK rover fed by an NTRIP caster | 1, plus an NTRIP caster and account |
| [7_Embedded/Linux_SPI_RPi5](7_Embedded/Linux_SPI_RPi5) | SPI host on Linux (Raspberry Pi 5), C++ and Python | 1 (IMX), wired by SPI |
| [7_Embedded/Atmel_SAMD21_SPI](7_Embedded/Atmel_SAMD21_SPI) | SPI host on an Atmel SAMD21 (Microchip Studio project; written for an older ISComm API, see its README) | 1 (IMX), wired by SPI |
| [7_Embedded/Arduino](7_Embedded/Arduino) | UART data reader and SD card datalogger sketches | 1, wired by UART |

Not every example is built by CMake: the Atmel and Arduino projects use their own toolchains.

For a command line tool that covers most of these functions, see [cltool](../cltool). A register comparison utility for logs is in [tools/log_regcmp](../tools/log_regcmp).

## Compile & Run (Linux/Mac)

The following steps build every CMake-based example in one build.

1. Install the dependencies
   ``` bash
   sudo apt update && sudo apt install build-essential cmake libusb-1.0-0-dev
   ```
2. Configure and build from this directory. The build directory must be named `build` (or `cmake-build-*`): the SDK library is built into a directory of the same name at the SDK root, and those names are ignored by git.
   ``` bash
   cd inertial-sense-sdk/ExampleProjects
   cmake -S . -B build
   cmake --build build
   ```
3. If necessary, add the current user to the "dialout" group to read and write the USB serial ports. In some cases ModemManager must be disabled to prevent it interfering with serial communication.
   ```bash
   sudo usermod -a -G dialout $USER
   sudo usermod -a -G plugdev $USER
   sudo systemctl disable ModemManager.service && sudo systemctl stop ModemManager.service
   (reboot computer)
   ```
4. Run an executable. Each example's README gives its arguments.
   ``` bash
   ./build/2_Devices/1_Minimal_ISDevice/ISDeviceBasics1 /dev/ttyACM0
   ```

An example also builds on its own: `cmake -S 1_Protocols/1_Simple_Comms_C -B build`.

## Compile & Run (Windows, Visual Studio)

1. Install Visual Studio with the "Desktop development with C++" workload, which includes the CMake tools.
2. Open the folder `inertial-sense-sdk/ExampleProjects/` in Visual Studio (Open a local folder).
3. Build All.
4. Run an executable, for example
   ``` bash
   C:\inertial-sense-sdk\ExampleProjects\build\...\ISDeviceBasics1.exe COM3
   ```

## Tests

Examples that have an automated test register it with CTest. After building, run it from the build directory:

``` bash
cd build
ctest --output-on-failure
```

The tests run without a device. The test scripts are in [tests](tests).

## Adding an example

1. Create `<N_Group>/<N_Name>/` with the source, a `CMakeLists.txt` and a `README.md` that follows the other READMEs: what you learn, what it builds on, the hardware it needs (a device count and any external service), how to build and run it, and its expected output.
2. In the `CMakeLists.txt`, call `is_add_example()` from [cmake/is_example.cmake](cmake/is_example.cmake) as the other examples do.
3. Add the directory to `IS_EXAMPLE_DIRS` in [CMakeLists.txt](CMakeLists.txt). The configure step fails for a directory that has a `CMakeLists.txt` but is in neither `IS_EXAMPLE_DIRS` nor `IS_EXAMPLE_DIRS_EXCLUDED`, so an example cannot be left out of the build by mistake.

## Summary

That covers the basics of setting up and talking to <a href="https://inertialsense.com">Inertial Sense</a> products. If this doesn't cover everything you need, reach out on the <a href="https://github.com/inertialsense/inertial-sense-sdk">inertial-sense-sdk</a> GitHub repository.
