# SDK Example Projects

The following example projects are provide with the SDK to demonstrate various capabilities of the <a href="https://inertialsense.com">InertialSense</a> products (uINS, uAHRS, and uIMU) and the Inertial Sense SDK.

## Example Projects

The examples are numbered in the order they are best read: each group builds on the one before it.

* [ISComm](1_Protocols/1_ISComm) - How to communicate using the InertialSense binary protocol using the SDK.
* [Ascii](1_Protocols/2_Ascii) - How to communicate using the NMEA protocol using the SDK.
* [Minimal ISDevice](2_Devices/1_Minimal_ISDevice) - How to bind one port to one `ISDevice` and stream data.
* [Simple Discovery](2_Devices/2_Simple_Discovery) - How to find ports and devices with `PortManager` and `DeviceManager`.
* [Custom Port](3_Extending/1_Custom_Port) - How to implement a custom port and `PortFactory`.
* [Custom Device](3_Extending/2_Custom_Device) - How to implement a custom `ISDevice` and `DeviceFactory`.
* [Logger](4_Logging/1_Logger) - How to data log using the `InertialSense` class.
* [Log Write](4_Logging/2_Log_Write) - How to write a log with `cISLogger` from a raw port.
* [Log Read](4_Logging/3_Log_Read) - How to read a log with `cISLogger`.
* [Device Firmware Update](5_Firmware/1_Device_FwUpdate) - How to update the firmware of an IMX-5.
* [RTK Rover (NTRIP)](6_Precision_Positioning/1_RTK_Rover_NTRIP) - How to feed an RTK rover from an NTRIP caster.
* [Linux SPI (Raspberry Pi 5)](7_Embedded/Linux_SPI_RPi5) - How to read a device over SPI from a Linux host.
* [Atmel SAMD21 SPI](7_Embedded/Atmel_SAMD21_SPI) - How to read a device over SPI from an Atmel SAMD21.
* [Arduino](7_Embedded/Arduino) - UART data reader and SD card datalogger sketches.
* [CLTool](../cltool) - A multipurpose command line tool capable of most common functionalities, including those of the example projects.
* [Log register comparison tool](../tools/log_regcmp) - A utility that compares register data in logs; it is built with the examples but is a tool, not a teaching example.

## Compile & Run (Linux/Mac)

The following steps will build executables for all of the example projects.

1. Install necessary dependencies
   ``` bash
   sudo apt update && sudo apt install libusb-1.0-0-dev
   ```
2. Create build directory
   ``` bash
   cd inertial-sense-sdk/ExampleProjects
   mkdir build
   ```
3. Run cmake from within build directory
   ``` bash
   cd build
   cmake ..
   ```
4. Compile using make
    ``` bash
    make
    ```
5. If necessary, add current user to the "dialout" group to read and write to the USB serial communication ports.  In some cases the Modem Manager must be disabled to prevent interference with serial communication. 
   ```bash
   sudo usermod -a -G dialout $USER
   sudo usermod -a -G plugdev $USER
   sudo systemctl disable ModemManager.service && sudo systemctl stop ModemManager.service
   (reboot computer)
   ```
6. Run executable
   ``` bash
   ./[GROUP]/[EXAMPLE]/[EXECUTABLE] /dev/ttyUSB0
   ```
## Compile & Run (Windows MS Visual Studio)

The following steps will build executables for all of the example projects.

1. [Install and Configure Visual Studio](../getting-started/#installing-and-configuring-visual-studio)
2. Open the project folder in Visual Studio: Open a local folder -> inertial-sense-sdk/ExampleProjects/
3. Build All
4. Run executable
   ``` bash
   C:\inertial-sense-sdk\ExampleProjects\[PROJECT]\...\[EXECUTABLE.EXE] COM3
   ```

## Summary

That covers all the basic functionality you need to set up and talk to <a href="https://inertialsense.com">InertialSense</a> products.  If this doesn't cover everything you need, feel free to reach out to us on the <a href="https://github.com/inertialsense/inertial-sense-sdk">inertial-sense-sdk</a> github repository, and we will be happy to help.
