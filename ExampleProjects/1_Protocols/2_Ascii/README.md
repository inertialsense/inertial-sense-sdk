# SDK: ASCII Communications Example Project

## Introduction
This [ISAsciiExample](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/1_Protocols/2_Ascii) project demonstrates ASCII (NMEA-style) communications with the <a href="https://inertialsense.com">InertialSense</a> products (IMX and GPX) using the Inertial Sense SDK.  It needs one Inertial Sense device connected to the computer through a serial or USB serial port.

## Purpose and Design
The Inertial Sense ASCII protocol is based on the [NMEA 0183](https://en.wikipedia.org/wiki/NMEA_0183) protocol.  Each message starts with `$`, ends with a checksum and a `\r\n` newline, and is plain text, so it can be read on a terminal as well as parsed by your application.  The simple communications interface in ISComm does not require any of the com manager APIs, so this example is suitable for simple or lightweight scenarios and small embedded platforms.

Our example opens the serial port named on the command line, stops any broadcasts that are already running on the device, asks the device to stream one ASCII message with the `ASCE` command, and then prints every ASCII line it reads from the port until the program is ended.  Writing is done with `portWriteAscii()`, which adds the leading `$`, the checksum and the newline for you, and reading is done with `serialPortReadAscii()`.

See this dependency (dashed) and process (solid) diagram for an overview:
```mermaid
graph TD
   A[[main]] --> B[[ASCII read loop]]
   A -.-> C(serialPortPlatformInit / serialPortOpen)
   A -.-> D(portWriteAscii)
   C -.-> E(serial_port_t)
   B -.-> F(serialPortReadAscii)
   F -.-> E
   D -.-> E
```

## Documentation Usage and Project Navigation
In the [Implementation](#implementation) section of this README, you will find a series of sub-sections called Steps, which you may follow in order.  These Steps provide a guided tour of the project file and outline a process for how you might go about writing your own application that uses the ASCII protocol.  You are not being asked to write any new code, as the example is already fully functional, but rather being shown what each piece does and why it is there.

Each Step corresponds to a commented section in [ISAsciiExample.cpp](./ISAsciiExample.cpp), which is tagged like this:
```C++
// STEP 6: Handle received data
```

The code excerpts in this README are copied from that file.  Please refer to the source file directly for the complete code.

## Files

#### Project Files

* [ISAsciiExample.cpp](./ISAsciiExample.cpp)

Note these are local to this folder.

#### SDK Files

* [data_sets.c](../../../src/data_sets.c)
* [data_sets.h](../../../src/data_sets.h)
* [ISComm.c](../../../src/ISComm.c)
* [ISComm.h](../../../src/ISComm.h)
* [ISConstants.h](../../../src/ISConstants.h)
* [serialPort.c](../../../src/serialPort.c)
* [serialPort.h](../../../src/serialPort.h)
* [serialPortPlatform.c](../../../src/serialPortPlatform.c)
* [serialPortPlatform.h](../../../src/serialPortPlatform.h)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Add Includes
Include the ISComm header, which provides the ASCII read and write functions, and the serial port platform header, which provides the serial port for Windows, Mac and Linux.

```C++
// Change these include paths to the correct paths for your project
#include "../../src/serialPortPlatform.h"
#include "../../src/ISComm.h"
```

### Step 2: Initialize and open serial port
The first command line argument is the name of the serial port, for example `/dev/ttyACM0` or `COM5`.

```C++
    // Initialize the serial port (Windows, MAC or Linux) - if using an embedded system like Arduino,
    //  you will need to handle the serial port creation, open and reads yourself. In this
    //  case, you do not need to include serialPort.h/.c and serialPortPlatform.h/.c in your project.
    serialPortPlatformInit(&serialPort);

    // Open serial, last parameter is a 1 which means a blocking read, you can set as 0 for non-blocking
    // you can change the baudrate to a supported baud rate (IS_BAUDRATE_*), make sure to reboot the uINS
    //  if you are changing baud rates, you only need to do this when you are changing baud rates.
    if (!serialPortOpen(&serialPort, argv[1], IS_BAUDRATE_921600, 1))
    {
        printf("Failed to open serial port on com port %s\r\n", argv[1]);
        return -2;
    }
```

### Step 3: Enable prior message broadcasting
Stop any broadcasts that are already running, so that binary messages do not arrive while you are working with ASCII.

```C++
    // Stop all broadcasts on the device on all ports.  We don't want binary message coming through while we are doing ASCII
    if (!portWriteAscii(&serialPort, "STPB", 4))
    {
        printf("Failed to encode stop broadcasts message\r\n");
        return -3;
    }
```

### Step 4: Enable message broadcasting
The `ASCE` message enables ASCII broadcasts.  Its fields are the options, followed by up to 20 pairs of a message ID and a period.  The comments in the source list the message IDs (`NMEA_MSG_ID_PIMU`, `NMEA_MSG_ID_PINS1`, `NMEA_MSG_ID_GNGGA` and so on).  The options field can be 0 for the current serial port, 1 for serial 0, 2 for serial 1 or 3 for both serial ports.  A message ID can be left blank (`,,`) to leave the period of that message unchanged.  Please see the user manual for additional messages and notes.

```C++
    // options can be 0 for current serial port, 1 for serial 0, 2 for serial 1 or 3 for both serial ports
    // Instead of a 0 for a message, it can be left blank (,,) to not modify the period for that message
    // please see the user manual for additional updates and notes

    // Get PINS1 @ 5Hz on the connected serial port, leave all other broadcasts the same, and save persistent messages.
    const char* asciiMessage = "ASCE,0,3,1";

    // Get PINS1 @ 1Hz and PGPSP @ 1Hz on the connected serial port, leave all other broadcasts the same
    // const char* asciiMessage = "ASCE,0,5,5";

    // Get PIMU @ 50Hz, GGA @ 5Hz, serial0 and serial1 ports, set all other periods to 0
    //  const char* asciiMessage = "ASCE,3,6,1";
```

The message is then sent with `portWriteAscii()`, which takes care of the leading `$` character, the checksum and the ending `\r\n` newline:

```C++
    if (!portWriteAscii(&serialPort, asciiMessage, (int)strnlen(asciiMessage, 128)))
    {
        printf("Failed to encode ASCII get INS message\r\n");
        return -4;
    }
```

### Step 5: (optional) Save Persistent Messages
The source contains this step inside an `#if 0` block, so it is not compiled.  Enable it if you want the device to remember the current communications and stream the same data again after a reboot.

```C++
    // STEP 5: (optional) Save Persistent Messages.  This remembers the current communications and automatically streams data following reboot.
    if (!portWriteAscii(&serialPort, "PERS", 4))
    {
        printf("Failed to encode ASCII save persistent message\r\n");
        return -4;
    }
```

### Step 6: Handle received data
Read ASCII lines from the port and print them.  You can set `running` to false from some other piece of code to break out of the loop and end the program.

```C++
    unsigned char* asciiData;
    unsigned char asciiLine[512];

    // You can set running to false with some other piece of code to break out of the loop and end the program
    while (running)
    {
        if (serialPortReadAscii(&serialPort, asciiLine, sizeof(asciiLine), &asciiData) > 0)
        {
            printf("%s\n", asciiData);
        }
    }
```

## Compile & Run (Linux/Mac)

1. Install necessary dependencies
   ``` bash
   # For Debian/Ubuntu linux, install libusb-1.0-0-dev from packages
   sudo apt update && sudo apt install libusb-1.0-0-dev
   # For MacOS, install libusb using brew
   brew install libusb
   ```
2. Create build directory
   ``` bash
   cd inertial-sense-sdk/ExampleProjects/1_Protocols/2_Ascii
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
6. Run executable, with one argument naming the serial port the device is on
   ``` bash
   ./ISAsciiExample /dev/ttyACM0
   ```
7. The program prints each ASCII line it receives from the device.  The messages come from the device, so their fields depend on the device and its state.  For the default `ASCE,0,3,1` request they are `PINS1` messages, in this form:
   ```
   $PINS1,<fields>*<checksum>
   $PINS1,<fields>*<checksum>
   ...
   ```
   If the port cannot be opened the program prints `Failed to open serial port on com port <port>`, and with no argument it prints `Please pass the com port as the only argument (i.e. /dev/ttyACM0 or COM5)`.  The program runs until you end it with Ctrl+C.

## Compile & Run (Windows MS Visual Studio)

1. Install Visual Studio with the "Desktop development with C++" workload, which includes the CMake tools.
2. Open the folder `inertial-sense-sdk/ExampleProjects/` in Visual Studio (Open a local folder).
3. Build All.
4. Run the executable, passing the COM port as the argument, for example
   ``` bash
   C:\inertial-sense-sdk\ExampleProjects\build\...\ISAsciiExample.exe COM3
   ```

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
