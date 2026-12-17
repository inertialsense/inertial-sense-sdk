# SDK: Data Logger Example Project

## Introduction
This [Data Logger Example](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/4_Logging/1_Logger) project demonstrates how to use the `InertialSense` C++ class to enable data streaming from an [InertialSense](https://inertialsense.com) product (IMX or GPX) and log that data to file, using the Inertial Sense SDK.  A simple application can be built from the provided code out of the box.  **This example requires one Inertial Sense device to be connected to your workstation by a serial port.**

## Purpose and Design
This project is constructed as both a walk-through and a template for users who want to record the data coming out of a device with the least amount of code.  It makes use of one SDK class.

The `InertialSense` class wraps communications and logging in a single, easy to use class.  It opens the serial port, parses the data received from the device and calls a function of yours for each message.  It also owns the logger: once the logger is enabled, the received data is written to log files in the format you choose without any further code.  The same class sends the commands that tell the device which messages to stream.

In this example, `main()` opens the port given on the command line, enables the logger with a log type that can optionally be given on the command line, asks the device to stream a preset set of messages, and then calls `Update()` in a loop until you exit with ctrl-c.  The function we hand to `InertialSense` only counts and prints the messages it receives, because the logging itself is done by the class.  See this dependency (dashed) and process (solid) diagram for an overview:

```mermaid
graph TD
   A[[main]] --> B[[update loop]]
   A -.-> C(InertialSense)
   A -.-> D(msgHandlerIsb)
   C -.-> D
   C -.-> E(cISLogger)
   A -.-> F(cInertialSenseDisplay)
   B --> C
   C --> G[(log files)]
   %%comment
```

## Documentation Usage and Project Navigation
In the [Implementation](#implementation) section of this README, you will find a series of sub-sections called Steps, which you may follow in order.  The Steps provide a guided tour of the project file by reference and sample, and outline a process for how a user might go about adding logging to their own application.  You are not being instructed to generate any new code, as the example is already fully functional, but rather being introduced to how something similar could be created.

Steps 1 through 4 each correspond to a commented section in [ISLoggerExample.cpp](./ISLoggerExample.cpp).  The parts of the code associated with a given README Step are tagged like this:
```C++
// STEP 2: Instantiate InertialSense class
```

The following implementation instructions show the code found under the corresponding "STEP X" markings in the source file.  Please refer to the source file code directly and **treat the snippets in this README as orientation only**.

## Files

#### Project Files

* [ISLoggerExample.cpp](./ISLoggerExample.cpp)

Note these are local to this folder.

#### SDK Files

* [InertialSense.h](../../../src/InertialSense.h)
* [ISLogger.h](../../../src/ISLogger.h)
* [ISDisplay.h](../../../src/ISDisplay.h)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Add Includes
`InertialSense.h` is the one header the example needs.  Change the include path to the correct path for your project.

```C++
// Change these include paths to the correct paths for your project
#include "../../src/InertialSense.h"
```

### Step 2: Instantiate InertialSense class
The `InertialSense` class wraps communications and logging in a convenient, easy to use class.  We pass it the function that it will call for each message received from the device, and then open the serial port that was given on the command line.

```C++
    // InertialSense class wraps communications and logging in a convenient, easy to use class
    InertialSense inertialSense(msgHandlerIsb);
    if (!inertialSense.Open(argv[1]))
    {
        std::cout << "Failed to open com port at " << argv[1] << std::endl;
    }
```

The function we passed in is defined above `main()`.  It only counts the messages and prints the count:

```C++
static int msgHandlerIsb(void* ctx, p_data_t* data, port_handle_t port)
{
    static uint64_t dataCount;
    printf("Data count: %" PRIu64 "          \r", ++dataCount);
    return 0;
}
```

### Step 3: Enable data logger
The log type comes from the optional second command line argument.  `cISLogger::ParseLogType()` recognizes `csv`, `kml`, `json` and `raw`, and any other text selects the default `dat` type.  When there is no second argument, the `dat` type is used.

```C++
    // get log type from command line
    cISLogger::sSaveOptions options;
    options.logType = (argc < 3 ? cISLogger::LOGTYPE_DAT : cISLogger::ParseLogType(argv[2]));
    inertialSense.EnableLogger(true, "", options);
```

The empty string is the log directory.  By default, data logs are stored in the "IS_logs" directory in the current directory, in a subfolder named from the date and time the log was started.

### Step 4: Enable data broadcasting
There must be data streaming out of the device in order to log data.  We first stop any streaming that is already active, and then request the real-time message controller (RMC) preset for INS data.

```C++
    // stop current data streaming
    inertialSense.StopBroadcasts();

    // broadcast the standard set of post processing messages (ins, imu, etc.)
    inertialSense.BroadcastBinaryDataRmcPreset(RMC_PRESET_INS);
```

Instead of the RMC preset you can request individual messages, as in the commented line that follows in the source.

### Step 5: Run the update loop
This step has no STEP marker in the source.  `cInertialSenseDisplay` is only used here as a utility for ctrl-c handling.  The loop calls `Update()` to service the port and the logger until the program is asked to exit, then closes the port.

```C++
    while (!display.ExitProgram())
    {
        inertialSense.Update();
    }

    inertialSense.Close();
```

## Compile & Run (Linux)

1. Install necessary dependencies
   ``` bash
   # For Debian/Ubuntu linux, install libusb-1.0-0-dev from packages
   sudo apt update && sudo apt install libusb-1.0-0-dev
   ```
2. Create build directory
   ``` bash
   cd inertial-sense-sdk/ExampleProjects/4_Logging/1_Logger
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
6. Run executable, with the serial port and optionally the log type (`raw`, `dat`, `csv`, `kml` or `json`)
   ``` bash
   ./ISLoggerExample /dev/ttyACM0 raw
   ```
7. View output from the application.  This is the form of what the program prints, with illustrative values.  The data count line is rewritten in place as messages arrive.
   ```
   Started logger...
   Data count: 1250
   ```
   Exit the application with ctrl-c.  The log files are in the "IS_logs" directory in the folder you ran the program from.

## Compile & Run (Windows MS Visual Studio)

1. **Open Visual Studio:** Start Microsoft Visual Studio.
2. **Open the CMake Project:**

   - Go to **File** > **Open** > **CMake...**.
   - Navigate to the folder containing your CMake project (where the **CMakeLists.txt** file is located).
   - Select the **CMakeLists.txt** file and click **Open**.

3. **Build the Project:** (F7)

4. **Run the Executable:** run `ISLoggerExample.exe` from the build output folder, passing the COM port (and optionally the log type) as arguments, for example `ISLoggerExample.exe COM3 raw`.  In the Visual Studio IDE, the arguments can be set through "Project Properties -> Debugging -> Command Arguments".

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
