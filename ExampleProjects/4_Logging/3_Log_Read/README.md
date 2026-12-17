# SDK: Log Read Example Project

## Introduction
This [Log Read Example](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/4_Logging/3_Log_Read) project demonstrates how to use the `cISLogger` C++ class in the [Inertial Sense SDK](https://github.com/inertialsense/inertial-sense-sdk) to load a log recorded from an [InertialSense](https://inertialsense.com) product (IMX or GPX) and step through the data it contains.  A simple application can be built from the provided code out of the box.  **No device is needed.  This example requires a log directory, such as one written by the [Log Write Example](../2_Log_Write).**

## Purpose and Design
This project is constructed as both a walk-through and a template for users who want to read recorded data back into their own application.  It is the counterpart of the [Log Write Example](../2_Log_Write).

The `cISLogger` class manages the log files of one or more devices.  `LoadFromDirectory()` opens a log directory, and `DeviceLogs()` returns one `cDeviceLog` for each device found in it.  Calling `ReadData()` on a device log returns the next data set in the log, as a `p_data_buf_t` with its header and payload, until the end of the log is reached and it returns `NULL`.

In this example, `main()` loads the log directory given on the command line, and then loops over the devices and over the data of each device.  **The code inside that loop that displays the data, prints the data set ID, or prints the log statistics is all disabled with `#if 0`.**  As the source stands, the program reads every data set in the log and does nothing with it, so the only output you will see is the start message.  The disabled blocks are there as a starting point: enable one to see what it does, or replace them with your own handling of each `p_data_buf_t`.  See this dependency (dashed) and process (solid) diagram for an overview:

```mermaid
graph TD
   A[[main]] --> B[[read loop]]
   A -.-> C(cISLogger)
   C -.-> D(cDeviceLog)
   A -.-> E(cInertialSenseDisplay)
   B --> D
   D --> F(p_data_buf_t)
   H[(log files)] --> C
   %%comment
```

## Files

#### Project Files

* [ISLoggerReadExample.cpp](./ISLoggerReadExample.cpp)

Note these are local to this folder.

#### SDK Files

* [ISLogger.h](../../../src/ISLogger.h)
* [ISDisplay.h](../../../src/ISDisplay.h)
* [ISUtilities.h](../../../src/ISUtilities.h)
* [serialPortPlatform.h](../../../src/serialPortPlatform.h)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Load the log
The log directory is the one command line argument.  The logger is created and loads the directory.

```C++
    string logPath = argv[1];

    cISLogger logger;
    logger.LoadFromDirectory(logPath);
```

### Step 2: Set up the display
`cInertialSenseDisplay` is a utility class for display and ctrl-c handling.  The display mode is set to show statistics, and the keyboard is put in non-blocking mode so that the loop can check for a key press.

```C++
    cInertialSenseDisplay display;
    // display.SetDisplayMode(cInertialSenseDisplay::DMODE_SCROLL);
    // display.SetDisplayMode(cInertialSenseDisplay::DMODE_PRETTY);
    display.SetDisplayMode(cInertialSenseDisplay::DMODE_STATS);    
    display.SetKeyboardNonBlocking();
```

### Step 3: Read the data of each device
`DeviceLogs()` returns the device logs found in the directory.  For each device, `ReadData()` is called repeatedly until it returns `NULL`.  Each returned `p_data_buf_t` holds one data set: `data->hdr.id` is its data ID.

```C++
    std::vector<shared_ptr<cDeviceLog>> devices = logger.DeviceLogs();
    for (auto deviceLog : devices)
    {
        if (display.ExitProgram())
        {
            return 0;
        }

        p_data_buf_t* data = NULL;
        while ((data = deviceLog->ReadData()))
        {
```

The three blocks inside the loop are each disabled with `#if 0`.  The first shows the data using the display class, the second prints the data ID, and the third prints the log statistics:

```C++
#if 0
            double replaySpeedX = 0;    // Set to zero for non-realtime, fast as possible
            display.ProcessData(data, true, replaySpeedX);
            display.PrintData();
#endif

#if 0
            printf("ID: %3d\n", data->hdr.id);
#endif

#if 0
            logger.PrintStatistics();
#endif
```

### Step 4: Close the log
After each device, the example checks the keyboard.  When all devices have been read, the terminal mode is restored and the log files are closed.

```C++
    // Revert non-blocking keyboard
    display.ResetTerminalMode();

    logger.CloseAllFiles();
```

## Compile & Run (Linux)

1. Install necessary dependencies
   ``` bash
   # For Debian/Ubuntu linux, install libusb-1.0-0-dev from packages
   sudo apt update && sudo apt install libusb-1.0-0-dev
   ```
2. Create build directory
   ``` bash
   cd inertial-sense-sdk/ExampleProjects/4_Logging/3_Log_Read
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
5. Run executable, with one argument identifying the log directory
   ``` bash
   ./ISLoggerRead sandbox/20241101_123142
   ```
6. View output from the application.  With the display code disabled as it is in the source, this is all the program prints:
   ```
   Started CISLogger read.  Press ctrl-c to quit.
   ```
   If no argument is given, the program prints `Provide the log directory as an argument: $ ./ISLoggerReadExample sandbox/20241101_123142` and exits.

## Compile & Run (Windows MS Visual Studio)

1. **Open Visual Studio:** Start Microsoft Visual Studio.
2. **Open the CMake Project:**

   - Go to **File** > **Open** > **CMake...**.
   - Navigate to the folder containing your CMake project (where the **CMakeLists.txt** file is located).
   - Select the **CMakeLists.txt** file and click **Open**.

3. **Build the Project:** (F7)

4. **Run the Executable:** run `ISLoggerRead.exe` from the build output folder, passing the log directory as the argument.

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
