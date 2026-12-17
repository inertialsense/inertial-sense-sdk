# SDK: Log Write Example Project

## Introduction
This [Log Write Example](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/4_Logging/2_Log_Write) project demonstrates how to use the `cISLogger` C++ class in the [Inertial Sense SDK](https://github.com/inertialsense/inertial-sense-sdk) to log the raw data from an [InertialSense](https://inertialsense.com) product (IMX or GPX) to file, while reading the device through a plain serial port.  A simple application can be built from the provided code out of the box.  **This example requires one Inertial Sense device to be connected to your workstation by a serial port.**

## Purpose and Design
This project is constructed as both a walk-through and a template for users who already have their own way of reading a device, and only want to use the SDK to write the log.  It differs from the [Data Logger Example](../1_Logger) in that it does not use the `InertialSense` class.  The application opens the serial port itself, sends the commands that start the data streaming, and hands the bytes it reads to the logger.

The `cISLogger` class manages the log files for one or more devices.  You initialize it for saving, register each device that will be logged, enable logging, and then pass it the bytes received for that device.  When you are finished, you close the log files.

In this example, `main()` sets up the logger for the `raw` log type in a directory named `test_log`, opens the serial port at 921600 baud, requests the Post Process Data (PPD) message set from the device, and then loops, writing every read of the serial port to the log, until you exit.  The serial port and the commands sent to the device use the SDK's serial port and `is_comm` functions.  See this dependency (dashed) and process (solid) diagram for an overview:

```mermaid
graph TD
   A[[main]] --> B[[read and log loop]]
   A -.-> C(cISLogger)
   A -.-> D(serial_port_t)
   A -.-> E(stream_configure_rmc_preset)
   E -.-> F(is_comm_data)
   A -.-> G(cInertialSenseDisplay)
   B --> D
   B --> C
   C --> H[(log files)]
   %%comment
```

## Files

#### Project Files

* [ISLoggerWriteExample.cpp](./ISLoggerWriteExample.cpp)

Note these are local to this folder.

#### SDK Files

* [ISLogger.h](../../../src/ISLogger.h)
* [ISDisplay.h](../../../src/ISDisplay.h)
* [ISUtilities.h](../../../src/ISUtilities.h)
* [serialPortPlatform.h](../../../src/serialPortPlatform.h)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Setup and enable the logger
We create a `cISLogger`, initialize it for saving with the `raw` log type, and register one device.  The hardware type and serial number passed to `registerDevice()` are only used to name and label the log; as the source comment says, if you know this information you can pass it, but it does not need to match your actual hardware.  Then logging is enabled.

```C++
    cISLogger logger;
    cISLogger::sSaveOptions options;
    options.logType = cISLogger::LOGTYPE_RAW;
    logger.InitSave(logPath, options);
    auto devLog = logger.registerDevice(IS_HARDWARE_TYPE_IMX, 12345);   // if you know this information, you can pass it, but it's not important that it match your actual hardware.
    logger.EnableLogging(true);
```

By default, a log is written to its own timestamped subfolder of the directory given to `InitSave()`, which here is `test_log` in the current directory.

### Step 2: Open the serial port
The serial port is opened with the SDK's platform serial port functions.  `serialPortOpen()` returns zero when it fails.

```C++
    serialPortPlatformInit((port_handle_t)&s_serialPort);
    if (serialPortOpen((port_handle_t)&s_serialPort, portName.c_str(), baudrate, 0) == 0)
    {
        cout << "Failed to open port: " << portName;
        return -1;
    }
```

### Step 3: Enable a PPD stream
There must be data streaming out of the device in order to log data.  The Post Process Data (PPD) message set is a predefined message set that is recommended for post-processing data analysis.  The following code asks the device to enable the PPD stream without disabling other messages.

```C++
    // Enable PPD data stream without disabling other messages
    stream_configure_rmc_preset(RMC_PRESET_IMX_PPD, RMC_OPTIONS_PRESERVE_CTRL);
```

`stream_configure_rmc_preset()` is defined in the example.  It writes a `DID_RMC` message with the requested bits and options to the serial port:

```C++
void stream_configure_rmc_preset(uint64_t bits = 0, uint32_t options = 0) 
{
    is_comm_port_init(&s_serialPort.comm, NULL); // TODO: Should we be using callbacks??  Probably

    rmc_t rmc;
    rmc.bits = bits;
    rmc.options = options;

    is_comm_data(&s_serialPort, DID_RMC, sizeof(rmc_t), 0, (void*)&rmc);
}
```

The example also enables three NMEA messages by sending an `$ASCE` command string:

```C++
    // Enable NMEA messages: PINS1, PPIMU, and GNGGA
    const uint8_t asceMsg[] = "$ASCE,0,PINS1,2,PPIMU,1,GNGGA,1*16\r\n";
    serialPortWrite(&s_serialPort, asceMsg, sizeof(asceMsg));
```

### Step 4: Log serial port data to file
Whatever bytes are read from the serial port are passed to `LogData()` for the device we registered.  The logger is told nothing about their content, which is why the `raw` log type is used.

```C++
        uint8_t buf[512];
        if (int len = serialPortRead((port_handle_t)&s_serialPort, buf, sizeof(buf)))
        {
            // Log serial port data to file
            logger.LogData(devLog, len, buf);
```

In the same block, the example shows the message statistics and the disk usage of the log using the display class and the logger:

```C++
            display.Clear();
            display.Home();
            display.Hello();
            logger.PrintStatistics();
            logger.PrintLogDiskUsage();
```

### Step 5: Close the log
When the loop ends, the terminal mode is restored and `CloseAllFiles()` writes the remaining data and closes the log files.

```C++
    // Write remaining data and close log file(s)
    logger.CloseAllFiles();
    cout << endl << "Log files closed." << endl;
```

## Compile & Run (Linux)

1. Install necessary dependencies
   ``` bash
   # For Debian/Ubuntu linux, install libusb-1.0-0-dev from packages
   sudo apt update && sudo apt install libusb-1.0-0-dev
   ```
2. Create build directory
   ``` bash
   cd inertial-sense-sdk/ExampleProjects/4_Logging/2_Log_Write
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
6. Run executable, with one argument identifying the serial port
   ``` bash
   ./ISLoggerWrite /dev/ttyACM0
   ```
7. View output from the application.  After the program prints its start message, the display class redraws the message statistics and log disk usage each time data is read, so only the first and last lines are shown here.
   ```
   Started logger.  Press ctrl-c to quit.
   ...
   Log files closed.
   ```
   The log files are written to the `test_log` directory in the folder you ran the program from.

## Compile & Run (Windows MS Visual Studio)

1. **Open Visual Studio:** Start Microsoft Visual Studio.
2. **Open the CMake Project:**

   - Go to **File** > **Open** > **CMake...**.
   - Navigate to the folder containing your CMake project (where the **CMakeLists.txt** file is located).
   - Select the **CMakeLists.txt** file and click **Open**.

3. **Build the Project:** (F7)

4. **Run the Executable:** run `ISLoggerWrite.exe` from the build output folder, passing the COM port as the argument, for example `ISLoggerWrite.exe COM3`.

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
