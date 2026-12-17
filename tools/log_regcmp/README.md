# SDK: Log Register Comparison Tool

## Introduction
This [Log Register Comparison Tool](https://github.com/inertialsense/inertial-sense-sdk/tree/release/tools/log_regcmp) is a command line utility that reads a data log recorded from [InertialSense](https://inertialsense.com) products (IMX and GPX) using the Inertial Sense SDK, and writes the register dumps stored in the log's event messages out as text files.  It is built with the example projects, but it is a tool, not a teaching example.  **No device is needed.  The tool requires a log directory.**

## Purpose and Design
The firmware can record event messages (`DID_EVENT`) in a log.  Some of these hold a snapshot of peripheral registers and DMA state, for example the serial port 0, its DMA channel and its GPIO pins, on the IMX or on the GPX.  This tool extracts those snapshots from a log and writes each one to a readable text file, with one hexadecimal value per register, so that the register state recorded in different logs, or on different devices, can be compared.

The tool loads the log with the `cISLogger` class and writes its output to an `out` folder in the current directory, with one subfolder per device named from its serial number, such as `out/SN-<serial>`.  Event messages that carry raw data, ASCII, RTCM3 or Sony binary data are written to their own files unchanged, and an event type that the tool does not support is written to an `UNKNOWN_<type>.Bin` file.  See this dependency (dashed) and process (solid) diagram for an overview:

```mermaid
graph TD
   A[[main]] --> B[[read loop]]
   A -.-> C(cISLogger)
   H[(log directory)] --> C
   C -.-> D(cDeviceLog)
   B --> D
   B --> E(DID_EVENT)
   E --> F[[write*Reg functions]]
   F --> G[(out/SN-serial/*.txt)]
   %%comment
```

## Files

#### Project Files

* [LogReader_RegCmp.cpp](./LogReader_RegCmp.cpp)
* [setup_debug.sh](./setup_debug.sh)

Note these are local to this folder.

#### SDK Files

* [InertialSense.h](../../src/InertialSense.h)
* [ISLogger.h](../../src/ISLogger.h)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Add Includes

```C++
// Change these include paths to the correct paths for your project
#include "../../src/InertialSense.h"
```

### Step 2: Load the log
The log directory is the one command line argument.  The logger is asked to load the directory with the `raw` log type and the serial number filter `ALL`.

```C++
    cISLogger logger;
    if (!logger.LoadFromDirectory(argv[1], cISLogger::eLogType::LOGTYPE_RAW, {"ALL"}))
    {
        printf("Failed to load log files: %s\r\n", argv[0]);
        return false;
    }
```

### Step 3: Create the output folders
The output goes to the `out/` folder, which is created if it does not exist.  For each device in the log, a subfolder named `SN-<serial number>` is created in the same way.

```C++
        s_deviceFolder = outDir + "SN-" + std::to_string(dl->SerialNumber());
```

### Step 4: Read the data and select the events
Every data set of each device is read.  Only `DID_EVENT` data sets are used.  The event data is copied into a scratch buffer and the event's `msgTypeID` selects the file name and the function that writes it.

```C++
        while (((data = logger.ReadData(dl)) != NULL))
        {
            p_data_t d = { data->hdr, data->buf };

            if (d.hdr.id == DID_EVENT)
            {
                did_event_t* ev = (did_event_t*)data->buf;
                memset(s_evScratch, 0, SCRATCH_SIZE + DID_EVENT_HEADER_SIZE);
                memcpy(s_evScratch, ev->data, _MIN(ev->length, sizeof(s_evScratch)));
```

### Step 5: Write the register dumps
The IMX and GPX event types each call a function that writes a text file.  For example, the IMX serial port 0 DMA channel is written with `writeIMXDmaTx0Chan()`, and the GPX GPIO registers with `writeGpxGpioRxReg()`:

```C++
                case EVENT_MSG_TYPE_ID_IMX_DMA_TX_0_CHAN:
                    writeIMXDmaTx0Chan(ev);
                    logged = true;
                    break;
```

The files written for the supported event types are `IMX_DMA0_inst.txt`, `IMX_Ser0_reg.txt`, `IMX_Ser0_cfg.txt`, `IMX_DMA0_chan.txt`, `IMX_GPIO.txt`, `GPX_DMA0_reg.txt`, `GPX_Ser0_reg.txt`, `GPX_Ser0_cfg.txt`, `GPX_DMA0_chan.txt` and `GPX_GPIO_Rx0_reg.txt`.  Each write function copies the event data into a local copy of the register layout, and prints each register as a label and a hexadecimal value:

```C++
void sprintfU32(const char* label, const uint32_t value)
{
    sprintf((char*)s_evScratch, "%s0x%08x\r\n", label, value);
    event_outputEvToFile(s_evScratch, printCurString((char*)s_evScratch));
}
```

## Compile & Run (Linux)

1. Install necessary dependencies
   ``` bash
   # For Debian/Ubuntu linux, install libusb-1.0-0-dev from packages
   sudo apt update && sudo apt install libusb-1.0-0-dev
   ```
2. Create build directory
   ``` bash
   cd inertial-sense-sdk/tools/log_regcmp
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
5. Run executable, with one argument identifying the log directory.  The executable name is the project name in the CMakeLists.txt.
   ``` bash
   ./ISLogReaderExample /path/to/log/20180716_172323
   ```
6. View output from the application.  This is the form of what the program prints, with illustrative values.  The messages about the output folders, and a progress line every 5000 data sets, are shown:
   ```
   Created output dir: out/
   Parsing log files: out/
   Created output dir: out/SN-12345
   Read 5000 msgs from SN12345
   Done parsing log files: /path/to/log/20180716_172323
   Output dir: out/SN-12345
   ```
   If the `out/` folder already exists, the program prints `Found output dir: out/` instead.  The text files are in the `out/SN-<serial>` folder.

## Compile & Run (Windows MS Visual Studio)

1. **Open Visual Studio:** Start Microsoft Visual Studio.
2. **Open the CMake Project:**

   - Go to **File** > **Open** > **CMake...**.
   - Navigate to the folder containing your CMake project (where the **CMakeLists.txt** file is located).
   - Select the **CMakeLists.txt** file and click **Open**.

3. **Build the Project:** (F7)

4. **Run the Executable:** run `ISLogReaderExample.exe` from the build output folder, passing the log directory as the argument.

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
