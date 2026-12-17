# SDK: Minimal ISDevice Example Project

## Introduction
This [Minimal ISDevice Example](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/2_Devices/1_Minimal_ISDevice) project demonstrates the most direct way to connect to a known Inertial Sense device and stream data from it using the `ISDevice` class of the Inertial Sense SDK.  It needs one Inertial Sense IMX-5 device connected to the computer through a serial or USB serial port.

## Purpose and Design
`ISDevice` represents one connected device.  It owns the conversation with the device: connecting and validating it, reading its device information and configuration, requesting data, and parsing what comes back.  The port that carries the conversation is a `port_handle_t`, which `SerialPortFactory` creates from a port name.

Our example binds a `port_handle_t` to the serial port named on the command line, creates an `ISDevice` for an IMX-5.0 on that port, connects to it, stops any data the device already streams, and asks for `DID_SYS_PARAMS` messages.  A data handler that you register with the device is called for each message that arrives, and prints it to standard output.  The application then calls `ISDevice::step()` in a loop for as long as the port stays open, which is what moves data between the port, the device and your handler.

[ISDeviceExample1.cpp](./ISDeviceExample1.cpp) contains two versions of the application flow.  `main_minimal()` is the one that is built.  `main_explained()` does the same job with the individual port and device operations written out and documented in comments, and it is only compiled if you define `EXPLAINED` when building.  The Steps below follow `main_minimal()` and point out where `main_explained()` shows more.

See this dependency (dashed) and process (solid) diagram for an overview:
```mermaid
graph TD
   A[[main_minimal]] --> F[[step loop]]
   A -.-> B(SerialPortFactory)
   B -.-> C(port_handle_t)
   A -.-> D(ISDevice)
   D -.-> C
   A -.-> E(isbDataHandler)
   F <--> D
   E -.-> G(cInertialSenseDisplay)
```

## Files

#### Project Files

* [ISDeviceExample1.cpp](./ISDeviceExample1.cpp)

Note these are local to this folder.

#### SDK Files

* [ISDevice.h](../../../src/ISDevice.h)
* [ISDisplay.h](../../../src/ISDisplay.h)
* [PortFactory.h](../../../src/PortFactory.h)
* [core/base_port.h](../../../src/core/base_port.h)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Add Includes
Include the port factory, the device class and the display helper.

```C++
#include "PortFactory.h"
#include "ISDevice.h"
#include "ISDisplay.h"
```

### Step 2: Create a Data Handler
The `ISDevice` calls the handler you register each time data arrives from the device.  The `ctx` argument is the `ISDevice` that received the message, and the device still has to process the data itself, so the handler passes it back with `onIsbDataHandler()`.  After that you can look at the data ID and use the `cInertialSenseDisplay` helper to format the payload.  Returning 0 means the message was handled.

```C++
int isbDataHandler(void* ctx, p_data_t* data, port_handle_t port) {
    if (ctx) ((ISDevice*)ctx)->onIsbDataHandler(data, port);

    if ((data->hdr.id == DID_SYS_PARAMS) || (data->hdr.id == DID_GNSS1_POS) || (data->hdr.id == DID_INS_1))
        std::cout << isDisplay.DataToString((const p_data_t*)data);
    return 0;
}
```

### Step 3: Get a Port and Create the Device
Bind a `port_handle_t` to the named port, and create an IMX-5.0 `ISDevice` on it.  `ISDevice` uses `shared_from_this()` internally, so it has to be owned by a `std::shared_ptr`, as `std::make_shared` does here.

```C++
    // get a port handle for the specified serial port
    port_handle_t port = SerialPortFactory::getInstance().bindPort(portStr);

    // create a new IMX-5.0 device and bind the associated port
```

```C++
    std::shared_ptr<ISDevice> device = std::make_shared<ISDevice>(IS_HARDWARE_IMX_5_0, port);
```

`main_explained()` shows the same operations step by step: checking the handle with `portIsValid()`, opening it with `portOpen()`, and checking the device with `isConnected()`.

### Step 4: Connect, Configure and Stream
`connect()` validates and opens the port (if it is not already open), and exchanges device information and configuration with the device.  We then stop the broadcasts the device streams by default, register our handler, and request `DID_SYS_PARAMS`.  The second argument of `BroadcastBinaryData()` is the period multiplier for that data ID.

```C++
    // connect to the device
    if (!device->connect()) {
        std::cerr << "Could not connect to device on port " << device->getPortName() << std::endl;
        exit(1);
    }

    device->validate();
    device->StopBroadcasts(true);                       // stop all other messages
    device->registerIsbDataHandler(isbDataHandler);     // register our data handler
    device->BroadcastBinaryData(DID_SYS_PARAMS, 500);   // request the data of interest at the specified interval
```

### Step 5: Run the Step Loop
Call `ISDevice::step()` periodically, about every millisecond, for as long as the port is open.  This processes all incoming data and calls your handler.

```C++
    while (portIsOpened(device->port)) {                // and then spin as long as the port is open
        device->step();                                 // this processes all incoming data, and calls out handler, etc
        SLEEP_MS(1);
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
   cd inertial-sense-sdk/ExampleProjects/2_Devices/1_Minimal_ISDevice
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
6. Run executable.  The optional argument is the serial port; if it is omitted the program uses `/dev/ttyACM0` on Linux.
   ``` bash
   ./ISDeviceBasics1 /dev/ttyACM0
   ```
7. The program prints the `DID_SYS_PARAMS` messages it receives, formatted by `cInertialSenseDisplay`, until the port closes or you end it with Ctrl+C.  If the connection fails, it prints `Could not connect to device on port <port>` and exits.

   To build the explained version, add `-DCMAKE_CXX_FLAGS=-DEXPLAINED` to the `cmake ..` command.  That version prints `Allocated device ...` and `Validated device ...` lines with the device description, and requests `DID_SYS_PARAMS` every 5000 times its base period.

## Compile & Run (Windows MS Visual Studio)

1. Install Visual Studio with the "Desktop development with C++" workload, which includes the CMake tools.
2. Open the folder `inertial-sense-sdk/ExampleProjects/` in Visual Studio (Open a local folder).
3. Build All.
4. Run the executable, passing the COM port as the argument, for example
   ``` bash
   C:\inertial-sense-sdk\ExampleProjects\build\...\ISDeviceBasics1.exe COM3
   ```

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
