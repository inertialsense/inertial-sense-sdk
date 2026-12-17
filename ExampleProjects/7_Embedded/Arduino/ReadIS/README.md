# SDK: Arduino ReadIS Example Project

## Introduction
This [ReadIS Example](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/7_Embedded/Arduino/ReadIS) project demonstrates how to read data from an Inertial Sense device on a microcontroller, using the SDK's ISComm protocol code from an Arduino sketch.  The sketch requests `DID_INS_1` from the device and prints the position and attitude it receives to the serial monitor.  **This example requires an Inertial Sense device connected to a UART of an Arduino-compatible board.**

## Purpose and Design
This is the smallest sketch in the Arduino folder, and it shows the basic ISComm sequence on a board with very little memory: initialize a parser with a static buffer, send a request to the device, and feed received bytes to the parser one at a time.  It does not use the SDK's C++ port or device classes.

The header comment of the sketch describes the circuit:

* The Inertial Sense device is attached to Arduino serial port 1 (`Serial1`) at 115200 baud.
* The serial monitor is open on serial port 0 (`Serial`) at 115200 baud.

The sketch also checks at start-up that `double` is 8 bytes wide and stops with a message if not, because the SDK data structures use 64 bit doubles.  The SDK sources that the sketch needs are copied into the sketch folder by the `ImportSdkFiles` scripts.  See the [Arduino overview](../README.md) for the other sketches.

## Files

#### Project Files

* [ReadIS.ino](./ReadIS.ino)
* [ImportSdkFiles.sh](./ImportSdkFiles.sh)
* [ImportSdkFiles.bat](./ImportSdkFiles.bat)

Note these are local to this folder.

#### SDK Files

* [data_sets.c](../../../../src/data_sets.c)
* [data_sets.h](../../../../src/data_sets.h)
* [ISComm.c](../../../../src/ISComm.c)
* [ISComm.h](../../../../src/ISComm.h)
* [ISConstants.h](../../../../src/ISConstants.h)
* [rtk_defines.h](../../../../src/rtk_defines.h)
* [core/types.h](../../../../src/core/types.h)
* [printf.c](../../../../hw-libs/printf/printf.c)
* [printf.h](../../../../hw-libs/printf/printf.h)

Note files/paths list entries relative to SDK `src/` folder, except the two `printf` files, which are in the SDK `hw-libs/printf/` folder.  The import scripts copy these files into `src/ISsdk` and `src/hw-libs/printf` inside this folder.

## Implementation

### Step 1: Add Includes
Include the ISComm header from the folder the import script creates.

```C++
#include "src/ISsdk/ISComm.h" // Run ImportSdkFiles(.bat or .sh) to copy needed SDK files into this project.
```

### Step 2: Create the parser buffer
The parser needs a buffer to hold messages as they come in, and an `is_comm_instance_t`.  The source comment says you can make the buffer 512 bytes if memory is tight.

```C++
static uint8_t s_buffer[1024];
static is_comm_instance_t comm;
```

### Step 3: Initialize the parser and request data
In `setup()`, the sketch starts both serial ports, then initializes the comm instance, enables the ISB and NMEA protocols, sends a stop-broadcasts message and requests `DID_INS_1` with an offset of 0 and the size of the whole structure.  Each message is built into a buffer and written to `Serial1`.

```C++
    is_comm_init(&comm, s_buffer, sizeof(s_buffer), NULL); // TODO: Use callbacks
    is_comm_enable_protocol(&comm, _PTYPE_INERTIAL_SENSE_DATA);
    is_comm_enable_protocol(&comm, _PTYPE_NMEA);
```
```C++
    messageSize = is_comm_get_data_to_buf(s_buffer, sizeof(s_buffer), &comm, DID_INS_1, sizeof(ins_1_t), 0, 1000);
    Serial1.write(comm.rxBuf.start, messageSize); // Transmit the message to the inertialsense device
```

### Step 4: Parse received bytes
In `loop()`, each byte read from `Serial1` is given to `is_comm_parse_byte()`.  It returns the protocol type of a message that has just been completed, and the sketch then switches on the data ID.

```C++
        uint32_t message_type = is_comm_parse_byte(&comm, inByte);
        switch (message_type)
        {
        case _PTYPE_INERTIAL_SENSE_DATA:
            switch (comm.rxPkt.dataHdr.id)
            {
            case DID_NULL:
                break;
            case DID_INS_1:
                handleINSMessage((ins_1_t *)(comm.rxPkt.data.ptr));
                break;
```

### Step 5: Print the data
`handleINSMessage()` prints latitude, longitude and altitude, and the roll, pitch and yaw converted to degrees.  The output looks like this, with illustrative values:

```
Lat: 40.123456	, Lon: -111.123456	, Alt: 1400.00	, roll: 0.50	, pitch: -0.30	, yaw: 	115.30
```

The code for the latitude print is:

```C++
    Serial.print("Lat: ");
    Serial.print((float)ins->lla[0], 6);
```

## Compile & Run (Arduino IDE)

1. Run the SDK import script from this directory, which copies the needed SDK files into `src/ISsdk` and `src/hw-libs/printf` inside the sketch folder.
   ``` bash
   cd inertial-sense-sdk/ExampleProjects/7_Embedded/Arduino/ReadIS
   ./ImportSdkFiles.sh
   ```
   On Windows, run `ImportSdkFiles.bat` from the same directory.
2. Open `ReadIS.ino` in the Arduino IDE (version 2 or later).
3. Select your board and port, then "Build and Upload".
4. Connect the device to the board's `Serial1` pins, and open the serial monitor at 115200 baud.

## Known Problems
With the import scripts as they are, the sketch does not compile.  Compiling ReadIS for an Adafruit Feather M0 stops with `fatal error: core/base_port.h: No such file or directory`.  `data_sets.h` includes `core/base_port.h` and `ISComm.c` includes `core/msg_logger.h`, but `ReadIS/ImportSdkFiles` only copies `core/types.h`.

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
