# SDK: Raspberry Pi 5 SPI Example Project

## Introduction
This [Raspberry Pi 5 SPI Example](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/7_Embedded/Linux_SPI_RPi5) project demonstrates how to communicate with an Inertial Sense IMX over SPI from a Raspberry Pi 5 (or another Linux SPI host), using the **ISB (InertialSense Binary) protocol**.  It contains a C++ application built on the SDK's `SpiPortFactory` and ISComm APIs, and four stand-alone Python scripts that speak the same protocol directly over `spidev`.  **This example requires an IMX device wired to the SPI0 pins of a Raspberry Pi 5.**

## Purpose and Design
This project shows the two ways an SPI host can pull data out of an IMX, and how to wire and configure a Raspberry Pi 5 to do so.  The IMX is the SPI slave and the Raspberry Pi is the master, so the IMX can only send data in response to the clocks the Raspberry Pi provides.  The host therefore has to decide when to clock data out.  The two approaches are:

* **Strategy A (no DR pin).**  The host reads a fixed number of bytes at a fixed interval and parses whatever arrives.  No extra wiring is needed, which makes this the quick way to bring up a connection.
* **Strategy B (Data Ready pin).**  The IMX asserts its DR output HIGH while it has a packet ready, and the host reads only while DR is HIGH.  This needs one more wire, but avoids SPI transfers while the bus is idle.

The C++ application, [SPIExample_RPi5.cpp](./SPIExample_RPi5.cpp), uses the SDK's SPI port (`core/spiPort.c`) and ISComm to request `DID_INS_1`, `DID_PIMU`, `DID_DEV_INFO` and `DID_GNSS1_POS`, and shows the most recent value of each on a status display.  It is configured for Strategy B, with the DR GPIO supplied in the port URL.  Without a DR option in the URL the SPI port driver falls back to polling, which is Strategy A.

The four Python scripts do not use the SDK.  They build and parse ISB packets themselves, so they also serve as a reference for the packet format (see [ISB Packet Format](#isb-packet-format)).  There is one script for each combination of data set (`DID_DEV_INFO` or `DID_PIMU`) and strategy (polling or DR pin).

```mermaid
graph TD
   A[[main]] --> B[[parse loop]]
   A -.-> C(SpiPortFactory)
   C -.-> D(spi_port_t)
   D -.-> E(base_port_t)
   A -.-> F(ISComm)
   B <--> D
   B --> G[[isbDataHandler]]
   %%comment
```

### Hardware Connections

#### Signal Table

| IMX-6 Signal | IMX-6 Pad | RPi 5 Header Pin | RPi 5 GPIO | Notes                                   |
|--------------|-----------|------------------|------------|-----------------------------------------|
| SPI_SCLK     | G5        | Pin 23           | GPIO11     | SPI0 clock                              |
| SPI_MOSI     | G6        | Pin 19           | GPIO10     | IMX RX - data from RPi to IMX           |
| SPI_MISO     | G7        | Pin 21           | GPIO9      | IMX TX - data from IMX to RPi           |
| SPI_nCS      | G8        | Pin 24           | GPIO8      | Chip select, active LOW (SPI0_CE0)      |
| DR           | G9        | Pin 22           | GPIO25     | Data Ready, active HIGH (DR-pin examples only) |

> **nSPI_EN** must be tied to GND (or driven LOW by the host) before the IMX-6
> powers on.  If left floating the module will not activate its SPI interface.
> DR is only needed for the DR-pin examples: the C++ application and the `*_dr_example.py` scripts.

#### Raspberry Pi 5 - 40-Pin Header Reference

```
        3V3  [ 1] [ 2]  5V
      GPIO2  [ 3] [ 4]  5V
      GPIO3  [ 5] [ 6]  GND  <-- tie IMX nSPI_EN here
      GPIO4  [ 7] [ 8]  GPIO14
        GND  [ 9] [10]  GPIO15
     GPIO17  [11] [12]  GPIO18
     GPIO27  [13] [14]  GND
     GPIO22  [15] [16]  GPIO23
        3V3  [17] [18]  GPIO24
GPIO10/MOSI  [19] [20]  GND
 GPIO9/MISO  [21] [22]  GPIO25  <-- IMX DR
GPIO11/SCLK  [23] [24]  GPIO8/CE0  <-- IMX nCS
        GND  [25] [26]  GPIO7/CE1
```

#### IMX-6 Module - Connector Pins Used

| IMX-6 Pad | Function   | Direction (from RPi perspective) |
|-----------|------------|----------------------------------|
| PA5       | SPI1_SCK   | Output (RPi drives clock)        |
| PA7       | SPI1_MOSI  | Output (RPi -> IMX)              |
| PA6       | SPI1_MISO  | Input  (IMX -> RPi)              |
| PA4       | SPI1_NSS   | Output (RPi drives chip select)  |
| PB0       | nSPI_EN    | Input  (tie to GND)              |
| PA15      | DR / DRDY  | Input  (IMX asserts HIGH when data ready) |

### Raspberry Pi 5 Setup

```bash
# 1. Enable SPI0 - add to /boot/firmware/config.txt, then reboot
dtoverlay=spi0-1cs

# 2. Install Python dependencies
sudo apt install python3-spidev          # all Python examples
sudo apt install python3-lgpio           # DR-pin Python examples only

# 3. Add user to required groups
sudo usermod -aG spi $USER               # all examples
sudo usermod -aG gpio $USER              # DR-pin examples only
# Log out and back in for group changes to take effect
```

After the reboot, `ls /dev/spidev0.*` should show `/dev/spidev0.0`.  The comment at the top of the C++ file also lists `dtparam=spi=on` as an alternative that enables both chip selects.

### SPI Settings

| Parameter   | Python scripts | C++ application |
|-------------|----------------|-----------------|
| Bus / Device | 0 / 0 | `/dev/spidev0.0` |
| Mode        | 3 (CPOL=1, CPHA=1) | 3 (`SPI_PORT_DEFAULT_MODE`) |
| Speed       | 1 MHz  | 3 MHz |

## Documentation Usage and Project Navigation
The [Implementation](#implementation) section of this README walks through the C++ application as a series of Steps.  Each Step corresponds to a comment in [SPIExample_RPi5.cpp](./SPIExample_RPi5.cpp) of the form:
```C++
// STEP 2: Bind (allocate) the SPI port
```

The Step numbers in the source are 1, 2, 3, 4, 7, 8 and 9, and this README uses the same numbers, so Steps 5 and 6 do not appear.  The four Python scripts have no Step markers and are described under [Python Examples](#python-examples).  Please refer to the source files directly and **treat the incomplete snippets of code in this README as orientation only**.

## Files

#### Project Files

* [SPIExample_RPi5.cpp](./SPIExample_RPi5.cpp)
* [CMakeLists.txt](./CMakeLists.txt)
* [spi_dev_info_example.py](./spi_dev_info_example.py)
* [spi_dev_info_dr_example.py](./spi_dev_info_dr_example.py)
* [spi_pimu_example.py](./spi_pimu_example.py)
* [spi_pimu_dr_example.py](./spi_pimu_dr_example.py)

Note these are local to this folder.

#### SDK Files

* [ISComm.h](../../../src/ISComm.h)
* [ISPose.h](../../../src/ISPose.h)
* [ISUtilities.h](../../../src/ISUtilities.h)
* [PortFactory.h](../../../src/PortFactory.h)
* [core/spiPort.h](../../../src/core/spiPort.h)
* [core/spiPort.c](../../../src/core/spiPort.c)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Add Includes
Include the ISComm header for the protocol, `PortFactory.h` for `SpiPortFactory`, and `core/spiPort.h` for the SPI port definitions such as the default SPI mode.  Adjust the paths if your project layout differs from the SDK example directory structure.

```C++
#include "ISComm.h"
#include "ISPose.h"
#include "ISUtilities.h"
#include "PortFactory.h"      // SpiPortFactory
#include "core/spiPort.h"     // SPI_PORT_DEFAULT_MODE constant
```

The hardware-specific settings are collected as macros near the top of the file.  Change these to match your wiring:

```C++
#define SPI_DEVICE          "/dev/spidev0.0"
```
```C++
#define SPI_SPEED_HZ        3000000         // 3 MHz
```
```C++
#define DR_GPIO_NUM         25
```

### Step 2: Bind (allocate) the SPI port
The SPI port is created through the SDK's `SpiPortFactory`.  You pass it a `spi://` URL holding the device path and options for the clock speed (`b`), the data-ready GPIO number (`d`) and the SPI mode (`m`).  `bindPort()` allocates the port and applies the options, including exporting and configuring the DR GPIO, but it does not open the device yet.

```C++
    SpiPortFactory& spif = SpiPortFactory::getInstance();

    std::string spiUrl = std::string("spi://") + SPI_DEVICE +
                         "[b" + std::to_string(SPI_SPEED_HZ)         +
                         ",d" + std::to_string(DR_GPIO_NUM)           +
                         ",m" + std::to_string(SPI_PORT_DEFAULT_MODE) + "]";

    port_handle_t port = spif.bindPort(spiUrl);
```

Because a `d` option is given, `portAvailable()` returns non-zero only while the DR GPIO is HIGH, so no SPI transfer happens while the IMX has nothing to send.  Without a `d` option the driver falls back to continuous polling (Strategy A).  Per the comment in the source, DR goes inactive 1-2 bytes before the last byte of a packet is clocked out; the remaining bytes are delivered at the next transaction and the ISB parser handles that across calls.

### Step 3: Open the SPI device
`portOpen()` issues ioctl calls to set the SPI mode, bits-per-word and clock speed on the device file descriptor.  If it fails, the example prints how to enable SPI and releases the port.

```C++
    if (!portIsOpened(port) && portOpen(port) != PORT_ERROR__NONE)
```

### Step 4: Stop all existing device broadcasts
Send the stop-broadcast command so the IMX stops streaming any messages left over from a previous session.  Do this before requesting a new set of messages.

```C++
    is_comm_stop_broadcasts_all_ports(port);
```

### Step 7: Register the ISB data callback
All decoded ISB packets are routed to the handler registered on the port.  The handler receives a `p_data_t`, and the example switches on `data->hdr.id` to store the latest value of each data set and update its counters.

```C++
    is_comm_register_port_isb_handler(port, isbDataHandler);
```
```C++
    switch (data->hdr.id)
    {
    case DID_INS_1:    handleIns1    ((ins_1_t*)    data->ptr);  break;
    case DID_PIMU:     handlePimu    ((pimu_t*)     data->ptr);  break;
    case DID_DEV_INFO: handleDevInfo ((dev_info_t*) data->ptr);  break;
```

### Step 8: Request message broadcasts
`is_comm_get_data(port, dataId, offset, size, periodMultiple)` asks the IMX to broadcast a data set.  An offset and size of 0 requests the complete message, and the period is a multiple of the IMX navigation period (`NAV_DT_MS` in the example, set for the IMX-5 value of about 7 ms; the source comments give about 4 ms for the IMX-6).  The `MS_TO_PERIOD()` macro converts a desired period in milliseconds, rounding up so the rate never exceeds the request.

```C++
    is_comm_get_data(port, DID_INS_1,    0, 0, MS_TO_PERIOD(14));
    is_comm_get_data(port, DID_PIMU,     0, 0, MS_TO_PERIOD(14));
    is_comm_get_data(port, DID_DEV_INFO, 0, 0, MS_TO_PERIOD(2000));
    is_comm_get_data(port, DID_GNSS1_POS, 0, 0, MS_TO_PERIOD(500));
```

### Step 9: Main loop - parse incoming messages and refresh the status display
`is_comm_port_parse_messages()` reads bytes from the SPI port, feeds them through the ISB parser and calls the registered handler for each decoded packet.  The loop only calls it when `portAvailable()` reports data, which with DR configured means the DR GPIO is HIGH.  The status display is redrawn every `DISPLAY_REFRESH_S` seconds using ANSI escape codes.

```C++
    while (g_running && portIsOpened(port))
    {
```
```C++
        if (portAvailable(port))
            is_comm_port_parse_messages(port);
```

On exit the example stops the broadcasts, closes the port and releases it, which also unexports the DR GPIO:

```C++
    is_comm_stop_broadcasts_all_ports(port);
    portClose(port);
    spif.releasePort(port);     // also unexports the DR GPIO via sysfs
```

### Python Examples
The four scripts are independent of the SDK.  Each one builds a `GET_DATA` request, sends it over `spidev`, and parses ISB `DATA` packets out of what it reads back.  They use SPI bus 0, device 0, mode 3, at 1 MHz.

#### `spi_dev_info_example.py` - Device Info, Polling (no DR pin)
Sends `GET_DATA(DID_DEV_INFO)` every 1 second and reads 200 bytes every 250 ms (Strategy A).  Parses and prints the device info each time a response arrives.

**DID:** `DID_DEV_INFO = 1` | **Struct size:** 84 bytes
**Run:** `python3 spi_dev_info_example.py`
**Dependencies:** `python3-spidev`
**Press `Q` to quit.**

#### `spi_dev_info_dr_example.py` - Device Info, Data Ready Pin
Press `R` to send a single-shot `GET_DATA(DID_DEV_INFO)` request (rate-limited to 1 Hz).  Waits up to 250 ms for the DR pin to assert HIGH, then reads 64-byte SPI chunks until DR de-asserts LOW or 250 ms elapses.

**DID:** `DID_DEV_INFO = 1` | **Struct size:** 84 bytes
**Run:** `python3 spi_dev_info_dr_example.py`
**Dependencies:** `python3-spidev`, `python3-lgpio`
**Press `R` to request, `Q` to quit.**

#### `spi_pimu_example.py` - PIMU, Polling (no DR pin)
Sends `GET_DATA(DID_PIMU)` every 1 second and reads 250 bytes every 50 ms (Strategy A).  Prints delta-theta and delta-velocity each time a response arrives, in this form (illustrative values):

```
[   1]  t=   123.456 s  dt=0.0070 s  dTheta=  0.00012,  0.00034,  0.00056 rad  dVel=  0.00001,  0.00002,  0.06807 m/s
```

**DID:** `DID_PIMU = 3` | **Struct size:** 40 bytes
**Run:** `python3 spi_pimu_example.py`
**Dependencies:** `python3-spidev`
**Press `Q` to quit.**

#### `spi_pimu_dr_example.py` - PIMU, Data Ready Pin
Press `R` to send a single-shot `GET_DATA(DID_PIMU)` request (rate-limited to 250 ms).  Waits for DR to assert, then reads until DR de-asserts or 250 ms elapses.

**DID:** `DID_PIMU = 3` | **Struct size:** 40 bytes
**Run:** `python3 spi_pimu_dr_example.py`
**Dependencies:** `python3-spidev`, `python3-lgpio`
**Press `R` to request, `Q` to quit.**

#### Strategy A vs DR-Pin

| | Strategy A (no DR) | DR-Pin |
|---|---|---|
| Extra wiring | None | DR signal required |
| Dependencies | `python3-spidev` | + `python3-lgpio` |
| How it works | Fixed-size read every N ms | Reads only while DR is HIGH |
| Best for | Quick bring-up, simple setups | Accurate timing, lower CPU |

### ISB Packet Format

```
Byte 0-1 : Preamble  0xEF 0x49
Byte 2   : Flags     [7:4] = flags, [3:0] = packet type
Byte 3   : Data ID   (0 for command packets)
Byte 4-5 : Payload size (uint16, little-endian)
Byte 6-N : Payload
Byte N+1 : Fletcher-16 checksum low byte
Byte N+2 : Fletcher-16 checksum high byte
```

| Packet Type | Value | Description |
|-------------|-------|-------------|
| `GET_DATA`  | 3     | Request a DID broadcast |
| `DATA`      | 4     | DID payload response |
| `STOP_ALL`  | 6     | Stop all broadcasts |

`GET_DATA` payload (`p_data_get_t`, 8 bytes):

| Field    | Type   | Description |
|----------|--------|-------------|
| `id`     | uint16 | Data ID to request |
| `size`   | uint16 | Byte count (0 = full struct) |
| `offset` | uint16 | Byte offset (0 = start) |
| `period` | uint16 | Nav-DT multiples (0 = single shot) |

## Compile & Run (Linux)
The C++ application is built for Linux only; its `CMakeLists.txt` skips the target on other platforms.  The Python scripts need no build.

1. Install necessary dependencies
   ``` bash
   # For Debian/Ubuntu linux, install libusb-1.0-0-dev from packages
   sudo apt update && sudo apt install libusb-1.0-0-dev
   ```
2. Enable SPI0 and set up the groups as described in [Raspberry Pi 5 Setup](#raspberry-pi-5-setup), then reboot.
3. Create build directory
   ``` bash
   cd inertial-sense-sdk/ExampleProjects/7_Embedded/Linux_SPI_RPi5
   mkdir build
   ```
4. Run cmake from within build directory
   ``` bash
   cd build
   cmake .. -DCMAKE_BUILD_TYPE=Release
   ```
5. Compile using make
   ``` bash
   make -j$(nproc)
   ```
6. Run executable
   ``` bash
   ./SPIExample_RPi5
   ```
   The application redraws a status display with a count for each requested data set, the runtime, the bytes sent and received, and the last message of each type.  Press Ctrl+C to stop.
7. To run a Python example instead, run one of the scripts from this folder
   ``` bash
   python3 spi_pimu_example.py
   ```

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
