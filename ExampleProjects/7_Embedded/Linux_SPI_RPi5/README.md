# Linux SPI Host (Raspberry Pi 5)

Talks to an Inertial Sense IMX over SPI from a Linux computer. The directory holds one C++ program, `SPIExample_RPi5`, that uses the SDK's SPI port, and four Python scripts that do the same job without the SDK by building and parsing Inertial Sense binary (ISB) packets themselves. It is written for a Raspberry Pi 5 on SPI bus 0, chip select 0, and builds only on Linux.

## What you learn

In `SPIExample_RPi5.cpp`:

- Creating an SPI port from a URL with `SpiPortFactory::bindPort()`. The URL has the form `spi://<device>[b<hz>,d<gpio>,m<mode>]`: `b` is the clock in Hz, `d` is the data-ready GPIO number (omit it to disable data-ready gating) and `m` is the SPI mode.
- Opening and closing the port with `portOpen()`, `portIsOpened()`, `portClose()` and `SpiPortFactory::releasePort()`.
- Gating reads on the data-ready pin: with a `d` option, `portAvailable()` is non-zero only while the pin is high, so the loop reads only when the device has data. Without it the port always reports data available, which is polling.
- Stopping existing broadcasts with `is_comm_stop_broadcasts_all_ports()`.
- Requesting data with `is_comm_get_data()`, where the period argument is a multiple of the device's navigation period.
- Receiving data with `is_comm_register_port_isb_handler()` and `is_comm_port_parse_messages()`.
- Handling `DID_INS_1`, `DID_PIMU`, `DID_DEV_INFO` and `DID_GNSS1_POS` in the handler.

In the Python scripts:

- The ISB packet layout: preamble `0xEF 0x49`, a flags byte whose low four bits are the packet type, a data ID byte, a 16-bit payload size, the payload and a Fletcher-16 checksum.
- The `GET_DATA` request payload (data ID, size, offset and period, each 16-bit) and the packet types used: `GET_DATA` (3), `DATA` (4) and stop-all-broadcasts (6).
- Two ways to read: reading a fixed block of bytes on a timer, or reading only while the data-ready pin is high.

## Builds on

[1_ISComm](../../1_Protocols/1_ISComm), which parses the same protocol with the SDK's port classes. This example replaces the serial transport with SPI. The example before it in learning order is [1_RTK_Rover_NTRIP](../../6_Precision_Positioning/1_RTK_Rover_NTRIP).

## Hardware

1 Inertial Sense IMX device with its SPI interface available, and a Raspberry Pi 5 (or another Linux computer with a `/dev/spidev` device).

Wiring, from the comments in `SPIExample_RPi5.cpp`:

| IMX signal | Raspberry Pi 5 header pin | BCM GPIO | Notes |
| --- | --- | --- | --- |
| SPI_SCLK | 23 | GPIO11 | SPI0 clock |
| SPI_MOSI | 19 | GPIO10 | host to device |
| SPI_MISO | 21 | GPIO9 | device to host |
| SPI_nCS | 24 | GPIO8 | SPI0 chip select 0, active low |
| DR (data ready) | 22 | GPIO25 | active high; used by the C++ program and the `*_dr_example.py` scripts |
| nSPI_EN | GND (pin 6 is ground) | | held low at power-up to enable SPI |
| GND | GND | | common ground |

- The C++ source notes that the pin used for nSPI_EN doubles as the external GPS PPS input on the module. A PPS signal driven on it overrides nSPI_EN and silently disables SPI, so disconnect or inhibit PPS output from any GNSS receiver connected to that pin. Take the pad names for your module from its datasheet.
- The IMX requires SPI mode 3; both the C++ program and the scripts use it.

Raspberry Pi 5 setup, from the same comments:

1. Enable SPI0 by adding `dtoverlay=spi0-1cs` to `/boot/firmware/config.txt` (one chip select, no conflicts), or `dtparam=spi=on` (both chip selects), then reboot.
2. Check that `/dev/spidev0.0` exists.
3. Add your user to the `spi` and `gpio` groups, then log out and in: `sudo usermod -aG spi,gpio $USER`.
4. For the Python scripts: `sudo apt install python3-spidev`, and for the data-ready scripts also `sudo apt install python3-lgpio`. The scripts use type-hint syntax (`dict | None`) that needs Python 3.10 or newer.

## Build

The C++ program is built as part of ExampleProjects on Linux. From the `ExampleProjects` directory:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `build/7_Embedded/Linux_SPI_RPi5/SPIExample_RPi5`.

Or on its own:

```bash
cmake -S 7_Embedded/Linux_SPI_RPi5 -B build
cmake --build build
```

On other platforms the CMake file prints a message and skips the example. It compiles the SDK's [spiPort.c](../../../src/core/spiPort.c) directly, so the SPI port is present whatever the prebuilt SDK library contains. Install the libusb development package first (`sudo apt install libusb-1.0-0-dev`), as for the other examples; see [ExampleProjects/README.md](../../README.md).

The Python scripts need no build.

## Run

C++ program, which takes no command-line arguments:

```bash
./SPIExample_RPi5
```

It stops on Ctrl+C or SIGTERM. Its settings are `#define`s at the top of `SPIExample_RPi5.cpp`, so change them and rebuild:

| Setting | Value in the source | Meaning |
| --- | --- | --- |
| `SPI_DEVICE` | `/dev/spidev0.0` | SPI device node |
| `SPI_SPEED_HZ` | 3000000 | SPI clock |
| `DR_GPIO_NUM` | 25 | BCM GPIO number of the data-ready line; passed to the Linux sysfs GPIO interface |
| `NAV_DT_MS` | 7 | The device's navigation period, used to convert milliseconds to the period multiple. The source comments give about 7 ms for IMX-5 and about 4 ms for IMX-6 |

Python scripts, which take no arguments and are run from this directory. Each stops on `Q`:

| Script | What it does | Needs |
| --- | --- | --- |
| `spi_dev_info_example.py` | Sends a `GET_DATA` for `DID_DEV_INFO` every second and reads 200 bytes every 250 ms | `python3-spidev` |
| `spi_pimu_example.py` | Sends a `GET_DATA` for `DID_PIMU` every second and reads 250 bytes every 50 ms | `python3-spidev` |
| `spi_dev_info_dr_example.py` | Press `R` to request `DID_DEV_INFO` once (at most once per second); waits for data ready, then reads 64-byte chunks while it stays high | `python3-spidev`, `python3-lgpio` |
| `spi_pimu_dr_example.py` | Press `R` to request `DID_PIMU` once (at most every 250 ms); same reading method | `python3-spidev`, `python3-lgpio` |

The scripts use bus 0, device 0, mode 3 and 1 MHz. Their `NAV_DT_MS` constant is 4 in `spi_dev_info_example.py` and `spi_pimu_dr_example.py` and 7 in `spi_pimu_example.py`. The data-ready scripts read GPIO25 through `/dev/gpiochip4`, which is the Raspberry Pi 5 GPIO chip.

```bash
python3 spi_dev_info_example.py
```

## Expected output

`SPIExample_RPi5` redraws one status screen in place every 0.25 seconds. The values below are illustrative.

```
=============================================================
 InertialSense SPI Example  |  /dev/spidev0.0  |  3.0 MHz
=============================================================

Streaming started.  Press Ctrl+C to stop.
  DID_INS_1    @ ~14 ms  (~71 Hz)   received:        120
  DID_PIMU     @ ~14 ms  (~71 Hz)   received:        120
  DID_DEV_INFO @ ~2 s    (0.5 Hz)   received:          1
  DID_GNSS1_POS @ ~504 ms (~2 Hz)    received:          4

Runtime:     1.7 s    Bytes TX:         80    Bytes RX:       9000

--- Last Messages -----------------------------------------------
[INS1]     tow=   123.456 s   LLA=  40.1234567, -111.1234567,  1400.00 m   euler=   0.1,   -0.2,   90.0 deg
[PIMU]     t=   123.456 s   dt=0.0140 s   dTheta=  0.0001,   0.0003,   0.0006 rad   dVel=  0.0000,   0.0000,   0.1361 m/s
[DEV_INFO] SN=123456       HW=5.0.0.0   FW=3.2.0.0
[GPS1_POS] towMs=123456     ms   LLA=  40.1234567, -111.1234567,  1400.00 m   fix=3   sats=18
```

Until a message arrives its line shows `(waiting...)`. The rates in the header lines are the requested rates, not measured ones.

The Python scripts print one block per decoded message. For example `spi_pimu_example.py`:

```
[   1]  t=   123.456 s  dt=0.0070 s  dTheta=  0.00012,  0.00034,  0.00056 rad  dVel=  0.00001,  0.00002,  0.06807 m/s
```

The `DID_DEV_INFO` scripts print `[n]  SN=...  FW=...  HW=...  Build=...  Proto=...  Repo=...` followed by a second line with the manufacturer, build date and time and additional info. The data-ready scripts also print `>> GET_DATA sent`, the number of bytes read, and a `[!]` line on a data-ready timeout.

## Test

No automated test exists yet for this example. It needs an IMX wired to a Linux SPI host.

## SDK files used

- [PortFactory.h](../../../src/PortFactory.h): `SpiPortFactory` and the `spi://` URL format.
- [spiPort.h](../../../src/core/spiPort.h) and [spiPort.c](../../../src/core/spiPort.c): the Linux SPI port, including the sysfs data-ready GPIO.
- [ISComm.h](../../../src/ISComm.h): `is_comm_get_data()`, `is_comm_port_parse_messages()`, `is_comm_register_port_isb_handler()` and `is_comm_stop_broadcasts_all_ports()`.
- [data_sets.h](../../../src/data_sets.h): `ins_1_t`, `pimu_t`, `dev_info_t`, `gnss_pos_t` and the `DID_*` constants.
- [ISPose.h](../../../src/ISPose.h) and [ISUtilities.h](../../../src/ISUtilities.h): included by the example.
