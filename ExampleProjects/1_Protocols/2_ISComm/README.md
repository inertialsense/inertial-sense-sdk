# ISComm (C++)

Talks to an Inertial Sense device over a serial port using the Inertial Sense binary (ISB) protocol, through the SDK's C++ port classes. It stops any streaming the device was doing, asks for the `DID_INS_1` data set, and prints the INS, GNSS position and IMU messages it receives. It is the C++ counterpart of [1_Simple_Comms_C](../1_Simple_Comms_C): the same ISComm protocol layer, but with the port opened and read by the SDK instead of by code in the example.

## What you learn

- Creating and opening a serial port by name: `SerialPortFactory::getInstance()`, `setBaudRate()` and `bindPort()`, then `portIsValid()`, `portIsOpened()` and `portOpen()`. `bindPort()` only allocates the port; it does not open it.
- Stopping everything the device is streaming with `is_comm_stop_broadcasts_all_ports()`.
- Writing a field of a device data set with `is_comm_set_data()`. The example writes `insRotation` inside `DID_FLASH_CONFIG`.
- Receiving data: registering a callback with `is_comm_register_port_isb_handler()`, requesting a data set with `is_comm_get_data()`, and calling `is_comm_port_parse_messages()` in a loop. The callback (`isbDataHandler()`) gets a `p_data_t` and switches on `data->hdr.id` to handle `DID_INS_1`, `DID_INS_2`, `DID_GNSS1_POS` and `DID_IMU`.
- Converting the `DID_INS_2` quaternion to Euler angles with `quat2euler()`.

The source is organised as numbered steps (`STEP 1` to `STEP 9` in the comments), in the order an application would do them.

## Builds on

[1_Simple_Comms_C](../1_Simple_Comms_C), which does the same parsing in plain C without the SDK's port classes.

## Hardware

1 Inertial Sense device (IMX-5 or similar) connected to a serial port or USB serial port. No external service.

## Build

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `build/1_Protocols/2_ISComm/ISCommExample`.

Or on its own:

```bash
cmake -S 1_Protocols/2_ISComm -B build
cmake --build build
```

On Linux install the libusb development package first (`sudo apt install libusb-1.0-0-dev`), and add your user to the `dialout` group to open serial ports (`sudo usermod -a -G dialout $USER`, then log out and in).

The `CMakeLists.txt` compiles the SDK's `serialPort.c` into the example directly, in addition to linking the SDK library. `setup_debug.sh` in this directory wipes and recreates a `build` directory here and configures it with `-DCMAKE_BUILD_TYPE=Debug`.

## Run

```
ISCommExample <port>
```

| Argument | Meaning |
| --- | --- |
| `<port>` | The serial port of the device, for example `/dev/ttyACM0` or `COM5`. Required. |

The baud rate is fixed in the source at 921600. Without the argument the program prints a usage line and exits with -1. It exits with -2 if the port cannot be allocated and -3 if it cannot be opened.

```bash
./ISCommExample /dev/ttyACM0
```

The program does not exit by itself. The loop runs while the port is open, so stop it with Ctrl+C.

The example changes the device configuration: before it requests data it writes an INS output rotation of 90 degrees roll (`insRotation`) to `DID_FLASH_CONFIG`. Nothing in the example sets it back. The `#if 1` block around that call can be removed if you do not want this.

## Expected output

The example requests only `DID_INS_1`, with a period multiple of 100, so after start-up it prints one line per received `DID_INS_1` message. The format string in `handleIns1Message()` is:

```
INS TimeOfWeek: 1080.433s, LLA: 40.0000000,-111.0000000,1400.00, Euler:  -0.4,  0.1, 12.3
```

The values above are illustrative; a real run prints the device's own time of week, position and attitude, with the attitude converted from radians to degrees. The `DID_INS_2` (`INS TimeOfWeek:`, same layout), `DID_GNSS1_POS` (`GPS TimeOfWeek: ...ms, LLA: ...`) and `DID_IMU` (`IMU Time: ...s, PQR: ..., ACC: ...`) handlers print only if you also request those data sets, for example by adding another `is_comm_get_data()` call.

## Test

No automated test exists yet for this example.

## SDK files used

- [ISComm.h](../../../src/ISComm.h): the `is_comm_*` functions and the `p_data_t` structure.
- [PortFactory.h](../../../src/PortFactory.h): `SerialPortFactory` and its `bindPort()` and `setBaudRate()`.
- [core/base_port.h](../../../src/core/base_port.h): the `port*()` functions such as `portOpen()` and `portIsOpened()`.
- [data_sets.h](../../../src/data_sets.h): the data IDs and structures (`DID_INS_1`, `ins_1_t`, `nvm_flash_cfg_t`).
- [ISPose.h](../../../src/ISPose.h): `quat2euler()`.
- [ISUtilities.h](../../../src/ISUtilities.h): `SLEEP_MS()`, used in the receive loop.
