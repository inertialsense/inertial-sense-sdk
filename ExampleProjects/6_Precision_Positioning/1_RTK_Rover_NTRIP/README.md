# RTK Rover over NTRIP

Receives RTCM3 corrections from an NTRIP caster and forwards them to an Inertial Sense device, so the device can compute an RTK position. The example prints the device's position, accuracy, fix type and the age of the corrections once per position message.

## What you learn

- Subclassing `ISDevice` (`NtripRover`) and overriding `step()` and `onIsbDataHandler()`. The subclass must be owned by a `std::shared_ptr`, because `ISDevice` uses `shared_from_this()`.
- Binding a serial port by name with `SerialPortFactory::bindPort()` and giving it to the device with `ISDevice::assignPort()`.
- Opening the device with `ISDevice::connect()`.
- Stopping any existing broadcasts with `ISDevice::StopBroadcasts()` and requesting data with `ISDevice::GetData()`. The example requests `DID_SYS_PARAMS`, `DID_GPX_STATUS`, `DID_GNSS1_POS` and `DID_GNSS1_RTK_POS_REL`.
- Forwarding corrections with `NtripCorrectionService`: `addPort()` selects the device's port as the destination, `connect()` takes an `ntrip://` URL, and `step()` receives data from the caster, forwards it, and reconnects with a backoff if the connection drops.
- Checking the connection with `NtripCorrectionService::isConnected()` and reading the last error text with `getLastResultString()`.
- Sending the rover's position to the caster with `NtripCorrectionService::updatePosition()`, here every 5 seconds and only when the device has a 3D fix or better.
- Reading RTCM3 message counts with `NtripCorrectionService::getMessageStats()`.
- Decoding the fix type from `gnss_pos_t::status & GNSS_STATUS_FIX_MASK` and the age of the corrections from `gnss_rtk_rel_t::differentialAge`.

The NTRIP connection is not opened until the device reports a 3D fix, because `NtripRover::step()` waits for one.
## Builds on

[2_Custom_Device](../../3_Extending/2_Custom_Device), which shows how to derive from `ISDevice`.

## Hardware

1 Inertial Sense device (IMX-5 or similar) on a serial port, with a GNSS antenna that has a clear view of the sky. The example does nothing with corrections until the device has a 3D fix.

An external correction service is required: an NTRIP caster that the computer can reach over the network, a mount point on it that suits your location, and an account if the caster requires one. The example does not provide or simulate a caster.

## Build

From the `ExampleProjects` directory, as part of the full examples build:

```bash
cmake -S . -B build
cmake --build build
```

The executable is `build/6_Precision_Positioning/1_RTK_Rover_NTRIP/ISNtripRoverExample`.

Or on its own:

```bash
cmake -S 6_Precision_Positioning/1_RTK_Rover_NTRIP -B build
cmake --build build
```

On Linux, install the libusb development package first (`sudo apt install libusb-1.0-0-dev`) and make sure your user can open serial ports (member of the `dialout` group). See [ExampleProjects/README.md](../../README.md).

## Run

```
ISNtripRoverExample <serial_port> <ntrip_url>
ISNtripRoverExample -h | --help
```

| Argument | Meaning |
| --- | --- |
| `<serial_port>` | Serial port of the device, for example `/dev/ttyACM0` or `COM3` |
| `<ntrip_url>` | `ntrip://[username:password@]host:port/mountpoint` |
| `-h`, `--help` | Print the usage text and exit |

Both arguments are required. The URL must start with `ntrip://`. Do not wrap the parts in angle brackets; the shell treats them as redirects.

```bash
./ISNtripRoverExample /dev/ttyACM0 ntrip://myuser:mypass@192.168.1.100:7777/MOUNT
```

If the port cannot be opened, the example prints `Unable to connect to the specified port.` and exits with a non-zero status. Otherwise it runs until you stop it with Ctrl+C.

## Expected output

Each position message prints one line. The values below are illustrative.

```
LL 40.123456789 -111.123456789, hacc 0.02m, age 1.0s, fix-RTK         BASE: 1523
```

- `LL` is latitude and longitude in degrees, `hacc` the horizontal accuracy in metres, and `age` the time since the last correction message.
- `fix-` is one of `None`, `3D`, `RTK-Single`, `RTK-Float` or `RTK`.
- The last field is `BASE: No data` while the device reports missing base data, otherwise `BASE: <n>`, the total count of RTCM3 messages received from the caster.
- `Waiting for fix...` is printed every 5 seconds while the device has no 3D fix.
- Once there is a 3D fix, `NTRIP: connected to caster` is printed when the connection comes up. A failing connection prints `NTRIP: <reason>` when the reason changes, and repeats it at most every 10 seconds.
- `IMX reset detected...` or `GPX reset detected...` is printed if the device uptime goes backwards.

## Test

No automated test exists yet for this example. It needs a device with GNSS reception and an NTRIP caster.

## SDK files used

- [ISDevice.h](../../../src/ISDevice.h): `ISDevice`, the base class of `NtripRover`.
- [NtripCorrectionService.h](../../../src/NtripCorrectionService.h): the NTRIP client and the forwarding of corrections.
- [PortManager.h](../../../src/PortManager.h) and [DeviceManager.h](../../../src/DeviceManager.h): included by the example.
- [PortFactory.h](../../../src/PortFactory.h): `SerialPortFactory::bindPort()`.
- [data_sets.h](../../../src/data_sets.h): `gnss_pos_t`, `gnss_rtk_rel_t`, `sys_params_t`, `gpx_status_t` and the `DID_*` constants.
