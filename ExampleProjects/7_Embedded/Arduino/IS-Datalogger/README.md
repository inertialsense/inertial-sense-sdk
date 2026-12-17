# SDK: Arduino IS-Datalogger Example Project

## Introduction
This [IS-Datalogger Example](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/7_Embedded/Arduino/IS-Datalogger) project demonstrates a lightweight, fairly generic serial-data logger built from an Arduino sketch and a minimal use of the Inertial Sense SDK.  The sketch configures RMC options on an IMX or GPX to stream data sets over a UART (generally Ser2), and writes the raw UART data to an SD card for post-processing.  This is similar to collecting PPD logs through the EvalTool, but it collects raw data.  **This example requires an IMX or GPX device wired to an Arduino-compatible board with an SD card, such as an Adafruit Feather M0 Adalogger.**

## Purpose and Design
The sketch is intended to run on an Adafruit Feather M0 "Adalogger", which has an integrated SD card.  It may run on other Arduino devices that have an SD card configured on the default pins.  The Adalogger has an additional GPIO (pin "8") assigned to a second (green) LED, in addition to a GPIO (pin "7") used as the SD card detect pin.  The sketch uses these pins:

```C++
const int PUSH_BUTTON = A0;
const int LED_RED = LED_BUILTIN;
const int LED_GREEN = 8;
const int SD_CARD_DETECT = 7;
const int SD_CHIP_SELECT = 4;
```

The sketch uses the SDK only to build the message that tells the device what to stream.  The data the device sends back is not parsed: bytes read from `Serial1` are buffered and written to the current log file as they arrive.  When the user starts logging by pressing the push-button, the sketch sends a `DID_RMC` message with the configured bits and options, resends it every 60 seconds while logging so that streaming continues if something else changes the RMC settings, and sends it with zero bits and options to stop streaming.

### Hookup
Connect the IMX/GPX Ser2 (or any available UART line) to the Arduino/Feather's D0 (TX) and D1 (RX) pins.  Share the ground, and provide power (both the Feather and the IMX are 3.3v, so that should be easy).

Finally, optionally (but _**strongly recommended**_), attach a push-button of your choice between GND and "A0".  This button will start/stop logging, but you can also configure logging to start automatically.

## Files

#### Project Files

* [IS-Datalogger.ino](./IS-Datalogger.ino)
* [ImportSdkFiles.sh](./ImportSdkFiles.sh)
* [ImportSdkFiles.bat](./ImportSdkFiles.bat)

Note these are local to this folder.

#### SDK Files

These are the files that `ImportSdkFiles.sh` copies.  `ImportSdkFiles.bat` copies a shorter list: `data_sets.h`, `ISComm.h`, `ISComm.c`, `ISConstants.h` and `rtk_defines.h`.

* [data_sets.h](../../../../src/data_sets.h)
* [data_sets.c](../../../../src/data_sets.c)
* [ISComm.h](../../../../src/ISComm.h)
* [ISComm.c](../../../../src/ISComm.c)
* [ISConstants.h](../../../../src/ISConstants.h)
* [rtk_defines.h](../../../../src/rtk_defines.h)
* [core/base_port.c](../../../../src/core/base_port.c)
* [core/base_port.h](../../../../src/core/base_port.h)
* [core/msg_logger.h](../../../../src/core/msg_logger.h)
* [core/types.h](../../../../src/core/types.h)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Include the SDK and configure the buffers
The sketch sets the serial buffer sizes before any includes, then includes the SD, JSON and ISComm headers.  Debug output over the USB serial port is compiled in only if `DEBUG_LOGGING` is defined, and the source warns that the logger will not start until that port is connected, so leave it disabled for stand-alone logging.

```C++
#define SERIAL_TX_BUFFER_SIZE 64
#define SERIAL_RX_BUFFER_SIZE 1024
```
```C++
#include <SPI.h>
#include <SD.h>
#include <ArduinoJson.h>

#include "ISComm.h"
```

### Step 2: Read the configuration
`readConfig()` fills a `config_s` structure, starting from built-in defaults.  If the `_logger.cfg` file does not exist on the SD card, `writeDefaultConfig()` creates it first.  Values from the file then override the defaults.

```C++
struct config_s {
  rmc_t rmc;                    // configured RMC bits/options which are sent to the device when logging is requested
  uint32_t max_file_size;       // the maximum size of each log file before a new one is created
  bool log_on_startup;          // flag indicating if we should log on startup.
} config;
```

### Step 3: Tell the device what to stream
`stream_configure_PPD()` packs a `DID_RMC` message into a buffer with `is_comm_data_to_buf()` and writes it to the device on `Serial1`.  Calling it with the default arguments of 0 turns streaming off.

```C++
  int len = is_comm_data_to_buf(buf, sizeof(buf), &commTx, DID_RMC, sizeof(rmc_t), 0, (void*)&rmc);
  Serial1.write(buf, len);
```

### Step 4: Start and stop logging
`startLogging()` initializes the SD card, reads the configuration, reads and increments the log number stored in `_last.mta`, starts the data stream and opens the first log file.  `stopLogging()` closes the file and turns streaming off.

```C++
  // first configure the data stream
  stream_configure_PPD(config.rmc.bits, config.rmc.options);
```

Log files are written to a `log_NNNN` directory, named `NNNNNNNN.raw`, and an existing file of the same name is deleted rather than appended to.

```C++
  sprintf(dirName, "log_%04d", log_num);
  sprintf(logName, "%s/%08d.raw", dirName, file_num++);
```

### Step 5: Buffer data and write it to the SD card
`writeData()` copies incoming bytes into a buffer and writes to the file only when the card reports it can accept a full chunk, to avoid blocking on the SD card.

```C++
  unsigned int chunkSize = file.availableForWrite();
  if (chunkSize && (buffer[cur_buff].len >= chunkSize)) {
```

### Step 6: Main loop
`loop()` checks the push-button, reads all available bytes from `Serial1`, and starts a new file when the current one exceeds `max_file_size`.  The button toggles logging only when released after being held longer than 1200 ms, so a short press does nothing.

```C++
      if (now - last_hold > 1200) {
        toggleLogging();
      }
```
```C++
    int bytesRead = Serial1.readBytes(ser_buf, bytesToRead);
```
```C++
      if (file_size > config.max_file_size) {
        logFile.close();
        logFile = openLog();
      }
```

If the sketch is not logging, received data is discarded.

## Compile & Run (Arduino IDE)

This is a standard Arduino INO project, and can be opened directly by the Arduino IDE (> 2.x).

1. Run the SDK import script from this directory.  Use `ImportSdkFiles.sh` on Mac/Linux.  This copies the needed header/source files from the parent SDK directory into `~/Arduino/libraries/IS_SDK`, so the Arduino IDE can load them.
   ``` bash
   cd inertial-sense-sdk/ExampleProjects/7_Embedded/Arduino/IS-Datalogger
   ./ImportSdkFiles.sh
   ```
   On Windows, `ImportSdkFiles.bat` copies its shorter file list into `src\ISsdk` in this directory instead.  See the [Arduino overview](../README.md) for the file lists and destinations of both scripts.
2. Install the two standard Arduino libraries this project requires, both available from the Arduino IDE's "Library Manager":
   * SD >v1.2.4 (Arduino/SparkFun)
   * ArduinoJson >v7.0.3 (Benoit Blanchon)
3. Configure the Board in the IDE.  If you are using the Adafruit Adalogger, you will need to install the Adafruit boards package.  You can find these instructions on the Adafruit website; this process is very well documented there.
4. Connect the board to the PC using the USB connection, and then "Build and Upload" to the device.

### Preparing the SD Card
Find a microSD card, ideally Class 10, and minimum 8GB.  32GB or 64GB sizes are recommended.  The SD card needs to be formatted for FAT16 or FAT32.

After formatting, you can create a configuration file (below) to customize the behavior, but it is not required.  You can insert the SD card now, if you want to use the default settings.

### Configuration
IS-DataLogger will read a Json file `_logger.cfg` from the root directory of the SD card.  This simple file defines parameters regarding RMC bit (DIDs to stream) and RMC options (flags about how to stream those DIDs), as well as maximum file-size, etc.  If the file is missing, the sketch writes one with its default values.

_logger.cfg (the values `writeDefaultConfig()` writes):
```json
{
  "rmc_bits": "0xc000009001353ce2",
  "rmc_options": "0x0",
  "max_file_size": 512000,
  "log_on_startup": true
}
```
`rmc_bits` - defines which DIDs to stream to the logger.  Give it as a hexadecimal string.  If the key is missing from the file, the sketch uses `0xc000009001353ce2`.

`rmc_options` - defines which flags/options to apply to the request, these can be found in the data_sets.h, `RMC_OPTION_*` #defines.

`max_file_size` - defines the maximum size of each log file.  Anytime a log file exceeds this size, a new log file will be created with an incremented file name.

`log_on_startup` - determines whether logging will start automatically after power-on.  If `true` logging is started automatically.  If `false` logging must be manually started by pressing the push-button for longer than 1.2 seconds (this "long press" is by design, to prevent accidental start/stop).

### Operation
Operation is pretty simple, as there is a minimal user-interface (LEDs and 1 button).

Checklist:

- microSD card (Class 10), formatted for FAT16 or FAT32.
- Insert microSD card into the SD card slot.
- Provide Power to the Logger (Adalogger).  It may take 2-3 seconds before the logger initializes completely.
- If the SD card is detected correctly, the GREEN LED will illuminate.  If the green LED does not light up, please remove and re-insert the SD card.
- Once initialized, if IDLE (not logging) the RED LED will blink briefly, once per second.
- Press and Hold the push-button for 2 seconds, then release.
- The RED LED should begin flickering (the LED indicates received data and will "flicker" as data is received).  NOTE that the default (no traffic) state of the LED is SOLID, and blinks off as data is received.  The more data received, the more the LED will appear to dim.
- When you wish to finish logging, it is recommended that you "Press and Hold" the push-button for 2 seconds, and then release, to disable streaming, and stop logging.  Once the logs are properly closed, the red LED will return to its IDLE (blinking) state.

IMPORTANT NOTE: Turning the device off without first stopping the logger risks data loss and (though rare) SD card corruption.  Sometimes you can't avoid a power-off, and it's generally OK, but we strongly encourage stopping the logger before you power off or remove the SD Card.

## Known Problems
With the import scripts as they are, the sketch does not compile.  Compiling IS-Datalogger stops with `fatal error: ISUtilities.h: No such file or directory`, raised from `core/base_port.c`.  `ImportSdkFiles.sh` copies `core/base_port.c`, which includes `ISUtilities.h`, but `ISUtilities.h` is not among the files it copies.

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
