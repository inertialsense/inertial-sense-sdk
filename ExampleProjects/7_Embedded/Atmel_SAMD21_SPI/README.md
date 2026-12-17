# SDK: Atmel SAMD21 SPI Example Project

## Introduction
This [Atmel SAMD21 SPI Example](https://github.com/inertialsense/inertial-sense-sdk/tree/release/ExampleProjects/7_Embedded/Atmel_SAMD21_SPI) project demonstrates how a microcontroller can talk to an Inertial Sense IMX-5 over SPI using the SDK's ISComm protocol code.  It is an Atmel Start configuration plus application source for a SAMD21 (SAMD21G18A) that acts as the SPI master, and forwards what it receives from the IMX to a host computer over a USB CDC (virtual serial) port.  **This example requires an IMX-5, a SparkFun SAMD21 Mini Breakout and an Atmel-ICE programmer, and is built with Microchip Studio.**

## Purpose and Design
The example is a small SPI-to-USB bridge.  The SAMD21 reads bytes from the IMX over SPI and feeds them to `is_comm_buffer_parse_messages()`.  Bytes received on the USB CDC port from the host are placed in an SPI output buffer and clocked out to the IMX, so a host application can send requests to the IMX through the SAMD21.  The SDK files `ISComm.c` and `data_sets.c` are compiled into the project, so the same protocol code that runs on a PC runs on the SAMD21.

The SPI master is configured in the Atmel Start file [IS_SPI_example.atstart](./IS_SPI_example.atstart) as SERCOM1 at 2 MHz, 8-bit characters, MSB first, with the clock high when idle and sampling on the trailing edge (SPI mode 3).  The chip select is driven as an ordinary GPIO.  The pins used, taken from the configuration file, are:

| Label | Pad | Mode |
|-------|-----|------|
| SPI_MOSI | PA16 | SERCOM1 MOSI |
| SPI_CLK | PA17 | SERCOM1 SCK |
| SPI_CS | PA18 | Digital output, initially high |
| SPI_MISO | PA19 | SERCOM1 MISO |
| DATA_READY | PB09 | Digital input |
| MODE_SELECT | PA04 | Digital input, pull-down |
| USB_DM / USB_DP | PA24 / PA25 | USB |

The application has two ways of reading from the IMX, chosen by the `MODE_SELECT` input.  When `MODE_SELECT` is low, the SAMD21 reads a fixed block of bytes on every pass of the main loop and does not use the data-ready line.  When `MODE_SELECT` is high, it reads in small chunks only while the `DATA_READY` input from the IMX is high.

### Hardware Requirements

* [IMX-5](https://docs.inertialsense.com/user-manual/hardware/module_imx5/)
* [Sparkfun SAMD21 Mini Breakout](https://www.sparkfun.com/sparkfun-samd21-mini-breakout.html)
* [Atmel Ice](https://www.microchip.com/en-us/development-tool/atatmel-ice)

### Software Requirements

* [Microchip Studio](https://www.microchip.com/en-us/tools-resources/develop/microchip-studio)

## Files

#### Project Files

* [IS_SPI_example.atstart](./IS_SPI_example.atstart)
* [IS_SPI_Example.h](./IS_SPI_Example.h)
* [IS_SPI_Example.c](./IS_SPI_Example.c)
* [atmel_start.h](./atmel_start.h)
* [main.c](./main.c)

Note these are local to this folder.

#### SDK Files

* [ISComm.c](../../../src/ISComm.c)
* [ISComm.h](../../../src/ISComm.h)
* [ISConstants.h](../../../src/ISConstants.h)
* [data_sets.c](../../../src/data_sets.c)
* [data_sets.h](../../../src/data_sets.h)
* [rtk_defines.h](../../../src/rtk_defines.h)

Note files/paths list entries relative to SDK `src/` folder.

## Implementation

### Step 1: Initialize ISComm and register the data handler
`IS_SPI_Example()` is called from `main()` after `atmel_start_init()`.  It initializes an `is_comm_instance_t` on a local buffer and registers `parse_isb` as the handler for decoded ISB packets.

```C
// Inertial Sense is_comm_instance_t
is_comm_instance_t comm;
```
```C
    uint8_t buffer[2048];
    is_comm_init(&comm, buffer, sizeof(buffer));
```
```C
    s_callbacks.isbData = parse_isb;
    s_callbacks.nmea = loadUSBOutBuff;
```

`parse_isb` re-encodes each decoded ISB packet with `is_comm_write()` into the USB output buffer, and `loadUSBOutBuff` appends bytes to that buffer:

```C
int parse_isb(unsigned int port, p_data_t* data)
{
    is_comm_write(loadUSBOutBuff, 0, &comm, PKT_TYPE_DATA, data->hdr.id, data->hdr.size, data->hdr.offset, data->ptr);
}
```

### Step 2: Read from the IMX over SPI
Both read functions fill the transmit buffer with `0xff` so no old messages are sent to the IMX, pull the chip select low, run `spi_m_sync_transfer()`, release the chip select, and store the received bytes with `loadSPIInBuffer()`.

Without the data-ready line, `SPIReadNoDR()` reads `NO_DR_READ_SIZE` (100) bytes:

```C
    spi_xfer_data.size = NO_DR_READ_SIZE;
    
    gpio_set_pin_level(SPI_CS, false);
```

With the data-ready line, `SPIReadDR()` reads `DR_READ_SIZE` (10) bytes at a time while `DATA_READY` is high.  The source comment notes that one more chunk is read afterwards because data ready goes low one byte early:

```C
    while ((gpio_get_pin_level(DATA_READY)) && ((readAmt+DR_READ_SIZE) < BUFF_SIZE))
    {
        spi_xfer_data.rxbuf = &spiRxBuff[readAmt];
        readAmt += spi_m_sync_transfer(&SPI_0, &spi_xfer_data);
    }
```

### Step 3: Request data from the IMX (optional)
`readEveryXms_requestDIDs()` is a helper that sends `GET_DATA` requests for `DID_INS_1` and `DID_PIMU` using `is_comm_get_data()`, with `spiPortWriteCom` as the function that writes into the SPI transmit buffer.  It is called from a 10 ms timer flag, but its call in the main loop is commented out, so the example as written relies on requests sent from the host over USB.

```C
        is_comm_get_data(spiPortWriteCom, 0, &comm, DID_INS_1, sizeof(ins_1_t), 0, 0);
        is_comm_get_data(spiPortWriteCom, 0, &comm, DID_PIMU, sizeof(pimu_t), 0, 0);
```

### Step 4: Parse the SPI input and forward it over USB
`unloadSpiInBuff()` passes everything collected from SPI to ISComm, and then writes the USB output buffer to the CDC port.  If `DIRECT_PASSTHROUGH` is defined, the SPI bytes are copied to the USB output buffer unparsed instead.

```C
            is_comm_buffer_parse_messages(spiInBuff, spiInBuffIdx, &comm, &s_callbacks);
```
```C
        cdcdf_acm_write((uint8_t *)USBOutBuff, USBOutSize);
```

### Step 5: Forward USB input to the IMX
When the host sends bytes to the USB CDC port, the bulk-read callback stores them in `USBInBuff`.  `checkUSB()` moves them to the SPI output buffer, and `unloadSpiOutBuff()` clocks them out to the IMX.

```C
        loadSPIOutBuffer(USBInBuff, USBInCnt);
```

### Step 6: Main loop
The loop services USB, then picks the read mode from `MODE_SELECT`, then sends and processes the buffers.

```C
        checkUSB();    
        
        // read more if needed
        if (!(gpio_get_pin_level(MODE_SELECT)))
        {
            SPIReadNoDR();
            //readEveryXms_requestDIDs();
            //readEvery();
        }
        else 
        {
            if (gpio_get_pin_level(DATA_READY))
            {
                // data ready implimentation
                SPIReadDR();
            }
        }
        
        unloadSpiOutBuff();
        unloadSpiInBuff();
```

## Compile & Run (Microchip Studio)

1. Navigate to Atmel's project configuration site (https://start.atmel.com/).
2. Click 'Load Project From File'.
3. Browse to and select 'IS_SPI_example.atstart'.
4. Click 'Open Selected File'.
5. Click 'Export Project'.
6. Name the project 'IS_SPI_example'.
7. Click 'Download Pack'.
8. Open the downloaded 'IS_SPI_example.atzip' file.
9. Click 'Ok' in the import project window.
10. Delete the following files from the project directory.
    * `atmel_start.h`
    * `main.c`
    * `usb_start.c`
    * `usb_start.h`
11. Add the following files from the Inertial Sense SDK to the project directory.
    * `ExampleProjects/7_Embedded/Atmel_SAMD21_SPI/IS_SPI_Example.h`
    * `ExampleProjects/7_Embedded/Atmel_SAMD21_SPI/IS_SPI_Example.c`
    * `ExampleProjects/7_Embedded/Atmel_SAMD21_SPI/atmel_start.h`
    * `ExampleProjects/7_Embedded/Atmel_SAMD21_SPI/main.c`
    * `src/ISComm.c`
    * `src/ISComm.h`
    * `src/ISConstants.h`
    * `src/data_sets.c`
    * `src/data_sets.h`
    * `src/rtk_defines.h`
12. Open 'IS_SPI_example.atsln'.
13. In Solution Explorer, right click on 'usb_start.c' and 'usb_start.h' and click 'Remove'.
14. In Solution Explorer, right click on 'IS_SPI_example' and click 'Add->Existing Item'.
15. Select the following files then click 'Add'.
    * `IS_SPI_Example.h`
    * `IS_SPI_Example.c`
    * `ISComm.c`
    * `ISComm.h`
    * `ISConstants.h`
    * `data_sets.c`
    * `data_sets.h`
    * `rtk_defines.h`
16. In Solution Explorer, right click on 'IS_SPI_example' and click 'Properties'.
17. Navigate to 'Toolchain -> ARM/GNU C Compiler -> Symbols'.
18. Click 'Add Item' under -D options.
19. Add the following symbols:
    * `SAMD_ZERO`
    * `ARM`
20. Save the properties.
21. Build Solution.

## Known Problems
This project was written for an older version of the ISComm API, and it does not compile against the current SDK sources as they are.  Compiling the ISComm calls in `IS_SPI_Example.c` against the current `ISComm.h` gives these errors:

* too few arguments to function 'is_comm_init'
* too many arguments to function 'is_comm_buffer_parse_messages'
* 'is_comm_callbacks_t' has no member named 'nmea'
* too many arguments to function 'is_comm_write'
* too many arguments to function 'is_comm_get_data'
* the signature of `parse_isb` is incompatible with the ISB data handler type

The code excerpts in this README show the calls as they are written in the project.

## Support

If this doesn't cover everything you need, feel free to reach out to us via <a href="support@inertialsense.com">email</a>, and we will be happy to help.
