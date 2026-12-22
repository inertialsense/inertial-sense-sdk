/**
 * @file ISLibusbApi.h
 * @brief The libusb calls the DFU discovery code makes, behind replaceable function pointers so a unit test can make them fail.
 *
 * libusb cannot be made to fail on demand on a machine that has USB, and the failures that matter here (libusb_init() failing on a host
 * with no USB bus, libusb_get_device_list() returning an error code) are exactly the ones a developer machine never produces. The DFU
 * bootloader and the DFU firmware updater therefore reach those two calls through libusbApi(), whose entries default to libusb itself,
 * and a test replaces them for its duration.
 *
 * @author Hephaestus on 2026-12-17
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#ifndef IS_LIBUSB_API_H
#define IS_LIBUSB_API_H

#include "libusb.h"

/** The libusb entry points used by DFU device discovery. Production code never changes them. */
struct LibusbApi {
    decltype(&libusb_init) init = &libusb_init;                                 //!< initialises a libusb context, returning 0 on success or a negative libusb error code
    decltype(&libusb_get_device_list) getDeviceList = &libusb_get_device_list;  //!< lists the USB devices, returning the count or a negative libusb error code
};

/**
 * Gives the process-wide libusb entry points.
 *
 * A test that replaces an entry must restore it before it ends and must do so while no discovery thread is running, because the
 * entries are read without synchronisation.
 *
 * @return the shared LibusbApi
 */
inline LibusbApi& libusbApi() {
    static LibusbApi api;
    return api;
}

#endif  // IS_LIBUSB_API_H
