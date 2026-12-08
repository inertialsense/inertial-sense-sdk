/**
 * @file test_serialPortBaudRate.cpp
 * @brief Unit tests for the serial layer's baud-rate policy and its classification of port-open failures.
 *
 * These exercise the pure, hardware-independent decision logic in serialPortPlatform.c:
 *  - serialPortBaudRateSupported(): is a rate accepted at all (0 < rate <= 10 Mbaud)?
 *  - serialPortStandardBaudRate(): does a rate have a standard termios Bxxx constant, or must it use
 *    the platform custom-rate path (return 0)?
 *  - serialPortOpenErrorIsTransient(): is a failed open() the transient state of a device node that is still
 *    being set up, or an error to report?
 *
 * The actual USB DFU/serial transfer requires hardware and is covered by bench validation. These functions are
 * POSIX-only (they live in the non-Windows branch of serialPortPlatform.c), so the suite is compiled only off-Windows.
 *
 * @author Hephaestus Claudius-Maximus on 2026-07-07
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <gtest/gtest.h>

#include <cerrno>

#if !defined(_WIN32)

extern "C" {
#include "serialPortPlatform.h"
}

// --- serialPortBaudRateSupported(): accept any positive rate up to SERIAL_PORT_BAUDRATE_MAX ---

TEST(SerialPortBaudRate, Supported_AcceptsInRange) {
    EXPECT_EQ(1, serialPortBaudRateSupported(9600));
    EXPECT_EQ(1, serialPortBaudRateSupported(921600));
    EXPECT_EQ(1, serialPortBaudRateSupported(4000000));      // the SN-8239 bug rate
    EXPECT_EQ(1, serialPortBaudRateSupported(5000000));      // arbitrary custom
    EXPECT_EQ(1, serialPortBaudRateSupported(SERIAL_PORT_BAUDRATE_MAX)); // 10 Mbaud ceiling
}

TEST(SerialPortBaudRate, Supported_RejectsOutOfRange) {
    EXPECT_EQ(0, serialPortBaudRateSupported(0));
    EXPECT_EQ(0, serialPortBaudRateSupported(-1));
    EXPECT_EQ(0, serialPortBaudRateSupported(SERIAL_PORT_BAUDRATE_MAX + 1)); // above 10 Mbaud
}

// --- serialPortStandardBaudRate(): non-zero Bxxx for standard rates, 0 for custom-path rates ---

TEST(SerialPortBaudRate, Standard_KnownRatesMapToConstant) {
    EXPECT_NE(0, serialPortStandardBaudRate(9600));
    EXPECT_NE(0, serialPortStandardBaudRate(921600));
    EXPECT_NE(0, serialPortStandardBaudRate(1000000));       // previously missing from the switch
    EXPECT_NE(0, serialPortStandardBaudRate(3000000));
    EXPECT_NE(0, serialPortStandardBaudRate(4000000));       // the SN-8239 fix: now has B4000000
}

TEST(SerialPortBaudRate, Standard_CustomAndInvalidRatesReturnZero) {
    // 1220000 / 1440000 are advertised BAUDRATE_* values but have NO standard Linux Bxxx constant,
    // so they must route through the custom (BOTHER) path -> 0 here (0 != "unsupported").
    EXPECT_EQ(0, serialPortStandardBaudRate(1220000));
    EXPECT_EQ(0, serialPortStandardBaudRate(1440000));
    EXPECT_EQ(0, serialPortStandardBaudRate(5000000));       // arbitrary custom rate
    EXPECT_EQ(0, serialPortStandardBaudRate(1234));          // non-standard nonsense
    EXPECT_EQ(0, serialPortStandardBaudRate(0));
}

// A custom rate that has no standard constant must still be reported as supported (it will use the
// termios2/BOTHER path) - this is the pairing that the SN-8239 custom-rate feature relies on.
TEST(SerialPortBaudRate, CustomRate_SupportedButNotStandard) {
    EXPECT_EQ(1, serialPortBaudRateSupported(1440000));
    EXPECT_EQ(0, serialPortStandardBaudRate(1440000));
    EXPECT_EQ(1, serialPortBaudRateSupported(6000000));
    EXPECT_EQ(0, serialPortStandardBaudRate(6000000));
}

// --- serialPortOpenErrorIsTransient(): a device node that udev is still setting up is not an error ---

/** Right after a device enumerates, the node refuses an ordinary user until udev applies its group and mode, so
 *  EACCES on a node whose status changed within the window is the transient case and is not logged as an error. */
TEST(SerialPortOpenError, PermissionDeniedOnANodeBeingSetUpIsTransient) {
    EXPECT_EQ(1, serialPortOpenErrorIsTransient(EACCES, 0));
    EXPECT_EQ(1, serialPortOpenErrorIsTransient(EACCES, 1));
    EXPECT_EQ(1, serialPortOpenErrorIsTransient(EACCES, SERIAL_PORT_NODE_SETUP_WINDOW_S));
}

/** A node whose permissions have been settled for longer than the window refuses the user for good (for example a
 *  user who is not in the group that owns the port), and that must still be reported as an error. */
TEST(SerialPortOpenError, PermissionDeniedOnASettledNodeIsAnError) {
    EXPECT_EQ(0, serialPortOpenErrorIsTransient(EACCES, SERIAL_PORT_NODE_SETUP_WINDOW_S + 1));
    EXPECT_EQ(0, serialPortOpenErrorIsTransient(EACCES, 3600));
}

/** If the node's status cannot be read, nothing shows that it is being set up, so the failure is reported. */
TEST(SerialPortOpenError, PermissionDeniedWithAnUnknownNodeAgeIsAnError) {
    EXPECT_EQ(0, serialPortOpenErrorIsTransient(EACCES, -1));
}

/** Only EACCES is explained by udev setting up the node; any other failure is reported however recent the node is. */
TEST(SerialPortOpenError, OtherErrorsAreAlwaysErrors) {
    EXPECT_EQ(0, serialPortOpenErrorIsTransient(ENOENT, 0));
    EXPECT_EQ(0, serialPortOpenErrorIsTransient(EBUSY, 0));
    EXPECT_EQ(0, serialPortOpenErrorIsTransient(EIO, 0));
}

#endif // !_WIN32
