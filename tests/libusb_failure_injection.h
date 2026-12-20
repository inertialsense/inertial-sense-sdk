/**
 * @file libusb_failure_injection.h
 * @brief Test helper that makes the DFU code's libusb calls fail on demand, and counts how often they are made.
 *
 * The DFU bootloader and DFU firmware updater reach libusb_init() and libusb_get_device_list() through libusbApi() (src/ISLibusbApi.h).
 * ScopedLibusbFailure replaces both for its lifetime and restores libusb itself afterwards, so a test can reproduce a host with no USB bus
 * (init fails) or a failing enumeration (an error code instead of a count) on a machine that has working USB.
 *
 * @author Hephaestus on 2026-12-17
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#ifndef IS_TEST_LIBUSB_FAILURE_INJECTION_H
#define IS_TEST_LIBUSB_FAILURE_INJECTION_H

#include <atomic>

#include "ISLibusbApi.h"

namespace libusb_injection {

/** What the injected libusb calls return, and how often they were called. */
struct State {
    std::atomic<int> initResult{LIBUSB_ERROR_OTHER};       //!< returned by the injected libusb_init()
    std::atomic<ssize_t> listResult{LIBUSB_ERROR_NO_MEM};  //!< returned by the injected libusb_get_device_list()
    std::atomic<int> initCalls{0};                         //!< number of times the injected libusb_init() was called
    std::atomic<int> listCalls{0};                         //!< number of times the injected libusb_get_device_list() was called
};

/**
 * Gives the state shared by the injected calls.
 *
 * @return the process-wide injection state
 */
inline State& state() {
    static State s;
    return s;
}

/**
 * Stands in for libusb_init().
 *
 * @param ctx unused
 * @return the configured initResult
 */
inline int LIBUSB_CALL injectedInit(libusb_context** ctx) {
    (void)ctx;
    state().initCalls++;
    return state().initResult;
}

/**
 * Stands in for libusb_get_device_list(), and never writes the list.
 *
 * @param ctx unused
 * @param list unused
 * @return the configured listResult
 */
inline ssize_t LIBUSB_CALL injectedGetDeviceList(libusb_context* ctx, libusb_device*** list) {
    (void)ctx;
    (void)list;
    state().listCalls++;
    return state().listResult;
}

}  // namespace libusb_injection

/** Replaces libusb_init() and libusb_get_device_list() with calls that return the given codes, until it goes out of scope. */
class ScopedLibusbFailure {
   public:
    /**
     * Installs the injected calls and resets the call counters.
     *
     * @param initResult what libusb_init() returns: LIBUSB_SUCCESS or a negative libusb error code
     * @param listResult what libusb_get_device_list() returns: a device count or a negative libusb error code
     */
    ScopedLibusbFailure(int initResult, ssize_t listResult) : saved_(libusbApi()) {
        libusb_injection::state().initResult = initResult;
        libusb_injection::state().listResult = listResult;
        libusb_injection::state().initCalls = 0;
        libusb_injection::state().listCalls = 0;
        libusbApi().init = &libusb_injection::injectedInit;
        libusbApi().getDeviceList = &libusb_injection::injectedGetDeviceList;
    }

    ScopedLibusbFailure(const ScopedLibusbFailure&) = delete;
    ScopedLibusbFailure& operator=(const ScopedLibusbFailure&) = delete;

    /** Restores the libusb calls that were in place before. */
    ~ScopedLibusbFailure() { libusbApi() = saved_; }

    /**
     * Changes what the injected libusb_init() returns from now on.
     *
     * @param initResult LIBUSB_SUCCESS or a negative libusb error code
     */
    void setInitResult(int initResult) { libusb_injection::state().initResult = initResult; }

    /**
     * Counts the calls the code under test made to libusb_init().
     *
     * @return how many times the injected libusb_init() was called since construction
     */
    int initCalls() const { return libusb_injection::state().initCalls; }

    /**
     * Counts the calls the code under test made to libusb_get_device_list().
     *
     * @return how many times the injected libusb_get_device_list() was called since construction
     */
    int listCalls() const { return libusb_injection::state().listCalls; }

   private:
    LibusbApi saved_;  //!< the entries to put back
};

#endif  // IS_TEST_LIBUSB_FAILURE_INJECTION_H
