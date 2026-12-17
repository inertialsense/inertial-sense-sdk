cmake_minimum_required(VERSION 3.21.0)

project(SPIExample_RPi5)

# This example targets Linux only (Raspberry Pi 5 or any Linux SPI host).
# SPI support in the InertialSense SDK is implemented for Linux via sysfs/ioctl.
if(NOT UNIX OR APPLE)
    message(STATUS "SPIExample_RPi5: skipping (Linux only).")
    return()
endif()

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/is_example.cmake)

# spiPort.c contains the Linux sysfs/ioctl SPI port implementation; it is compiled here explicitly because platform-specific files may not be present in every prebuilt SDK library configuration.
is_add_example(${PROJECT_NAME}
    SOURCES
        SPIExample_RPi5.cpp
        ${IS_SDK_DIR}/src/core/spiPort.c
    INCLUDES
        ${IS_SDK_DIR}/src/core
)
