CMAKE_MINIMUM_REQUIRED(VERSION 3.21.0)

project(ExampleProjects)

if (MSVC)
    # Use modern standards with MSVC, scoped per language
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)

    set(CMAKE_C_STANDARD 11)
    set(CMAKE_C_STANDARD_REQUIRED ON)
    set(CMAKE_C_EXTENSIONS OFF)
endif()

# Add InertialSenseSDK static library subdirectory
set(IS_SDK_DIR "${CMAKE_CURRENT_LIST_DIR}/..")
include(${IS_SDK_DIR}/include_is_sdk_find_library.cmake)

if(WIN32)
    # yamlcpp needs to know it's a static lib
    add_definitions(-DYAML_CPP_STATIC_DEFINE)
endif()

# Add all the other sub projects
add_subdirectory(1_Protocols/1_ISComm)
add_subdirectory(1_Protocols/2_Ascii)
add_subdirectory(1_Protocols/3_NMEA_Checksum)
add_subdirectory(2_Devices/1_Minimal_ISDevice)
add_subdirectory(2_Devices/2_Simple_Discovery)
add_subdirectory(3_Extending/1_Custom_Port)
add_subdirectory(3_Extending/2_Custom_Device)
add_subdirectory(4_Logging/1_Logger)
add_subdirectory(4_Logging/2_Log_Write)
add_subdirectory(4_Logging/3_Log_Read)
add_subdirectory(5_Firmware/1_Device_FwUpdate)
add_subdirectory(6_Precision_Positioning/1_RTK_Rover_NTRIP)
add_subdirectory(${IS_SDK_DIR}/tools/log_regcmp ${CMAKE_CURRENT_BINARY_DIR}/tools_log_regcmp)

# SPI example targets Linux only (Raspberry Pi 5 or any Linux SPI host)
if(UNIX AND NOT APPLE)
    add_subdirectory(7_Embedded/Linux_SPI_RPi5)
endif()
