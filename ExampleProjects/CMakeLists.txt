CMAKE_MINIMUM_REQUIRED(VERSION 3.21.0)

project(ExampleProjects)

# Examples that have an output test register it with add_test(); run them with ctest from the build directory.
enable_testing()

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
get_filename_component(IS_SDK_DIR "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
include(${IS_SDK_DIR}/include_is_sdk_find_library.cmake)

if(WIN32)
    # yamlcpp needs to know it's a static lib
    add_definitions(-DYAML_CPP_STATIC_DEFINE)
endif()

# Every example built by this single build, in learning order. Paths are relative to this directory.
set(IS_EXAMPLE_DIRS
    1_Protocols/1_Simple_Comms_C
    1_Protocols/2_ISComm
    1_Protocols/3_Ascii
    1_Protocols/4_NMEA_Checksum
    2_Devices/1_Minimal_ISDevice
    2_Devices/2_Simple_Discovery
    3_Extending/1_Custom_Port
    3_Extending/2_Custom_Device
    4_Logging/1_Logger
    4_Logging/2_Log_Write
    4_Logging/3_Log_Read
    5_Firmware/1_Device_FwUpdate
    6_Precision_Positioning/1_RTK_Rover_NTRIP
    # Linux only; the example's own CMakeLists.txt skips itself on other platforms
    7_Embedded/Linux_SPI_RPi5
)

# Directories that contain a CMakeLists.txt but are deliberately not built here. Each entry needs a comment giving the reason.
set(IS_EXAMPLE_DIRS_EXCLUDED)

foreach(example_dir IN LISTS IS_EXAMPLE_DIRS)
    add_subdirectory(${example_dir})
endforeach()

# Tools that are kept buildable with the examples. They live outside this directory.
add_subdirectory(${IS_SDK_DIR}/tools/log_regcmp ${CMAKE_CURRENT_BINARY_DIR}/tools_log_regcmp)

# Completeness guard: an example directory that is neither built above nor excluded with a reason fails the configure,
# so a new example cannot be silently left out of CI.
file(GLOB_RECURSE _is_all_example_lists RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/*/CMakeLists.txt)
foreach(_list_file IN LISTS _is_all_example_lists)
    get_filename_component(_dir ${_list_file} DIRECTORY)
    if(_dir MATCHES "^(build|cmake-build[^/]*|cmake)(/|$)" OR _dir MATCHES "(^|/)(CMakeFiles|_deps)(/|$)")
        continue()
    endif()
    if(NOT _dir IN_LIST IS_EXAMPLE_DIRS AND NOT _dir IN_LIST IS_EXAMPLE_DIRS_EXCLUDED)
        message(FATAL_ERROR "ExampleProjects/${_dir} has a CMakeLists.txt but is not in IS_EXAMPLE_DIRS or IS_EXAMPLE_DIRS_EXCLUDED (ExampleProjects/CMakeLists.txt). Add it to one of them.")
    endif()
endforeach()

# The guard above is itself tested: configure with an unregistered example directory and expect the failure.
# Linux and macOS only, because the test starts a nested cmake configure with the default generator.
if(UNIX)
    find_package(Python3 QUIET COMPONENTS Interpreter)
    if(Python3_Interpreter_FOUND)
        add_test(NAME example.registration_guard
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tests/examples_registration_guard.py --examples-dir ${CMAKE_CURRENT_LIST_DIR})
    endif()
endif()
