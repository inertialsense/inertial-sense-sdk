cmake_minimum_required(VERSION 3.21.0)

project(CustomVirtual)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/is_example.cmake)

is_add_example(${PROJECT_NAME}
    SOURCES
        main.cpp
        CustomVirtualPortFactory.cpp
        custom_virtual_port.cpp
    INCLUDES
        ${IS_SDK_DIR}/src/core
)

# Loopback one virtual port. The program writes inertial_sense.log to its working directory, so run in the build directory.
is_add_output_test(example.custom_port_loopback.TEST0
    EXE ${PROJECT_NAME}
    EXPECTED ${CMAKE_CURRENT_LIST_DIR}/../../tests/expected/custom_port_TEST0.txt
    ARGS TEST0
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
