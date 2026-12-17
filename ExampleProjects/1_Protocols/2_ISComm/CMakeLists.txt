cmake_minimum_required(VERSION 3.21.0)

project(ISCommExample)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/is_example.cmake)

# serialPort.c is compiled here explicitly because platform-specific files may not be present in every prebuilt SDK library configuration.
is_add_example(${PROJECT_NAME}
    SOURCES
        ISCommExample.cpp
        ${IS_SDK_DIR}/src/serialPort.c
)
