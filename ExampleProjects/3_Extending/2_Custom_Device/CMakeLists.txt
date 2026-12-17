cmake_minimum_required(VERSION 3.21.0)

project(RobotDevice)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/is_example.cmake)

is_add_example(${PROJECT_NAME}
    SOURCES
        main.cpp
        RobotDevice.cpp
    INCLUDES
        ${IS_SDK_DIR}/src/core
)
