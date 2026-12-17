cmake_minimum_required(VERSION 3.21.0)

project(ISNtripRoverExample)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/is_example.cmake)

is_add_example(${PROJECT_NAME}
    SOURCES
        ISNtripRoverExampleV3.cpp
)
