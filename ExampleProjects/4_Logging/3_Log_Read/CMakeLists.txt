cmake_minimum_required(VERSION 3.21.0)

project(ISLoggerRead)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/is_example.cmake)

is_add_example(${PROJECT_NAME}
    SOURCES
        ISLoggerReadExample.cpp
)
