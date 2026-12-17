cmake_minimum_required(VERSION 3.21.0)

project(LogReader_RegCmp)

include(${CMAKE_CURRENT_LIST_DIR}/../../ExampleProjects/cmake/is_example.cmake)

is_add_example(${PROJECT_NAME}
    SOURCES
        LogReader_RegCmp.cpp
)
