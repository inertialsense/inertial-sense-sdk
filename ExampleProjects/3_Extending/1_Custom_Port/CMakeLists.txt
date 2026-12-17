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
