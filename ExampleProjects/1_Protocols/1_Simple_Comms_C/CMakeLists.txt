cmake_minimum_required(VERSION 3.21.0)

# A C-only project: no C++ compiler is needed to build this example, and a C++ source added to it fails the configure.
project(SimpleCommsC LANGUAGES C)

get_filename_component(IS_SDK_DIR "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)

# Only the SDK's C sources the parser needs are compiled, straight into the executable. The SDK library is not linked,
# because it is C++.
add_executable(${PROJECT_NAME}
    simple_comms.c
    ${IS_SDK_DIR}/src/ISComm.c
    ${IS_SDK_DIR}/src/data_sets.c
)
target_include_directories(${PROJECT_NAME} PRIVATE ${IS_SDK_DIR}/src)

# CMake silently ignores a source whose language is not enabled, so a C++ file added here would be dropped without a
# message. Reject anything that is not a .c file.
get_target_property(_simple_comms_sources ${PROJECT_NAME} SOURCES)
foreach(_source IN LISTS _simple_comms_sources)
    if(NOT _source MATCHES "\\.c$")
        message(FATAL_ERROR "${PROJECT_NAME} is a pure C example: ${_source} is not a .c file")
    endif()
endforeach()

# C99 with no compiler extensions: the lowest standard the SDK's C sources compile under
set_target_properties(${PROJECT_NAME} PROPERTIES
    C_STANDARD 99
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
)
if(NOT MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra)
endif()
if(WIN32)
    target_link_libraries(${PROJECT_NAME} Ws2_32)
endif()
find_library(IS_MATH_LIBRARY m)
if(IS_MATH_LIBRARY)
    target_link_libraries(${PROJECT_NAME} ${IS_MATH_LIBRARY})
endif()

# Tests: replay a recorded IMX-5 stream and compare the decoded output, and check that the target is pure C99.
# Run with ctest from the build directory.
find_package(Python3 QUIET COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME example.simple_comms_c_replay
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/../../tests/run_example.py
            --exe $<TARGET_FILE:${PROJECT_NAME}>
            --expected ${CMAKE_CURRENT_LIST_DIR}/../../tests/expected/simple_comms_c.txt
            -- ${CMAKE_CURRENT_LIST_DIR}/../../tests/data/imx5_ins_stream.bin)
    add_test(NAME example.simple_comms_c_is_pure_c
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/../../tests/check_pure_c.py
            --source-dir ${CMAKE_CURRENT_LIST_DIR})
endif()
