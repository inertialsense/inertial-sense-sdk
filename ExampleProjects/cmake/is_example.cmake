# is_example.cmake - shared CMake boilerplate for the SDK example projects.
#
# Usage, from an example's CMakeLists.txt (works standalone and when added from ExampleProjects/CMakeLists.txt):
#
#   cmake_minimum_required(VERSION 3.21.0)
#   project(MyExample)
#   include(${CMAKE_CURRENT_LIST_DIR}/<relative path to>/cmake/is_example.cmake)
#   is_add_example(${PROJECT_NAME} SOURCES main.cpp [INCLUDES <dir>...])
#
# Include this file after project(). It sets IS_SDK_DIR, locates or builds the InertialSenseSDK library and adds the
# SDK include paths. is_add_example() then creates the executable with the SDK's language standards and links it
# against the SDK.

include_guard(DIRECTORY)

get_filename_component(IS_SDK_DIR "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
include(${IS_SDK_DIR}/include_is_sdk_find_library.cmake)

include_directories(
    ${IS_SDK_DIR}/src
    ${IS_SDK_DIR}/src/libusb/libusb
)

# is_add_example(<target> SOURCES <file>... [INCLUDES <dir>...])
#   <target>   executable name; it must equal the enclosing project() name, which the SDK link snippet uses
#   SOURCES    the example's source files, relative to the calling directory
#   INCLUDES   additional include directories beyond the SDK defaults
function(is_add_example TARGET_NAME)
    cmake_parse_arguments(IS_EX "" "" "SOURCES;INCLUDES" ${ARGN})
    if(NOT IS_EX_SOURCES)
        message(FATAL_ERROR "is_add_example(${TARGET_NAME}): no SOURCES given")
    endif()
    if(NOT TARGET_NAME STREQUAL PROJECT_NAME)
        message(FATAL_ERROR "is_add_example(${TARGET_NAME}): the target name must equal the project name (${PROJECT_NAME})")
    endif()

    add_executable(${TARGET_NAME} ${IS_EX_SOURCES})
    if(IS_EX_INCLUDES)
        target_include_directories(${TARGET_NAME} PRIVATE ${IS_EX_INCLUDES})
    endif()

    # Build using C17 and C++20 to match the SDK
    set_property(TARGET ${TARGET_NAME} PROPERTY C_STANDARD 17)
    set_property(TARGET ${TARGET_NAME} PROPERTY CXX_STANDARD 20)
    set_property(TARGET ${TARGET_NAME} PROPERTY POSITION_INDEPENDENT_CODE ON)

    # Link IS-SDK libraries to the executable
    include(${IS_SDK_DIR}/include_is_sdk_target_link_libraries.cmake)
endfunction()

# is_add_output_test(<test name> EXE <target> EXPECTED <file> [ARGS <arg>...] [WORKING_DIRECTORY <dir>])
#   Registers a CTest test that runs the example executable and requires its standard output to equal the expected file
#   (see tests/run_example.py). The test is skipped silently when no Python 3 interpreter is available.
function(is_add_output_test TEST_NAME)
    cmake_parse_arguments(IS_TEST "" "EXE;EXPECTED;WORKING_DIRECTORY" "ARGS" ${ARGN})
    find_package(Python3 QUIET COMPONENTS Interpreter)
    if(NOT Python3_Interpreter_FOUND)
        return()
    endif()
    if(NOT IS_TEST_WORKING_DIRECTORY)
        set(IS_TEST_WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR})
    endif()
    add_test(NAME ${TEST_NAME}
        COMMAND ${Python3_EXECUTABLE} ${IS_SDK_DIR}/ExampleProjects/tests/run_example.py
            --exe $<TARGET_FILE:${IS_TEST_EXE}> --expected ${IS_TEST_EXPECTED} -- ${IS_TEST_ARGS}
        WORKING_DIRECTORY ${IS_TEST_WORKING_DIRECTORY})
endfunction()
