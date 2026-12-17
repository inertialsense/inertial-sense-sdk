cmake_minimum_required(VERSION 3.21.0)

project(IS_NMEAProtocolCheckSum)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/is_example.cmake)

is_add_example(${PROJECT_NAME}
    SOURCES
        IS_NMEAProtocolCheckSum.cpp
)

# Checksum-verify a recorded NMEA capture; its last line is cut off mid-sentence, so the expected output holds one mismatch.
is_add_output_test(example.nmea_checksum.Serial38400
    EXE ${PROJECT_NAME}
    EXPECTED ${CMAKE_CURRENT_LIST_DIR}/../../tests/expected/nmea_checksum_Serial38400.txt
    ARGS NMEAReads/Serial38400.txt)
