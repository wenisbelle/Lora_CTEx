cmake_minimum_required(VERSION 3.16)
project(pi3_e32_lora CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Protocol shared with the Pico receiver (../common/release_protocol.h)
set(COMMON_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../common)

# Request/answer logic of the transmitter (heartbeat, timeouts, link state), no I/O
add_library(link_master STATIC link_master.cpp)
target_include_directories(link_master PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${COMMON_DIR})
target_compile_options(link_master PRIVATE -Wall -Wextra -O2)

# The transmitter: sends release left/right to the Pico and shows the link state
add_executable(transmitter_pi3 transmitter_pi3.cpp)
target_link_libraries(transmitter_pi3 PRIVATE link_master)
target_compile_options(transmitter_pi3 PRIVATE -Wall -Wextra -O2)

# Quick check of the Pi <-> E32 wiring: reads the module settings once (mode 3)
add_executable(test_connection test_connection.cpp)
target_compile_options(test_connection PRIVATE -Wall -Wextra -O2)

# Full E32 diagnostic for the Pi (serial setup, wiring, settings, radio link).
# Pi version of ../test_pico.c; run both at the same time for the radio test.
add_executable(test_pi3 test_pi3.cpp)
target_compile_options(test_pi3 PRIVATE -Wall -Wextra -O2)

# Unit test of link_master (runs anywhere, no hardware): ctest or ./test_link_master
option(TRANSMITTER_TESTS "Build the transmitter unit test" ON)
if(TRANSMITTER_TESTS)
    enable_testing()
    add_executable(test_link_master tests/test_link_master.cpp)
    target_link_libraries(test_link_master PRIVATE link_master)
    target_compile_options(test_link_master PRIVATE -Wall -Wextra)
    add_test(NAME link_master COMMAND test_link_master)
endif()
