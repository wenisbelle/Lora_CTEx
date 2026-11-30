# Host (PC) tests: no Pico, no Pi, no radio needed.
#
#   cmake -S tests -B build-tests
#   cmake --build build-tests
#   ctest --test-dir build-tests --output-on-failure
#
# - test_receiver_logic(_alt): the Pico receiver logic (receiver_logic.c)
# - link_master:               the Pi transmitter logic (Transmitter/link_master.cpp)
# - end_to_end:                transmitter_pi3 talking to sim_receiver through a pseudo-terminal
cmake_minimum_required(VERSION 3.16)
project(lora_release_host_tests C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
enable_testing()

set(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

# Pico receiver logic, compiled for the PC
add_executable(test_receiver_logic test_receiver_logic.c ${ROOT}/receiver_logic.c)
target_include_directories(test_receiver_logic PRIVATE ${ROOT} ${ROOT}/common)
target_compile_options(test_receiver_logic PRIVATE -Wall -Wextra -Werror)
add_test(NAME receiver_logic COMMAND test_receiver_logic)

# Same tests with other settings: clockwise = longer pulse, 60 deg step, another calibration
add_executable(test_receiver_logic_alt test_receiver_logic.c ${ROOT}/receiver_logic.c)
target_include_directories(test_receiver_logic_alt PRIVATE ${ROOT} ${ROOT}/common)
target_compile_definitions(test_receiver_logic_alt PRIVATE SERVO_CW_IS_LONGER_PULSE=1 SERVO_STEP_DEG=60
                           SERVO_NEUTRAL_US=1460 SERVO_SPIN_US=250 SERVO_MS_PER_TURN=1840)
target_compile_options(test_receiver_logic_alt PRIVATE -Wall -Wextra -Werror)
add_test(NAME receiver_logic_alt COMMAND test_receiver_logic_alt)

# Simulated receiver: a pseudo-terminal that answers like the Pico + radio link
add_executable(sim_receiver sim_receiver.c ${ROOT}/receiver_logic.c)
target_include_directories(sim_receiver PRIVATE ${ROOT} ${ROOT}/common)
target_compile_options(sim_receiver PRIVATE -Wall -Wextra -Werror)

# The Pi programs, built for the PC (adds the link_master unit test)
add_subdirectory(${ROOT}/Transmitter transmitter)

find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
    add_test(NAME end_to_end
             COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/e2e_test.py
                     --transmitter $<TARGET_FILE:transmitter_pi3>
                     --sim $<TARGET_FILE:sim_receiver>)
    set_tests_properties(end_to_end PROPERTIES TIMEOUT 120)
else()
    message(WARNING "python3 not found: the end_to_end test is skipped")
endif()
