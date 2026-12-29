cmake_minimum_required(VERSION 3.22)

option(PICO_HOST_TESTS_ONLY "Build native host unit tests without Pico cross-compilation" OFF)

if(PICO_HOST_TESTS_ONLY)
    project(balance_pico_host_tests CXX)
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)

    add_library(balance_core STATIC src/balance_core.cpp)
    target_include_directories(balance_core PUBLIC include)
    target_compile_options(balance_core PRIVATE -Wall -Wextra -Werror)

    enable_testing()
    add_executable(test_balance_core tests/test_balance_core.cpp)
    target_link_libraries(test_balance_core PRIVATE balance_core)
    add_test(NAME test_balance_core COMMAND test_balance_core)
    return()
endif()

set(PICO_BOARD pico_w CACHE STRING "Board type")
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(balance_pico C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)

pico_sdk_init()

add_executable(balance_pico
    src/main.cpp
    src/balance_core.cpp
)
target_include_directories(balance_pico PRIVATE include)

target_link_libraries(balance_pico
    pico_stdlib
    hardware_i2c
    hardware_pwm
)

# Route printf/getchar over native USB CDC serial to the Pixel 4
pico_enable_stdio_usb(balance_pico 1)
pico_enable_stdio_uart(balance_pico 0)

pico_add_extra_outputs(balance_pico)
