cmake_minimum_required(VERSION 3.22)

option(PICO_HOST_TESTS_ONLY "Build native host unit tests without Pico cross-compilation" OFF)
option(PICO_ENABLE_SANITIZERS "Enable ASan + UBSan on host unit tests" ON)

set(BALANCE_STRICT_CXX_FLAGS
    -Wall
    -Wextra
    -Wpedantic
    -Wconversion
    -Wsign-conversion
    -Wshadow
    -Wfloat-equal
    -Wdouble-promotion
    -Wcast-align
    -Wnon-virtual-dtor
    -Werror
    -fno-exceptions
    -fno-rtti
)

if(PICO_HOST_TESTS_ONLY)
    project(balance_pico_host_tests CXX)
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

    add_library(balance_core STATIC src/balance_core.cpp)
    target_include_directories(balance_core PUBLIC include)
    target_compile_options(balance_core PRIVATE ${BALANCE_STRICT_CXX_FLAGS})

    enable_testing()
    add_executable(test_balance_core tests/test_balance_core.cpp)
    target_link_libraries(test_balance_core PRIVATE balance_core)
    target_compile_definitions(test_balance_core PRIVATE
        WIRE_VECTORS_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../protocol/wire_vectors.txt"
    )
    target_compile_options(test_balance_core PRIVATE ${BALANCE_STRICT_CXX_FLAGS})

    if(PICO_ENABLE_SANITIZERS)
        target_compile_options(balance_core PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer -g)
        target_compile_options(test_balance_core PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer -g)
        target_link_options(test_balance_core PRIVATE -fsanitize=address,undefined)
    endif()

    add_test(NAME test_balance_core COMMAND test_balance_core)
    return()
endif()

set(PICO_BOARD pico_w CACHE STRING "Board type")
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(balance_pico C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

pico_sdk_init()

add_executable(balance_pico
    src/main.cpp
    src/balance_core.cpp
)
target_include_directories(balance_pico PRIVATE include)

# Apply strict warnings only to our sources (not third-party pico-sdk headers/sources)
set_source_files_properties(
    src/main.cpp
    src/balance_core.cpp
    PROPERTIES COMPILE_OPTIONS "${BALANCE_STRICT_CXX_FLAGS}"
)

target_link_libraries(balance_pico
    pico_stdlib
    # NEXT ROUND (1.i): Uncomment hardware_i2c when wiring external MPU-6050 on GP4/GP5
    # hardware_i2c
    hardware_pwm
    hardware_watchdog
)

# Route printf/getchar over native USB CDC serial to the Pixel 4.
# Cap USB stdout stall wait to 2 ms (default is 500 ms!) so a slow host never freezes the 100 Hz PID loop.
target_compile_definitions(balance_pico PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=2000)
pico_enable_stdio_usb(balance_pico 1)
pico_enable_stdio_uart(balance_pico 0)

pico_add_extra_outputs(balance_pico)
