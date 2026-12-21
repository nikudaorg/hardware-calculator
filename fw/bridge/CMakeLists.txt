cmake_minimum_required(VERSION 3.13)
set(PICO_BOARD none)
set(PICO_PLATFORM rp2350-arm-s)
include(pico_sdk_import.cmake)
project(bridge C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()
add_executable(bridge main.c calc.c app.c pretty.c graph.c)
target_compile_definitions(bridge PRIVATE
    PICO_FLASH_SIZE_BYTES=16777216
    PICO_RP2350A=0
    PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64
    PICO_STDIO_USB_CONNECT_WAIT_TIMEOUT_MS=0
)
target_link_libraries(bridge pico_stdlib hardware_gpio hardware_i2c hardware_watchdog pico_bootrom pico_unique_id hardware_clocks)
pico_enable_stdio_usb(bridge 1)
pico_enable_stdio_uart(bridge 0)
pico_add_extra_outputs(bridge)
