cmake_minimum_required(VERSION 3.13)

# Pull in Raspberry Pi Pico SDK (expect PICO_SDK_PATH in env or parent dir)
if(DEFINED ENV{PICO_SDK_PATH})
    include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
else()
    include(pico_sdk_import.cmake OPTIONAL)
endif()

project(openferret_l1_fw C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(openferret_l1_fw
    src/main.c
    src/interlock.c
)

target_include_directories(openferret_l1_fw PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
target_compile_options(openferret_l1_fw PRIVATE -Wall -Wextra -Werror)

# Enable USB CDC serial output and disable UART0 to preserve GP0/GP1 for VL53L8CX I2C0
pico_enable_stdio_usb(openferret_l1_fw 1)
pico_enable_stdio_uart(openferret_l1_fw 0)

target_link_libraries(openferret_l1_fw
    pico_stdlib
    pico_multicore
    hardware_spi
    hardware_i2c
    hardware_pwm
    hardware_adc
    hardware_pio
    hardware_watchdog
)

pico_add_extra_outputs(openferret_l1_fw)
