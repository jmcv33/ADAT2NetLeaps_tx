# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.1.0)
set(toolchainVersion 13_3_Rel1)
set(picotoolVersion 2.1.0)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(adat_rx_2_eth_raw C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_executable(adat_rx_2_eth_raw adat_rx_2_eth_raw.c w5500.c)

pico_set_program_name(adat_rx_2_eth_raw "adat_rx_2_eth_raw")
pico_set_program_version(adat_rx_2_eth_raw "1.0")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(adat_rx_2_eth_raw 0)
pico_enable_stdio_usb(adat_rx_2_eth_raw 0)

pico_generate_pio_header(adat_rx_2_eth_raw ${CMAKE_CURRENT_LIST_DIR}/adat_rx_pio0_sm0.pio)

# Add the standard library to the build
target_link_libraries(adat_rx_2_eth_raw
        pico_stdlib
        hardware_pio
        hardware_dma
        hardware_spi
        pico_multicore
        hardware_flash
        hardware_pwm
        )

# Add the standard include files to the build
target_include_directories(adat_rx_2_eth_raw PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(adat_rx_2_eth_raw)

