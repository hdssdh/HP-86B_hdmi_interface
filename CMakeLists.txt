cmake_minimum_required(VERSION 3.13)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(hp86b_hdmi C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# HDMI library: put the folder "pico_hdmi" (contents of github.com/fliperama86/pico_hdmi)
# directly into the project folder, next to this file.
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/pico_hdmi pico_hdmi)

add_executable(hp86b_hdmi hp86b_hdmi.c)

pico_set_program_name(hp86b_hdmi "hp86b_hdmi")
pico_set_program_version(hp86b_hdmi "0.1")

pico_generate_pio_header(hp86b_hdmi ${CMAKE_CURRENT_LIST_DIR}/hp86b_capture.pio)

# USB output on, UART off
pico_enable_stdio_uart(hp86b_hdmi 0)
pico_enable_stdio_usb(hp86b_hdmi 1)

target_link_libraries(hp86b_hdmi
        pico_stdlib
        pico_multicore
        hardware_pio
        hardware_dma
        hardware_clocks
        pico_hdmi)

target_include_directories(hp86b_hdmi PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(hp86b_hdmi)
