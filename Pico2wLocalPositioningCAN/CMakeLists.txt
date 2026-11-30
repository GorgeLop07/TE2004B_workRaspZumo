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
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2_w CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(Pico2wLocalPositioningCAN C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

# Tone detector: the DSP core is shared with Pico2wAudioDSP (single source of truth).
set(AUDIO_DSP_DIR ${CMAKE_CURRENT_LIST_DIR}/../Pico2wAudioDSP)
add_executable(Pico2wLocalPositioningCAN main.c mcp2515.c audio_cmd.c audio_input.c
        ${AUDIO_DSP_DIR}/dsp/dsp_runtime.c)

pico_set_program_name(Pico2wLocalPositioningCAN "Pico2wLocalPositioningCAN")
pico_set_program_version(Pico2wLocalPositioningCAN "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(Pico2wLocalPositioningCAN 0)
pico_enable_stdio_usb(Pico2wLocalPositioningCAN 1)

# Add the standard library to the build
target_link_libraries(Pico2wLocalPositioningCAN
        pico_stdlib
        hardware_spi
        hardware_adc
        hardware_dma
        pico_cyw43_arch_lwip_poll)

# Add the standard include files to the build
target_include_directories(Pico2wLocalPositioningCAN PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${AUDIO_DSP_DIR}/dsp
)

pico_add_extra_outputs(Pico2wLocalPositioningCAN)
