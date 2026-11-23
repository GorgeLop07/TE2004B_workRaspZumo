cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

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

include(pico_sdk_import.cmake)

project(Pico2wAudioDSP_R1 C CXX ASM)

pico_sdk_init()

# Revision 1: adquisicion + Goertzel + FFT. Sin filtros, sin ruido, sin CAN.
add_executable(Pico2wAudioDSP_R1
    src/main.c
    src/audio_input.c
    src/tone_goertzel.c
    src/fft.c
)

pico_set_program_name(Pico2wAudioDSP_R1 "Pico2wAudioDSP_R1")
pico_set_program_version(Pico2wAudioDSP_R1 "R1")

pico_enable_stdio_uart(Pico2wAudioDSP_R1 0)
pico_enable_stdio_usb(Pico2wAudioDSP_R1 1)

target_link_libraries(Pico2wAudioDSP_R1 pico_stdlib hardware_adc hardware_dma)
target_include_directories(Pico2wAudioDSP_R1 PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
target_compile_options(Pico2wAudioDSP_R1 PRIVATE -O2 -Wall -Wextra -Wno-unused-parameter)

pico_add_extra_outputs(Pico2wAudioDSP_R1)
