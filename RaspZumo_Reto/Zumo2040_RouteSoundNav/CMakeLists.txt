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
set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(ZumoRouteFollower C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# FreeRTOS SMP kernel (same kernel as the TE2004B lab template, vendored in ../common)
set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/../common/FreeRTOS-Kernel)
set(FREERTOS_PORT GCC_RP2040 CACHE STRING "")
set(FREERTOS_HEAP 4 CACHE STRING "")
include(${FREERTOS_KERNEL_PATH}/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake)
add_library(freertos_config INTERFACE)
target_include_directories(freertos_config INTERFACE ${CMAKE_CURRENT_LIST_DIR}/config)

# Initialize the official Pololu repository as a submodule at
# ./zumo-2040-robot, or point this cache variable at an existing checkout.
set(ZUMO_ROBOT_LIBRARY_DIR
    "${CMAKE_CURRENT_LIST_DIR}/zumo-2040-robot/c/pololu_zumo_2040_robot"
    CACHE PATH "Path to the Pololu Zumo 2040 C library")
if (NOT EXISTS "${ZUMO_ROBOT_LIBRARY_DIR}/CMakeLists.txt")
    message(FATAL_ERROR
        "Pololu Zumo 2040 C library not found at '${ZUMO_ROBOT_LIBRARY_DIR}'. "
        "Initialize the zumo-2040-robot submodule or set ZUMO_ROBOT_LIBRARY_DIR.")
endif()
add_subdirectory("${ZUMO_ROBOT_LIBRARY_DIR}" pololu_zumo_2040_robot)

# Add executable. Default name is the project name, version 0.1

add_executable(ZumoRouteFollower route_follower.c can_task.c monitor.c survey.c beep.c lap.c sound_mode.c console.c drive.c sampler.c perf.c
        path.c graylevel.c gradient.c soundnav.c odometry.c pose_est.c goto.c graymap.c flightlog.c localize.c locate_task.c gyro.c spinscan.c mcp2515.c encoders.c)
pico_generate_pio_header(ZumoRouteFollower
        ${CMAKE_CURRENT_LIST_DIR}/quadrature_encoder.pio)

pico_set_program_name(ZumoRouteFollower "ZumoRouteFollower")
pico_set_program_version(ZumoRouteFollower "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(ZumoRouteFollower 0)
pico_enable_stdio_usb(ZumoRouteFollower 1)

# Add the standard library to the build
target_link_libraries(ZumoRouteFollower
        pico_stdlib)
target_link_libraries(ZumoRouteFollower
        hardware_gpio
        hardware_pio
        hardware_spi
        hardware_pwm
        hardware_i2c
        pico_multicore
        pololu_zumo_2040_robot
        FreeRTOS-Kernel
        FreeRTOS-Kernel-Heap4)

# Add the standard include files to the build
target_include_directories(ZumoRouteFollower PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/config
        ${CMAKE_CURRENT_LIST_DIR}/../common/can_protocol
)

pico_add_extra_outputs(ZumoRouteFollower)

