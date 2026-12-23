cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME XDr-S)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Keep qualification builds separate from distributable images.
option(XDR_PRODUCTION "Reject bench features in production firmware" OFF)
if(XDR_PRODUCTION)
    add_compile_options("$<$<COMPILE_LANGUAGE:C>:-include${CMAKE_CURRENT_SOURCE_DIR}/cmake/production_guard.h>")
endif()

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/STM32G474xx_FLASH.ld")

set(XDR_CURRENT_OSR "16" CACHE STRING "Dual ADC oversampling (1, 8, 16)")
add_compile_definitions(XDR_CURRENT_OSR=${XDR_CURRENT_OSR})

add_compile_definitions(XDR_PSIF_LIVE=1 XDR_PSIF_MID_SPEED=1)
option(XDR_PSIF_BENCH "Enable explicit USB Psif bench diagnostic" OFF)
if(XDR_PSIF_BENCH)
    add_compile_definitions(XDR_PSIF_BENCH=1)
endif()

option(XDR_RS_BENCH "USB-only DC resistance staircase with SWD readout" OFF)
if(XDR_RS_BENCH)
    add_compile_definitions(XDR_RS_BENCH=1)
endif()

option(XDR_ENC_TRACE "Capture encoder calibration fit samples in RAM for SWD" OFF)
if(XDR_ENC_TRACE)
    add_compile_definitions(XDR_ENC_TRACE=1)
endif()

option(XDR_COMP_TRIAL "Compare compensation profiles in IQ step builds" OFF)
option(XDR_IQ_STEP "Enable debugger-only 20 kHz current step capture" OFF)
option(XDR_STEP_FF "Small current feedforward A/B/C in step captures only" OFF)
if(XDR_STEP_FF)
    if(NOT XDR_IQ_STEP OR XDR_COMP_TRIAL)
        message(FATAL_ERROR "XDR_STEP_FF needs IQ step without legacy compensation trials")
    endif()
    add_compile_definitions(XDR_STEP_FF=1)
endif()
if(XDR_IQ_STEP)
    if(XDR_PSIF_BENCH)
        message(FATAL_ERROR "Select only one motor bench test")
    endif()
    add_compile_definitions(XDR_IQ_STEP=1)
    if(XDR_COMP_TRIAL)
        add_compile_definitions(XDR_COMP_TRIAL=1)
    endif()
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
# Keep application debug stepping at -Og within the 112 KiB application region.
target_compile_options(STM32_Drivers PRIVATE "$<$<CONFIG:Debug>:-Os>")

add_subdirectory(BSP)
add_subdirectory(MOTOR_DRIVE)
if(XDR_IQ_STEP)
    target_compile_options(app PRIVATE -g2)
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -g2)
endif()

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE

)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    BSP
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    motor_services
    app

    # Add user defined libraries
)
