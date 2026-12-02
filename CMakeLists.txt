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

# Application code uses ISO C++23; generated sources remain C11.
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME cubesat-rtos)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME} LANGUAGES C CXX ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Build role selection: CONTROLLER (CubeSat) or GROUND_STATION
set(CUBESAT_ROLE "CONTROLLER" CACHE STRING "Build role: CONTROLLER or GROUND_STATION")
set_property(CACHE CUBESAT_ROLE PROPERTY STRINGS CONTROLLER GROUND_STATION)

if(NOT CUBESAT_ROLE STREQUAL "CONTROLLER" AND NOT CUBESAT_ROLE STREQUAL "GROUND_STATION")
    message(FATAL_ERROR "Invalid CUBESAT_ROLE='${CUBESAT_ROLE}'. Expected CONTROLLER or GROUND_STATION.")
endif()
message(STATUS "CubeSat build role: ${CUBESAT_ROLE}")

# Add sources and include paths
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    communications/Src/CubeSatLink.cpp
    communications/Src/CubeSatLink_uart.cpp
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    communications/Inc
)

if(CUBESAT_ROLE STREQUAL "GROUND_STATION")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        GroundStation/Src/ground_station.cpp
        GroundStation/Src/gs_comms_task.cpp
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        GroundStation/Inc
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        CUBESAT_ROLE_GROUND_STATION=1
    )
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Controller/Src/controller.cpp
        Controller/Src/comms_task.cpp
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        Controller/Inc
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        CUBESAT_ROLE_CONTROLLER=1
    )
endif()

# Keep the application policy here, outside regenerated toolchain files.
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions;-fno-rtti>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
