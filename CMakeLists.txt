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
    communications/Src/ActuatorDiagnostics.cpp
    communications/Src/Telemetry.cpp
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
        Controller/Src/PanelControl.cpp
        Controller/Src/Actuators.cpp
        Controller/Src/AutoYawControl.cpp
        Controller/Src/AutoPanelControl.cpp
        Controller/Src/ActuatorConfig.cpp
        Controller/Src/PanelDriver.cpp
        Controller/Src/panel_task.cpp
        Controller/Src/WheelDriver.cpp
        Controller/Src/WheelControl.cpp
        Controller/Src/wheel_task.cpp
        Controller/Src/PowerBudget.cpp
        Controller/Src/power_guard.cpp
        Controller/Src/LightProcessor.cpp
        Controller/Src/light_detection.cpp
        Controller/Src/light_adc.cpp
        Core/Src/adc.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc_ex.c
        Controller/Src/Controller.cpp
        Controller/Src/controller_task.cpp
        Controller/Src/comms_task.cpp
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        Controller/Inc
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        CUBESAT_ROLE_CONTROLLER=1
    )
endif()

option(CUBESAT_LIGHT_TOP "Optional top LDR installed" OFF)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE CUBESAT_LIGHT_TOP=$<BOOL:${CUBESAT_LIGHT_TOP}>)

# Keep the application policy here, outside regenerated toolchain files.
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions;-fno-rtti>
)

set(CUBESAT_MOTION_DRIVER_DIR "" CACHE PATH "MotionDriver 6.12 core/driver/eMPL directory")
option(CUBESAT_IMU_DMP "Use the DMP instead of raw FIFO for IMU bring-up" ON)

if(CUBESAT_ROLE STREQUAL "CONTROLLER" AND CUBESAT_MOTION_DRIVER_DIR)
    foreach(file IN ITEMS inv_mpu.c inv_mpu.h inv_mpu_dmp_motion_driver.c
                          inv_mpu_dmp_motion_driver.h dmpKey.h dmpmap.h)
        if(NOT EXISTS "${CUBESAT_MOTION_DRIVER_DIR}/${file}")
            message(FATAL_ERROR "MotionDriver 6.12 file missing: ${CUBESAT_MOTION_DRIVER_DIR}/${file}")
        endif()
    endforeach()

    add_library(cubesat_motion_driver OBJECT
        "${CUBESAT_MOTION_DRIVER_DIR}/inv_mpu.c"
        "${CUBESAT_MOTION_DRIVER_DIR}/inv_mpu_dmp_motion_driver.c"
    )
    target_include_directories(cubesat_motion_driver PRIVATE Controller/Inc/motion_driver_port)
    # Select the MPU-9250's motion core for six-axis operation with the compass disabled.
    target_compile_definitions(cubesat_motion_driver
        PUBLIC EMPL_TARGET_STM32F4
        PRIVATE MPU6500
    )
    target_link_libraries(cubesat_motion_driver PRIVATE stm32cubemx)

    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE "${CUBESAT_MOTION_DRIVER_DIR}")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Controller/Src/imu.cpp Controller/Src/ImuMath.cpp Controller/Src/motion_driver.cpp)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        CUBESAT_IMU_ENABLED
        CUBESAT_IMU_DMP=$<BOOL:${CUBESAT_IMU_DMP}>
    )
    target_link_libraries(${CMAKE_PROJECT_NAME} cubesat_motion_driver)
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
