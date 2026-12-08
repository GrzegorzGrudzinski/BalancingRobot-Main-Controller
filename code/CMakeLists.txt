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
set(CMAKE_PROJECT_NAME BalancingRobot-Main-Controller)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
    
)

# Application sources (everything under Core/Src/App): our code, compiled with extra warnings
set(APP_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/core/config/robot_params.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/core/estimation/wheel_odometry.c"

    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/core/supervisor/robot_core.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/core/supervisor/robot_sm.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/core/supervisor/targets.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/core/supervisor/robot_cmd.c"

    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/core/diag/diag_counters.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/core/telemetry/telemetry_pack.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/core/protocol/motor_frames.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/core/protocol/pc_command.c"
    
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/platform/comm/dualFOC_communication.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/platform/comm/pc_telemetry.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/platform/diag_dwt.c"
    
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/platform/IO/mpu6050.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/platform/IO/imu_handler.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/platform/IO/button.c"
    
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/robot_app.c"
    
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/control/pid.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/control/cascade_pid.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/control/pid_wrapper.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/control/control.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/App/control/controllers_config.c"
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${APP_SOURCES}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/App"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/App/control"
    
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/App/core/config"  
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/App/core/estimation"  
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/App/core/diag"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/App/core/protocol"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/App/core/telemetry"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/App/core/supervisor"
    
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/App/platform"  
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/App/platform/comm"  
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/App/platform/IO"  
)

# Warnings only for app code, not for the CubeMX/HAL sources
set_source_files_properties(${APP_SOURCES} PROPERTIES COMPILE_OPTIONS 
    "-Wextra;-Wdouble-promotion"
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

    # Add user defined libraries
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    "-u_printf_float"
)