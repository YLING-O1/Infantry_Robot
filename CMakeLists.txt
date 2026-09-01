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
set(CMAKE_PROJECT_NAME Infantry_Robot)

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

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
        HLY/Src/alg_chassis_following.c
        HLY/Src/alg_clear_malfunction.c
        HLY/Src/alg_filter.c
        HLY/Src/alg_finite_state_machine.c
        HLY/Src/alg_gimbal_compensation.c
        HLY/Src/alg_gimbal_stabilization.c
        HLY/Src/alg_gimbal_with_IMU.c
        HLY/Src/alg_heat_control.c
        HLY/Src/alg_heat_control_no_referee_system.c
        HLY/Src/alg_launching_mechanism.c
        HLY/Src/alg_omni_wheel_chassis.c
        HLY/Src/alg_PID.c
        HLY/Src/alg_power_management.c
        HLY/Src/alg_queue.c
        HLY/Src/alg_rotation_matrix.c
        HLY/Src/alg_slope_constrained_planner.c
        HLY/Src/alg_spin_top.c
        HLY/Src/alg_timer.c
        HLY/Src/alg_torque_compensation.c
        HLY/Src/app_control_logic.c
        HLY/Src/app_keyboard_control.c
        HLY/Src/drv_can.c
        HLY/Src/drv_math.c
        HLY/Src/drv_wdg.c
        HLY/Src/dvc_DJI_GM6020.c
        HLY/Src/dvc_DJI_M2006.c
        HLY/Src/dvc_DJI_M3508.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
        HLY/Inc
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
