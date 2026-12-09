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
set(CMAKE_PROJECT_NAME NuistDynamics)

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
    User/app_control.c
    User/app_fault.c
    User/app_ui.c
    User/app_storage.c
    User/driver_flash.c
    User/app_config.c
    User/app_balance.c
    User/app_observer.c
    User/app_moving_bias.c
    User/app_identify.c
    User/pid.c
    User/app_task.c
    User/app_debug.c
    User/app_capture.c
    User/app_foc_test.c
    User/driver_uart.c
    User/hal_callbacks.c
    User/driver_tft.c
    User/driver_key.c
    User/driver_beep.c
    User/driver_imu.c
    User/driver_motor.c
    User/driver_servo.c
    User/driver_comm.c
    User/comm_policy.c
)

option(REAR_UART "Use USART3 for the rear wheel and CAN for the flywheel" OFF)
if(REAR_UART)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/rear_serial.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE REAR_UART=1 REAR_UART_HOST=1)
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    User
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
# Debug CSV exports physical floating-point measurements with newlib-nano.
if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)
    add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
                ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
        COMMENT "Generating firmware HEX")
endif()
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
