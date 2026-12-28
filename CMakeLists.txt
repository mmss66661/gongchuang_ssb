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
if(ROBOT_BOARD STREQUAL "F103ZET6")
    set(CMAKE_PROJECT_NAME gongchuang_F103ZET6)
else()
    set(CMAKE_PROJECT_NAME gongchuang)
endif()

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})
message("Target board: " ${ROBOT_BOARD})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${BOARD_LINKER_SCRIPT}")

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/servo.c
    Core/Src/zdt_stepper.c
    Core/Src/chassis.c
    Core/Src/kinematics.c
    Core/Src/hwt101.c
    Core/Src/protocol.c
    Core/Src/robot.c
    Core/Src/robot_devices.c
    Core/Src/arm_calibration.c
    Core/Src/arm_limit.c
    Core/Src/arm_encoder.c
    Core/Src/calibration_store.c
    Core/Src/robot_uart.c
    Core/Src/display.c
    Core/Src/display_layout.c
    Core/Src/status_display.c
    Core/Src/damiao.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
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

# Only Release publishes to the fixed paths used by the flash programmer.
if(CMAKE_BUILD_TYPE STREQUAL "Release")
    set(HEX_DIR "${CMAKE_CURRENT_SOURCE_DIR}/HEX")
    set(HEX_FILE "${HEX_DIR}/${ROBOT_BOARD}.hex")
    set(HEX_TEMP "${CMAKE_CURRENT_BINARY_DIR}/${ROBOT_BOARD}.tmp")
    add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E make_directory "${HEX_DIR}"
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> "${HEX_TEMP}"
        COMMAND ${CMAKE_COMMAND} -E rename "${HEX_TEMP}" "${HEX_FILE}"
        BYPRODUCTS "${HEX_FILE}"
        VERBATIM
    )
endif()
