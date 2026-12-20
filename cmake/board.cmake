# Keep CPU, floating-point ABI and linker script together, including try_compile().
set(ROBOT_BOARD "F407ZGT6" CACHE STRING "Target board (F407ZGT6 or F103ZET6)")
set_property(CACHE ROBOT_BOARD PROPERTY STRINGS F407ZGT6 F103ZET6)
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES ROBOT_BOARD)

if(ROBOT_BOARD STREQUAL "F103ZET6")
    set(TARGET_FLAGS "-mcpu=cortex-m3 -mthumb -mfloat-abi=soft")
    set(BOARD_LINKER_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/../STM32F103XX_FLASH.ld")
elseif(ROBOT_BOARD STREQUAL "F407ZGT6")
    set(TARGET_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")
    set(BOARD_LINKER_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/../STM32F407XX_FLASH.ld")
else()
    message(FATAL_ERROR "Unknown ROBOT_BOARD: ${ROBOT_BOARD}")
endif()
