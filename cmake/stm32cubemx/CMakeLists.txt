cmake_minimum_required(VERSION 3.22)
# Enable CMake support for ASM and C languages
enable_language(C ASM)
set(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
if(ROBOT_BOARD STREQUAL "F103ZET6")
    set(MCU STM32F103xE)
    set(FAMILY STM32F1xx)
    set(STARTUP startup_stm32f103xe.s)
    set(EXTRA_HAL gpio_ex)
else()
    set(MCU STM32F407xx)
    set(FAMILY STM32F4xx)
    set(STARTUP startup_stm32f407xx.s)
    set(EXTRA_HAL dma_ex pwr_ex flash_ramfunc)
endif()
string(TOLOWER "${FAMILY}" PREFIX)
set(HAL_DIR ${ROOT}/Drivers/${FAMILY}_HAL_Driver)

set(MX_Defines_Syms USE_HAL_DRIVER ${MCU} $<$<CONFIG:Debug>:DEBUG>)
set(MX_Include_Dirs
    ${ROOT}/Core/Inc
    ${HAL_DIR}/Inc
    ${HAL_DIR}/Inc/Legacy
    ${ROOT}/Drivers/CMSIS/Device/ST/${FAMILY}/Include
    ${ROOT}/Drivers/CMSIS/Include
)

set(MX_Application_Src
    ${ROOT}/Core/Src/main.c
    ${ROOT}/Core/Src/can.c
    ${ROOT}/Core/Src/gpio.c
    ${ROOT}/Core/Src/tim.c
    ${ROOT}/Core/Src/usart.c
    ${ROOT}/Core/Src/spi.c
    ${ROOT}/Core/Src/${PREFIX}_it.c
    ${ROOT}/Core/Src/${PREFIX}_hal_msp.c
    ${ROOT}/Core/Src/sysmem.c
    ${ROOT}/Core/Src/syscalls.c
    ${ROOT}/${STARTUP}
)

set(STM32_Drivers_Src
    ${ROOT}/Core/Src/system_${PREFIX}.c
    ${HAL_DIR}/Src/${PREFIX}_hal.c
)
foreach(module can cortex dma exti flash flash_ex gpio pwr rcc rcc_ex spi tim tim_ex uart ${EXTRA_HAL})
    list(APPEND STM32_Drivers_Src ${HAL_DIR}/Src/${PREFIX}_hal_${module}.c)
endforeach()

# Link directories setup
set(MX_LINK_DIRS

)
# Project static libraries
set(MX_LINK_LIBS 
    STM32_Drivers
    ${TOOLCHAIN_LINK_LIBRARIES}
    
)
# Interface library for includes and symbols
add_library(stm32cubemx INTERFACE)
target_include_directories(stm32cubemx INTERFACE ${MX_Include_Dirs})
target_compile_definitions(stm32cubemx INTERFACE ${MX_Defines_Syms})

# Create STM32_Drivers static library
add_library(STM32_Drivers OBJECT)
target_sources(STM32_Drivers PRIVATE ${STM32_Drivers_Src})
target_link_libraries(STM32_Drivers PUBLIC stm32cubemx)


# Add STM32CubeMX generated application sources to the project
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${MX_Application_Src})

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE ${MX_LINK_DIRS})

# Add libraries to the project
target_link_libraries(${CMAKE_PROJECT_NAME} ${MX_LINK_LIBS})

# Add the map file to the list of files to be removed with 'clean' target
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES ADDITIONAL_CLEAN_FILES ${CMAKE_PROJECT_NAME}.map)

# Validate that STM32CubeMX code is compatible with C standard
if((CMAKE_C_STANDARD EQUAL 90) OR (CMAKE_C_STANDARD EQUAL 99))
    message(ERROR "Generated code requires C11 or higher")
endif()
