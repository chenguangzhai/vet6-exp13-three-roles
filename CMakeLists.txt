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
set(CMAKE_PROJECT_NAME VET6_Project)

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
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/App/Cli/cli.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Adc_Knob/Adc_Knob.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Board/board.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Board/board_module.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Pwm/pwm_light.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Buzzer/buzzer.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/CAN/can_tja1050.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Ethernet_W5500/w5500.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/FlashParam/flash_param.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Flash_W25Q16/w25q16.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/I2C2/i2c2_bus.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/LCD/lcd_ili9341.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Touch/touch.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/RC522/rc522.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/RTC/rx8010.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/UART/uart_app.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/Key/Key.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/LoRa/lora.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/ML307/ml307.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/Modbus/modbus_rtu.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/Modbus/rs485_bus.c
    # ---- 2026-12-12 按官方实验 13 方案新增 ----
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/App/Role/role.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Adc_Sensor/adc_sensor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Adc_Key/adc_key.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Sensor/sensor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Motor/servo_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/Cell/cell.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/Cell/ec600m.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/Json/json_util.c
    ${CMAKE_CURRENT_SOURCE_DIR}/ThirdParty/cJSON/cJSON.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/App/Cli
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Adc_Knob
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Board
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Pwm
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Buzzer
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/CAN
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Ethernet_W5500
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/FlashParam
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Flash_W25Q16
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/I2C2
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/LCD
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Touch
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/RC522
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/RTC
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/UART
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/Key
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/LoRa
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/ML307
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/Modbus
    # ---- 2026-12-12 按官方实验 13 方案新增 ----
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/App/Role
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Adc_Sensor
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Adc_Key
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Sensor
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/BSP/Motor
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/Cell
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/Middle/Json
    ${CMAKE_CURRENT_SOURCE_DIR}/ThirdParty/cJSON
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
