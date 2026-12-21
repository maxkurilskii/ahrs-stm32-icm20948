cmake_minimum_required(VERSION 3.16)

project(AHRS C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# ==========================================
# MCU configuration
# ==========================================

set(MCU_FLAGS
    -mcpu=cortex-m7
    -mthumb
    -mfpu=fpv5-d16
    -mfloat-abi=hard
)

add_library(mcu_config INTERFACE)

target_compile_definitions(mcu_config INTERFACE
    STM32F767xx
)

target_include_directories(mcu_config INTERFACE
    Drivers/CMSIS/Include
    Drivers/CMSIS/Device/ST/STM32F7xx/Include
)

target_compile_options(mcu_config INTERFACE
    ${MCU_FLAGS}
)

target_link_options(mcu_config INTERFACE
    ${MCU_FLAGS}
)

# ==========================================
# Fusion library
# ==========================================

add_library(Fusion STATIC
    Middlewares/Fusion/FusionCompass.c
    Middlewares/Fusion/FusionAhrs.c
    Middlewares/Fusion/FusionBias.c
)

target_include_directories(Fusion PUBLIC
    Middlewares/Fusion
)

target_link_libraries(Fusion PUBLIC
    mcu_config
)

# ==========================================
# Application modules
# ==========================================

add_library(app STATIC
    Modules/app/data_prepr.c
    Modules/app/app.c

    Modules/uart/ring_buf.c
    Modules/uart/crc16.c
    Modules/uart/uart_driver.c
    Modules/uart/uart_protocol.c

    Modules/imu_ism20948/ism20948_driver.c
    Modules/imu_ism20948/spi.c
)

target_include_directories(app PUBLIC
    Core/Inc

    Modules/app
    Modules/config
    Modules/imu_ism20948
    Modules/uart
)

target_link_libraries(app PUBLIC
    Fusion
    mcu_config
)

# ==========================================
# Main executable
# ==========================================

add_executable(ahrs
    Core/Src/system_stm32f7xx.c
    Core/Src/syscalls_min.c
    Core/Src/system_clock_init.c
    Core/Src/led_unit.c
    Core/Src/main.c

    startup_stm32f767xx.s
)

target_link_libraries(ahrs PRIVATE
    app
    Fusion
    mcu_config
    m
)

# ==========================================
# Linker configuration
# ==========================================

target_link_options(ahrs PRIVATE
    -T${CMAKE_CURRENT_SOURCE_DIR}/STM32F767xx_FLASH.ld
    -Wl,--gc-sections
)

# ==========================================
# Compilation options
# ==========================================

target_compile_options(Fusion PRIVATE
    -ffunction-sections
    -fdata-sections
)

target_compile_options(app PRIVATE
    -ffunction-sections
    -fdata-sections
)

target_compile_options(ahrs PRIVATE
    -ffunction-sections
    -fdata-sections
)