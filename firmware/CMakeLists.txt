# =============================================================================
#  RRC 控制板固件 (STM32F407VET6) —— CMake 构建
#
#  独立使用:
#     cmake -B build -DCMAKE_BUILD_TYPE=Debug
#     cmake --build build -j$(nproc)
#     ./flash.sh                # 烧录
#
#  VS Code + EIDE: 直接"打开文件夹"选本目录, 用 CMake 项目方式导入,
#  或者直接用命令行构建(推荐), EIDE 只用来烧录/调试。
# =============================================================================
cmake_minimum_required(VERSION 3.16)

# 没有指定 toolchain 时, 自动切到 arm-none-eabi 交叉编译
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE AND NOT DEFINED CROSS_COMPILE)
    set(CMAKE_SYSTEM_NAME Generic)
    set(CMAKE_SYSTEM_PROCESSOR arm)
    set(CMAKE_C_COMPILER   arm-none-eabi-gcc)
    set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
    set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
    set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
    set(CMAKE_AR      arm-none-eabi-ar)
    set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
    set(CMAKE_OBJDUMP arm-none-eabi-objdump)
    set(CMAKE_SIZE    arm-none-eabi-size)
endif()

project(rrc_firmware C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# ---------------------------------------------------------------- 编译选项
set(MCU_FLAGS
    -mcpu=cortex-m4
    -mthumb
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard)

set(COMMON_FLAGS
    ${MCU_FLAGS}
    -Wall
    -ffunction-sections
    -fdata-sections
    -fstack-usage
    -ffp-contract=off
    -g3
    -gdwarf-2)

set(DEFINES
    USE_HAL_DRIVER
    STM32F407xx)

if(CMAKE_BUILD_TYPE STREQUAL "Release")
    set(OPT_FLAGS -O2 -DNDEBUG)
else()
    set(OPT_FLAGS -Og)
endif()

# ---------------------------------------------------------------- 头文件
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/STM32F4xx_HAL_Driver/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/STM32F4xx_HAL_Driver/Inc/Legacy
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/CMSIS/Device/ST/STM32F4xx/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/CMSIS/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/FreeRTOS/include
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/FreeRTOS/portable/GCC/ARM_CM4F
)

# ---------------------------------------------------------------- FreeRTOS
set(FREERTOS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/FreeRTOS)

set(FREERTOS_SOURCES
    ${FREERTOS_DIR}/tasks.c
    ${FREERTOS_DIR}/queue.c
    ${FREERTOS_DIR}/list.c
    ${FREERTOS_DIR}/timers.c
    ${FREERTOS_DIR}/event_groups.c
    ${FREERTOS_DIR}/stream_buffer.c
    ${FREERTOS_DIR}/portable/GCC/ARM_CM4F/port.c
    ${FREERTOS_DIR}/portable/MemMang/heap_4.c)

# ---------------------------------------------------------------- 源文件
set(HAL_DIR ${CMAKE_CURRENT_SOURCE_DIR}/drivers/STM32F4xx_HAL_Driver/Src)

set(HAL_SOURCES
    ${HAL_DIR}/stm32f4xx_hal.c
    ${HAL_DIR}/stm32f4xx_hal_rcc.c
    ${HAL_DIR}/stm32f4xx_hal_rcc_ex.c
    ${HAL_DIR}/stm32f4xx_hal_flash.c
    ${HAL_DIR}/stm32f4xx_hal_flash_ex.c
    ${HAL_DIR}/stm32f4xx_hal_flash_ramfunc.c
    ${HAL_DIR}/stm32f4xx_hal_gpio.c
    ${HAL_DIR}/stm32f4xx_hal_dma.c
    ${HAL_DIR}/stm32f4xx_hal_dma_ex.c
    ${HAL_DIR}/stm32f4xx_hal_pwr.c
    ${HAL_DIR}/stm32f4xx_hal_pwr_ex.c
    ${HAL_DIR}/stm32f4xx_hal_cortex.c
    ${HAL_DIR}/stm32f4xx_hal_exti.c
    ${HAL_DIR}/stm32f4xx_hal_adc.c
    ${HAL_DIR}/stm32f4xx_hal_adc_ex.c
    ${HAL_DIR}/stm32f4xx_hal_i2c.c
    ${HAL_DIR}/stm32f4xx_hal_i2c_ex.c
    ${HAL_DIR}/stm32f4xx_hal_tim.c
    ${HAL_DIR}/stm32f4xx_hal_tim_ex.c
    ${HAL_DIR}/stm32f4xx_hal_uart.c)

set(APP_SOURCES
    src/main.c
    src/board.c
    src/scheduler.c
    src/app_tasks.c
    src/ringbuf.c
    src/protocol.c
    src/syscalls.c
    src/fault.c
    src/bsp_uart.c
    src/bsp_motor.c
    src/bsp_mpu6050.c
    src/bsp_mpu6050_dmp.c
    src/bsp_oled.c
    src/bsp_sys.c
    src/font6x8.c
    src/app_motor.c
    src/app_chassis.c
    src/app_imu.c
    src/app_servo.c
    src/app_arm.c
    src/app_comm.c
    src/app_ui.c
    src/app_safety.c
    src/system_stm32f4xx.c)

set(STARTUP_SOURCES startup/startup_stm32f407vetx.s)

add_executable(${PROJECT_NAME}.elf
    ${APP_SOURCES}
    ${FREERTOS_SOURCES}
    ${HAL_SOURCES}
    ${STARTUP_SOURCES})

target_compile_definitions(${PROJECT_NAME}.elf PRIVATE ${DEFINES})
target_compile_options(${PROJECT_NAME}.elf PRIVATE ${COMMON_FLAGS} ${OPT_FLAGS})
target_link_options(${PROJECT_NAME}.elf PRIVATE
    ${MCU_FLAGS}
    -specs=nano.specs
    -T${CMAKE_CURRENT_SOURCE_DIR}/ld/stm32f407ve_flash.ld
    -Wl,-Map=${PROJECT_NAME}.map,--cref
    -Wl,--gc-sections)
target_link_libraries(${PROJECT_NAME}.elf PRIVATE c m nosys)

# 由 ELF 生成 hex / bin, 并打印尺寸
add_custom_command(TARGET ${PROJECT_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary -S $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}.elf>
    BYPRODUCTS ${PROJECT_NAME}.hex ${PROJECT_NAME}.bin
    COMMENT "生成 hex/bin 并统计尺寸")

# OpenOCD 目标: make flash / make erase / make reset (CMake 里用 --target)
find_program(OPENOCD_BIN openocd)
if(OPENOCD_BIN)
    add_custom_target(flash
        COMMAND ${OPENOCD_BIN} -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg
                -c "adapter speed 2000"
                -c "program $<TARGET_FILE:${PROJECT_NAME}.elf> verify reset exit"
        DEPENDS ${PROJECT_NAME}.elf
        COMMENT "OpenOCD + DAPLink 烧录")

    add_custom_target(erase
        COMMAND ${OPENOCD_BIN} -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg
                -c "adapter speed 2000" -c "init" -c "reset halt"
                -c "stm32f4x mass_erase 0" -c "shutdown"
        COMMENT "全片擦除")

    add_custom_target(reset
        COMMAND ${OPENOCD_BIN} -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg
                -c "adapter speed 2000" -c "init" -c "reset run" -c "shutdown"
        COMMENT "复位运行")
endif()