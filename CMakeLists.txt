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
set(CMAKE_PROJECT_NAME Example_Car)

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

#==============================================================================
#  User 层源码
#
#  分层:
#    Middleware  驱动层(drv_tim/drv_pwm/drv_uart/drv_encoder) + 算法(pid)
#    Device      设备层(AT8236 驱动板 / 编码器电机 / 舵机 / 直流电机抽象)
#    Module      模块层(底盘 / 底盘运动原语 / 升降 / 铲斗)
#    APP         应用层(比赛状态机 / 脚本 / 周期任务 / 调试)
#
#  新增 .c 必须加到这里; 新增目录必须加到下面的 include 列表。
#==============================================================================
set(USER_APP_DIR      ${CMAKE_CURRENT_SOURCE_DIR}/User/APP)
set(USER_DEVICE_DIR   ${CMAKE_CURRENT_SOURCE_DIR}/User/Device)
set(USER_MODULE_DIR   ${CMAKE_CURRENT_SOURCE_DIR}/User/Module)
set(USER_MIDDLE_DIR   ${CMAKE_CURRENT_SOURCE_DIR}/User/Middleware)
set(USER_TOOL_DIR     ${CMAKE_CURRENT_SOURCE_DIR}/User/Device/Tool/BtDbg)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # ---- APP 层 ----
    ${USER_APP_DIR}/app/app.c
    ${USER_APP_DIR}/app/app_script.c
    ${USER_APP_DIR}/app_log.c
    ${USER_APP_DIR}/task_it.c
    ${USER_APP_DIR}/debug/debug.c
    ${USER_APP_DIR}/debug/debug_driver.c
    ${USER_APP_DIR}/debug/module/debug_bench.c
    ${USER_APP_DIR}/debug/module/debug_stop_guard.c
    ${USER_APP_DIR}/debug/module/debug_vision.c
    ${USER_APP_DIR}/debug/module/fault_dump.c

    # ---- Middleware: 驱动 ----
    ${USER_MIDDLE_DIR}/Driver/TIM/drv_tim.c
    ${USER_MIDDLE_DIR}/Driver/PWM/drv_pwm.c
    ${USER_MIDDLE_DIR}/Driver/UART/drv_uart.c
    ${USER_MIDDLE_DIR}/Driver/ENCODER/drv_encoder.c

    # ---- Middleware: 算法 ----
    ${USER_MIDDLE_DIR}/Algorithm/Controller/pid.c
    ${USER_MIDDLE_DIR}/Algorithm/bench_cmd/bench_cmd.c

    # ---- Device ----
    ${USER_DEVICE_DIR}/AT8236_driver/at8236.c
    ${USER_DEVICE_DIR}/Encode_motor/encoder_motor.c
    ${USER_DEVICE_DIR}/DC_Motor/dc_motor.c
    ${USER_DEVICE_DIR}/servo/servo.c
    # ---- Tool: btdbg v1.3 SDK ----
    ${USER_TOOL_DIR}/btdbg_core/btdbg_cobs.c
    ${USER_TOOL_DIR}/btdbg_core/btdbg_crc16.c
    ${USER_TOOL_DIR}/btdbg_core/btdbg_core.c
    ${USER_TOOL_DIR}/port_example_car.c
    ${USER_TOOL_DIR}/params_example_car.c

    # ---- Module ----
    ${USER_MODULE_DIR}/Chassis/chassis.c
    ${USER_MODULE_DIR}/Chassis/chassis_motion.c
    ${USER_MODULE_DIR}/Elevating/elevating.c
    ${USER_MODULE_DIR}/Lift/lift.c
    ${USER_MODULE_DIR}/Bucket/bucket.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${USER_APP_DIR}
    ${USER_APP_DIR}/app
    ${USER_APP_DIR}/debug
    ${USER_APP_DIR}/debug/module
    ${USER_MIDDLE_DIR}/Driver/TIM
    ${USER_MIDDLE_DIR}/Driver/PWM
    ${USER_MIDDLE_DIR}/Driver/UART
    ${USER_MIDDLE_DIR}/Driver/ENCODER
    ${USER_MIDDLE_DIR}/Algorithm/Controller
    ${USER_MIDDLE_DIR}/Algorithm/bench_cmd
    ${USER_DEVICE_DIR}/AT8236_driver
    ${USER_DEVICE_DIR}/Encode_motor
    ${USER_DEVICE_DIR}/DC_Motor
    ${USER_DEVICE_DIR}/servo
    ${USER_TOOL_DIR}
    ${USER_TOOL_DIR}/btdbg_core
    ${USER_MODULE_DIR}/Chassis
    ${USER_MODULE_DIR}/Elevating
    ${USER_MODULE_DIR}/Lift
    ${USER_MODULE_DIR}/Bucket
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# btdbg v1.3 SDK 预设注入:
#   -DBTDBG_RUN_MODE=RUN_MATCH    : 比赛固件 (Match preset)。
#   -DBTDBG_FORCE_VISION=TRUE     : **显式**打开可视化通道 (Debug preset 用; 也是负面测试开关)。
#       这是打开该通道的唯一途径: debug_config.h 的默认值恒为 0, 不由构建类型推导
#       (该通道无鉴权, 0x32..0x34 可远程驱动执行器, 见 debug_config.h 的安全说明)。
#       显式配上 RUN_MATCH 时会触发 debug_config.h 的 #error, 编译失败(护栏负面测试)。
if(DEFINED BTDBG_RUN_MODE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RUN_MODE=${BTDBG_RUN_MODE})
endif()
# Isolated low-level driver test firmware; modes: 1=TIM, 2=PWM, 3=ENCODER, 4=UART echo, 5=UART send.
if(DEFINED DRIVER_DEBUG)
    if(NOT DEFINED BTDBG_RUN_MODE)
        message(FATAL_ERROR "DRIVER_DEBUG requires explicit BTDBG_RUN_MODE=RUN_DEBUG")
    endif()
    if(NOT BTDBG_RUN_MODE STREQUAL "RUN_DEBUG")
        message(FATAL_ERROR "DRIVER_DEBUG is only allowed for RUN_DEBUG")
    endif()
    if(DEFINED BTDBG_BENCH_DEBUG AND BTDBG_BENCH_DEBUG)
        message(FATAL_ERROR "DRIVER_DEBUG and BTDBG_BENCH_DEBUG are mutually exclusive")
    endif()
    if(DEFINED BTDBG_FORCE_VISION AND BTDBG_FORCE_VISION)
        message(FATAL_ERROR "DRIVER_DEBUG and BTDBG_FORCE_VISION are mutually exclusive")
    endif()
    foreach(_exclusive_option BTDBG_ENC_PROBE BTDBG_PIN_SCAN
            BTDBG_BOARD_PROVISION BTDBG_BOARD_RESET)
        if(DEFINED ${_exclusive_option} AND ${_exclusive_option})
            message(FATAL_ERROR "DRIVER_DEBUG conflicts with ${_exclusive_option}")
        endif()
    endforeach()
    if(BTDBG_RUN_MODE STREQUAL "RUN_MATCH")
        message(FATAL_ERROR "DRIVER_DEBUG cannot be enabled for RUN_MATCH")
    endif()
    if(NOT DRIVER_DEBUG MATCHES "^[1-5]$")
        message(FATAL_ERROR "DRIVER_DEBUG must be 1..5 (TIM/PWM/ENCODER/UART_ECHO/UART_SEND)")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE DRIVER_DEBUG_BUILD=${DRIVER_DEBUG})
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${USER_APP_DIR}/debug/debug_driver.c
        ${USER_MIDDLE_DIR}/Driver/TIM/drv_tim_debug.c
        ${USER_MIDDLE_DIR}/Driver/PWM/drv_pwm_debug.c
        ${USER_MIDDLE_DIR}/Driver/UART/drv_uart_debug.c
        ${USER_MIDDLE_DIR}/Driver/ENCODER/drv_encoder_debug.c
    )
endif()
if(BTDBG_FORCE_VISION)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE DEBUG_VISION_ENABLE=1)
endif()
# 日常 Debug 固件: 所有台架动作均从 USART1 控制台启动。
if(BTDBG_BENCH_DEBUG)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE bench_debug=1)
endif()
# 临时诊断: 上电后每秒往 USART1 发一串 ASCII 信标, 用于单独判断 MCU->模块 方向.
# 正常构建不定义; 仅排查链路时 -DBTDBG_BOOT_BEACON=1.
if(BTDBG_BOOT_BEACON)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE BTDBG_BOOT_BEACON=1)
endif()
# 临时诊断: 50 Hz 用 FireWater 格式(name:value)打印升降编码器计数, 供 VOFA+ 采集.
if(BTDBG_ENC_PROBE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE BTDBG_ENC_PROBE=1)
endif()
# 临时诊断: 20 Hz 打印 GPIOA/GPIOB 整端口输入电平, 用于定位编码器 A/B 到底接在哪两个脚.
if(BTDBG_PIN_SCAN)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE BTDBG_PIN_SCAN=1)
endif()
# 临时诊断: 上电时让 AT8236 驱动板恢复出厂设置($flash_reset#), 清除被持久化的错误配置.
if(BTDBG_BOARD_RESET)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE BTDBG_BOARD_RESET=1)
endif()
# 一次性板参数写入: 默认 0; 仅显式 -DBTDBG_BOARD_PROVISION=1 才写 Flash。
set(BTDBG_BOARD_PROVISION "0" CACHE STRING "One-time AT8236 board provisioning (0 or 1)")
if(BTDBG_BOARD_PROVISION STREQUAL "1")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE BTDBG_BOARD_PROVISION=1)
endif()

# 把 warning 当作可读信息打印, 但先不 -Werror(第三方 HAL 会产生告警)
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers
)

#-----------------------------------------------------------------------------
# Debug 构建在 STM32F103C8T6(64K Flash)上放不下比赛固件:
#   工具链默认 Debug = -O0, 生成的代码比 -Os 多出约 30KB(本次实测 69.4KB vs 38.4KB,
#   超出 64KB 上限)。AT8236 驱动内的 strtof/vsnprintf 又额外拉入 newlib 的
#   浮点解析与格式化代码, 进一步放大差异。
#   因此在 Debug 下改用 -Os: 仍保留 -g3 全部调试信息, 单步/断点/变量查看不受影响,
#   只是不做表达式级优化, 便于在片上调试。GCC 以最后一个 -O 选项为准。
#-----------------------------------------------------------------------------
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Os)
    # 注意: 上面只作用于 ${CMAKE_PROJECT_NAME}. HAL/CMSIS 编在独立的
    # STM32_Drivers OBJECT 库里, 默认仍是工具链 Debug 的 -O0 —— 这部分在
    # DebugVision 构建里占 Flash 的大头. 一并对齐到 -Os (与 Match/Release
    # 对 HAL 的编译选项一致), 纯构建选项变更, 不改变任何运行语义.
    if(TARGET STM32_Drivers)
        target_compile_options(STM32_Drivers PRIVATE -Os)
    endif()
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)