/**
 * @file    debug_config.h
 * @brief   分层自检开关(台架调试用)。从底层往上逐层验证, 一次只开一个。
 *
 * @note    【与任务书的差异】任务书 §5.9 的层名是按"5 路 PWM 直驱编码电机"写的,
 *          本车底盘由 AT8236 串口驱动板闭环, 主控没有 4 路轮速 PID, 因此:
 *            - motor_open_debug : 改为"驱动板开环速度指令", 电机会转!
 *            - motor_pid_debug  : 改为"驱动板内置 PID 阶跃", 电机会转!
 *          其余层与任务书一一对应。详见 README_APP.md。
 *
 * @note    开关顺序与验证方法:
 *            1. uart_debug        USART1 打印自检(波特率见 uart_config.h)
 *            2. encoder_debug     TIM2 升降编码器: 手转丝杆, 打印计数/方向(不动作)
 *           2a. encoder_dir_debug 逐轮编码器方向: 手推整车, 只读 MAll(不驱动电机)
 *           2b. wheel_probe_debug M1~M4 逐轮转向+A/B相序(开环PWM, 必须架空!)
 *           2c. speed_dir_debug  暂为只停车恢复: 持续 PWM 零输出, 禁止自动运动
 *            3. motor_open_debug  AT8236 四轮 +-200mm/s 正反转(车架空!)
 *            4. motor_pid_debug   AT8236 速度阶跃, 串口看超调/稳态误差(车架空!)
 *            5. servo_debug       铲斗输出 135° 调零位并保持(舵机会动!)
 *           5a. servo_zero_debug 上电自动输出 135° 调零位并保持(舵机会动!)
 *            6. lift_debug        回零 + 0->30mm->27mm, 打印到位误差(丝杆会动!)
 *            7. chassis_debug     直行 1000mm / 原地转 90deg x4, 打印终点误差(车会跑!)
 *            8. script_debug      单段动作脚本试跑(启动键触发, 车会跑!)
 *            9. single_motor_debug 单电机正反转; 必须再把 motor1..4 之一置 1
 *                                  (电机会转! 绕开底盘左右分组, 直接下发通道)
 *           10. test_4_debug      第四次检查演示: 等 1s -> 前进 30cm ->
 *                                  铲斗以 135° 为中位上下各 30°
 *                                  (自动执行, 车会跑!)
 *          DEBUG_VISION_ENABLE 是"观察通道", 可与上面任意一层同时打开。
 */

#ifndef __DEBUG_CONFIG_H__
#define __DEBUG_CONFIG_H__

#include "app.h"          /* RUN_MODE / RUN_MATCH */

/*==============================================================================
 * 分层自检开关: 一次只开一个
 *============================================================================*/
#ifndef uart_debug
#define uart_debug          0   /* 1. 串口打印/USART1 收发自检 */
#endif
#ifndef encoder_debug
#define encoder_debug       0   /* 2. 升降编码器(TIM2), 不动作 */
#endif
#ifndef motor_open_debug
#define motor_open_debug    0   /* 3. 驱动板开环速度, 电机会转! */
#endif
#ifndef motor_pid_debug
#define motor_pid_debug     0   /* 4. 驱动板速度环阶跃, 电机会转! */
#endif
#ifndef servo_debug
#define servo_debug         0  /* 5. 铲斗输出 135° 调零位并保持, 舵机会动! */
#endif
#ifndef servo_zero_debug
#define servo_zero_debug    0  /* 5a. 上电自动输出 135° 调零位并保持, 舵机会动! */
#endif
#ifndef car4_seq_debug
#define car4_seq_debug      0  /* Car4 自动动作序列镜像: 车会跑, 铲斗会动! */
#endif
#ifndef lift_debug
#define lift_debug          0   /* 6. 升降回零/位置闭环, 丝杆会动! */
#endif
#ifndef chassis_debug
#define chassis_debug       0   /* 7. 直行/转角标定, 车会跑! */
#endif
#ifndef chassis_20cm_debug
#define chassis_20cm_debug  0   /* 独立 opt-in: 上电自动前进 200mm, 实车会跑! */
#endif
#ifndef chassis_dist_debug
#define chassis_dist_debug  0   /* 整车定距: 串口 G 启动, 默认 100mm/50mm/s, 车会跑! */
#endif
#ifndef bench_debug
#define bench_debug         0   /* 台架统一控制台: S/E/X/R/M/D 串口命令, 会动! */
#endif
#ifndef encoder_dir_debug
#define encoder_dir_debug   0   /* 逐轮编码器方向: 只读, 不驱动电机, 手动推车 */
#endif
#ifndef wheel_probe_debug
#define wheel_probe_debug   0   /* M1~M4 逐轮转向+A/B相序: 会动, 必须架空! */
#endif
#ifndef speed_dir_debug
#define speed_dir_debug     0   /* SpeedDir 只停车恢复, 不发非零速度 */
#endif
#ifndef test_4_debug
#define test_4_debug        0  /* 第四次检查 (台架用, 默认关): 置 1 时比赛/Match 构建会 #error */
#endif
#ifndef script_debug
#define script_debug        0   /* 8. 单段动作脚本试跑, 车会跑! */
#endif
#ifndef single_motor_debug
#define single_motor_debug  0  /* 9. 单电机测试, 电机会转! */
#endif
#ifndef single_motor_safe_probe
#define single_motor_safe_probe 0 /* M1 一次性低速闭环探测, USART1 单字节启动 */
#endif

/* ---- 9 的通道选择: single_motor_debug=1 时, 下面四个必须有且只有一个为 1 ----
 * 编号就是驱动板丝印 M1~M4; 本车实物位置见 chassis_map.h:
 *   M1=右前, M2=右后, M3=左后, M4=左前。 */
#ifndef motor1_test
#define motor1_test         0   /* M1 */
#endif
#ifndef motor2_test
#define motor2_test         0   /* M2 */
#endif
#ifndef motor3_test
#define motor3_test         0   /* M3 */
#endif
#ifndef motor4_test
#define motor4_test         0   /* M4 */
#endif

/* ---- 9 的驱动方式: 0=闭环 $spd(mm/s)  1=开环 $pwm(‰) ----
 * 排查"转得不对劲"时两种都跑一次:
 *   闭环抖、开环正常  -> 编码器/反馈有问题(电机与功率级是好的)
 *   两种都抖          -> 电机本体/线缆/该通道功率级 */
#ifndef single_motor_loop
#define single_motor_loop   0   /* 0=速度闭环, 1=开环 PWM */
#endif

/*==============================================================================
 * 10. 蓝牙可视化调试服务(HC-05 + bt-debug-visualizer)
 *    本工程按用户指定接 **USART1**。USART1 同时是文本打印口, 二者共用一条
 *    物理链路会互相污染(COBS 二进制帧 vs ASCII 文本), 因此:
 *      DEBUG_VISION_ENABLE == 1 时, 所有文本打印被编译掉, 该串口只跑 btdbg 帧。
 *    比赛中必须为 0, 且拔掉 HC-05 模块(规则 FAQ3/4, R21)。
 *============================================================================*/
/* ---- 安全默认: 默认关闭, 只能由显式 opt-in 打开 ----
 * 本宏打开的是 USART1 上的"无鉴权远程动作通道": 0x32/0x33/0x34 可被任意
 * 串口对端直接驱动电机/舵机/底盘。因此它**不允许**由构建类型或任何便利
 * 默认值推导出来 —— 早期版本写成 `RUN_MODE==RUN_DEBUG ? 1 : 0`, 结果是
 * `cmake --preset Release`(RUN_MODE 未定义 → 回落 RUN_DEBUG)会静默编进该
 * 通道, 与"Release=生产"的直觉相反。
 * 打开方式只有一个: 显式 opt-in, 即 CMake 的 -DBTDBG_ENABLE_VISION=TRUE
 * (见 CMakePresets.json 的 Debug preset 与 CMakeLists.txt)。 */
#ifndef DEBUG_VISION_ENABLE
#define DEBUG_VISION_ENABLE     0
#endif

/* v1.3: 旧的 VISION_SCENE 场景宏已随 debug_vision.c 重写移除
 * (新接入直接走 port_example_car + btdbg 动作指令, 不再有"场景"概念). */

/*==============================================================================
 * 编译期互斥检查
 *============================================================================*/
#define DEBUG_LAYER_SUM  (uart_debug + encoder_debug + motor_open_debug + \
                          motor_pid_debug + servo_debug + lift_debug + \
                          chassis_debug + chassis_20cm_debug + chassis_dist_debug + \
                          bench_debug + encoder_dir_debug + \
                          wheel_probe_debug + speed_dir_debug + script_debug + \
                          single_motor_debug + test_4_debug + \
                          servo_zero_debug + car4_seq_debug)

#if DEBUG_LAYER_SUM > 1
#error "debug_config.h: 一次只能打开一个分层检测层"
#endif

/* 单电机层: 必须"模式=1 + 恰好一路电机=1" 才编译对应代码 */
#define DEBUG_SINGLE_SUM  (motor1_test + motor2_test + motor3_test + motor4_test)

#if (single_motor_debug == 1) && (DEBUG_SINGLE_SUM != 1)
#error "debug_config.h: single_motor_debug=1 时 motor1_test..motor4_test 必须恰好一个为 1"
#endif

#if (single_motor_debug == 0) && (DEBUG_SINGLE_SUM != 0)
#error "debug_config.h: motor1..4 已置 1 但 single_motor_debug=0, 请把模式也打开"
#endif

#if (single_motor_safe_probe == 1) && \
    ((single_motor_debug != 1) || (motor1_test != 1) || \
     (motor2_test != 0) || (motor3_test != 0) || (motor4_test != 0) || \
     (single_motor_loop != 0))
#error "safe single-motor probe requires M1 and closed-loop mode"
#endif

#if (single_motor_safe_probe == 1) && \
    ((RUN_MODE != RUN_DEBUG) || (DEBUG_VISION_ENABLE != 0) || \
     (defined(BTDBG_BOARD_PROVISION) && (BTDBG_BOARD_PROVISION != 0)) || \
     (defined(BTDBG_BOARD_RESET) && (BTDBG_BOARD_RESET != 0)))
#error "single-motor probe requires RUN_DEBUG with vision/provision/reset disabled"
#endif

/* 比赛固件里不允许任何调试层, 也不允许蓝牙 */
#if (RUN_MODE == RUN_MATCH) && (DEBUG_LAYER_SUM > 0)
#error "debug_config.h: RUN_MODE==RUN_MATCH 时所有分层检测宏必须为 0"
#endif

#if ((chassis_20cm_debug == 1) || (chassis_dist_debug == 1) || \
     (bench_debug == 1) || \
     (encoder_dir_debug == 1) || (wheel_probe_debug == 1) || \
     (speed_dir_debug == 1) || (servo_zero_debug == 1) || \
     (car4_seq_debug == 1)) && \
    (DEBUG_VISION_ENABLE == 1)
#error "debug_config.h: ASCII debug layers require DEBUG_VISION_ENABLE=0"
#endif

/* Car4 只允许"台架控制台""舵机自动调零""自动动作序列"三种 ASCII 镜像, 且不得带升降探针 */
#if APP_CAR4 && (((bench_debug != 1) && (servo_zero_debug != 1) && \
                  (car4_seq_debug != 1)) || \
                 (RUN_MODE != RUN_DEBUG) || \
                 (defined(BTDBG_ENC_PROBE) && (BTDBG_ENC_PROBE != 0)))
#error "Car4 requires the ASCII bench console, servo zero-up or sequence image"
#endif

/* 整车定距会真的开动: 禁止与写板参数/恢复出厂同时编进来 */
#if ((chassis_dist_debug == 1) || (bench_debug == 1) || \
     (car4_seq_debug == 1)) && \
    ((defined(BTDBG_BOARD_PROVISION) && (BTDBG_BOARD_PROVISION != 0)) || \
     (defined(BTDBG_BOARD_RESET) && (BTDBG_BOARD_RESET != 0)))
#error "bench motion layers forbid board provisioning and factory reset"
#endif

#if (RUN_MODE == RUN_MATCH) && (DEBUG_VISION_ENABLE == 1)
#error "DEBUG_VISION_ENABLE must be 0 in RUN_MATCH"
#endif

/* Recovery must not silently inherit a provisioning/reset build option. */
#if (speed_dir_debug == 1) && \
    ((defined(BTDBG_BOARD_PROVISION) && (BTDBG_BOARD_PROVISION != 0)) || \
     (defined(BTDBG_BOARD_RESET) && (BTDBG_BOARD_RESET != 0)))
#error "SpeedDir read-only recovery forbids board provisioning and factory reset"
#endif

#endif /* __DEBUG_CONFIG_H__ */