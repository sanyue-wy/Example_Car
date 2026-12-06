/*
 * params_example_car.h - Example_Car v1.3 参数表 (btdbg_core, 协议 0x0103)
 *
 * 与上位机 bt-debug-visualizer 的 car_primary.json 一一对应: 改这里必须同步改
 * 上位机 (ID / 类型 / 范围 / wmask 必须一致), 否则 SET 会被核心按范围拒绝.
 *
 * @note 命名隔离: 旧 User/Device/Tool/bt_vision/params_car.c 仍在本轮构建中
 *       (Wave 2 才删除), 它占用 g_pos_kp / g_spd_kp / g_yaw_kp 等全局名.
 *       本文件一律用 g_ec_ 前缀, 避免同名冲突.
 *
 * @note 单位统一 (protocol-v1.3.md §1): 线上只用 mm / mm/s / mm/s2 / deg / deg/s / ms / %.
 *
 * @note 本文件是 Teammate-3 独占文件.
 */
#ifndef PARAMS_EXAMPLE_CAR_H
#define PARAMS_EXAMPLE_CAR_H

#include <stdint.h>
#include "btdbg_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/*------------------------------------------------------------------------------
 * 参数变量 (控制层读写这些变量; 上位机 SET 后立即生效)
 *------------------------------------------------------------------------------*/
/* 升降位置环 */
extern float   g_ec_lift_pos_kp;      /* 位置环 Kp */
extern float   g_ec_lift_pos_ki;      /* 位置环 Ki */
extern float   g_ec_lift_pos_kd;      /* 位置环 Kd */
extern float   g_ec_lift_spd_kp;      /* 速度环 Kp */
extern float   g_ec_lift_spd_ki;      /* 速度环 Ki */
extern float   g_ec_lift_spd_kd;      /* 速度环 Kd */
extern float   g_ec_lift_tol_mm;      /* 到位容差 mm */
extern float   g_ec_lift_homing_duty; /* 回零低速占空比 (0..100 %) */
extern float   g_ec_lift_max_mm;      /* 行程上限 mm (只读镜像) */
extern uint8_t g_ec_lift_zero;        /* 写 1 = 把当前位置设为零点(执行后自动回 0) */
extern uint8_t g_ec_motion_state;     /* 底盘运动状态机(只读诊断): 0 IDLE/1 RUN/2 DONE/3 TIMEOUT/4 FAULT */
extern float   g_ec_motion_target;    /* 运动状态机最近一次的目标距离/角度(只读诊断) */
extern float   g_ec_hold_count;       /* 底盘进入 HOLD 的次数(只读诊断) */
extern float   g_ec_cmd_busy;         /* 底盘下发失败/忙的次数(只读诊断) */
extern float   g_ec_task_count;       /* Chassis_Task 调用次数(只读诊断) */
extern uint8_t g_ec_bd_ready;         /* RO: 300ms 内有效 MAll 且无 PID pending */
extern uint8_t g_ec_pid_pending;      /* RO: dirty/重启/恢复未完成, 不等于 Flash ACK */
extern uint8_t g_ec_estop_reset;      /* 写 1 = 显式解除急停锁存(执行后自动回 0) */

/* 无陀螺仪航向保持 (编码器里程计推算) */
extern float   g_ec_heading_kp;       /* 航向环 Kp */
extern float   g_ec_heading_kd;       /* 航向环 Kd */

/* 底盘速度/加速度限制 */
extern float   g_ec_chassis_spd_kp;   /* 底盘驱动板速度环 Kp (板内量纲) */
extern float   g_ec_chassis_spd_ki;   /* 底盘驱动板速度环 Ki */
extern float   g_ec_chassis_spd_kd;   /* 底盘驱动板速度环 Kd */

extern float   g_ec_chassis_v_max;    /* 线速度上限 mm/s */
extern float   g_ec_chassis_w_max;    /* 角速度上限 deg/s */
extern float   g_ec_chassis_acc;      /* 加速度限制 mm/s2 */
extern float   g_ec_pos_tol_mm;       /* 定距到位容差 mm */
extern float   g_ec_pos_lag_s;        /* 指令滞后补偿 s */

/* 铲斗舵机安全限位 */
extern float   g_ec_servo_min_deg;    /* 安全下限 deg */
extern float   g_ec_servo_max_deg;    /* 安全上限 deg */

/* 机械常数 */
extern float   g_ec_wheel_dia_mm;     /* 轮径 mm */
extern float   g_ec_gear_ratio;       /* 减速比 */

/* 诊断 / 保护开关 */
extern uint8_t g_ec_fb_guard_en;      /* 无编码器反馈 300ms 保护使能 */
extern uint8_t g_ec_wheel_map_id;     /* 轮序映射编号 (只读诊断, 不可持久化) */

/*------------------------------------------------------------------------------
 * 参数表
 *------------------------------------------------------------------------------*/
extern const btdbg_param_t g_example_car_params[];
extern const uint16_t      g_example_car_param_count;

#ifdef __cplusplus
}
#endif

#endif /* PARAMS_EXAMPLE_CAR_H */
