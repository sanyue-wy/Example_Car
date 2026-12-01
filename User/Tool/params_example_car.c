/*
 * params_example_car.c - Example_Car v1.3 参数表实现 (btdbg_core, 协议 0x0103)
 *
 * 初始值镜像 User/APP/app_config.h 的实测基线 (LIFT_* / 轮径 / 减速比 ...),
 * 运行期由上位机 SET 覆盖. 这里用字面量而非引用 app_config.h, 以保持本编译单元
 * 零 STM32/APP 依赖 (宿主桩测试可直接编译).
 *
 * @note 命名隔离见 params_example_car.h 顶部说明 (g_ec_ 前缀).
 * @note 本文件是 Teammate-3 独占文件.
 */
#include "params_example_car.h"

/*------------------------------------------------------------------------------
 * 初始值 (对齐 app_config.h; 仅注释标注来源, 不 include 以避免宿主依赖)
 *------------------------------------------------------------------------------*/
float   g_ec_lift_kp          = 2.4f;    /* 位置环 Kp */
float   g_ec_lift_ki          = 0.0f;    /* 位置环 Ki */
float   g_ec_lift_kd          = 0.1f;    /* 位置环 Kd */
float   g_ec_lift_tol_mm      = 5.0f;    /* LIFT_ARRIVE_TOL_MM */
float   g_ec_lift_homing_duty = 25.0f;   /* 回零低速占空比 % */
float   g_ec_lift_max_mm      = 200.0f;  /* LIFT_TRAVEL_MAX_MM (只读镜像) */

float   g_ec_heading_kp       = 1.0f;    /* 航向环 Kp (里程计推算) */
float   g_ec_heading_kd       = 0.05f;   /* 航向环 Kd */

float   g_ec_chassis_v_max    = 300.0f;  /* 12V 空载 ~0.30 m/s */
float   g_ec_chassis_w_max    = 120.0f;  /* 原地转上限 deg/s */
float   g_ec_chassis_acc      = 600.0f;  /* 加速度限制 mm/s2 */

float   g_ec_servo_min_deg    = 0.0f;    /* 铲斗安全下限 */
float   g_ec_servo_max_deg    = 270.0f;  /* 铲斗安全上限 */

float   g_ec_wheel_dia_mm     = 67.0f;   /* WHEEL_DIAMETER_MM */
float   g_ec_gear_ratio       = 103.0f;  /* 减速比 */

uint8_t g_ec_fb_guard_en      = 1u;       /* 无编码器反馈 300ms 保护: 默认开 */
uint8_t g_ec_wheel_map_id     = 1u;       /* {3,2,0,1} 版映射 (只读诊断) */

/*------------------------------------------------------------------------------
 * 参数表 (>=15 项; 与 caps / 动作回调对应)
 *
 * persist 语义: BTDBG_RAM 运行期可变但不落 flash; BTDBG_RO 只读诊断量.
 * wmask: 允许写入的设备状态掩码 (BTDBG_W_ANY / BTDBG_W_IDLE_RUN / BTDBG_W_IDLE ...).
 *------------------------------------------------------------------------------*/
const btdbg_param_t g_example_car_params[] = {
    /* --- 升降位置环 --- */
    BTDBG_PARAM("LIFT_KP",         g_ec_lift_kp,          BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   50.0f),
    BTDBG_PARAM("LIFT_KI",         g_ec_lift_ki,          BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   20.0f),
    BTDBG_PARAM("LIFT_KD",         g_ec_lift_kd,          BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   20.0f),
    BTDBG_PARAM("LIFT_TOL_MM",     g_ec_lift_tol_mm,      BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.5f,   30.0f),
    BTDBG_PARAM("LIFT_HOMING_DUTY", g_ec_lift_homing_duty, BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,   0.0f,   100.0f),
    BTDBG_PARAM("LIFT_MAX_MM",     g_ec_lift_max_mm,      BTDBG_F32, BTDBG_RO,  BTDBG_W_ANY,      0.0f,   500.0f),

    /* --- 无陀螺仪航向保持 --- */
    BTDBG_PARAM("HEADING_KP",      g_ec_heading_kp,       BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   10.0f),
    BTDBG_PARAM("HEADING_KD",      g_ec_heading_kd,       BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   5.0f),

    /* --- 底盘速度/加速度限制 --- */
    BTDBG_PARAM("CHASSIS_V_MAX",   g_ec_chassis_v_max,    BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     0.0f,   1000.0f),
    BTDBG_PARAM("CHASSIS_W_MAX",   g_ec_chassis_w_max,    BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     0.0f,   360.0f),
    BTDBG_PARAM("CHASSIS_ACC",     g_ec_chassis_acc,      BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     0.0f,   5000.0f),

    /* --- 铲斗舵机安全限位 --- */
    BTDBG_PARAM("SERVO_MIN_DEG",   g_ec_servo_min_deg,    BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   270.0f),
    BTDBG_PARAM("SERVO_MAX_DEG",   g_ec_servo_max_deg,    BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   270.0f),

    /* --- 机械常数 --- */
    BTDBG_PARAM("WHEEL_DIA_MM",    g_ec_wheel_dia_mm,     BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     1.0f,   200.0f),
    BTDBG_PARAM("GEAR_RATIO",      g_ec_gear_ratio,       BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     1.0f,   1000.0f),

    /* --- 诊断 / 保护开关 --- */
    BTDBG_PARAM("FB_GUARD_EN",     g_ec_fb_guard_en,      BTDBG_U8,  BTDBG_RAM, BTDBG_W_ANY,      0.0f,   1.0f),
    /* 轮序映射编号: 纯诊断量, 不可持久化 -> CMD_SAVE 命中本项必须回 3 (NotPersistable) */
    BTDBG_PARAM("WHEEL_MAP_ID",    g_ec_wheel_map_id,     BTDBG_U8,  BTDBG_RO,  BTDBG_W_ANY,      0.0f,   255.0f),
};

const uint16_t g_example_car_param_count =
    (uint16_t)(sizeof(g_example_car_params) / sizeof(g_example_car_params[0]));
