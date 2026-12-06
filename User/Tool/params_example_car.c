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
/* 增益默认值必须与 elevating.c 的编译期常量一致, 否则上位机读到的"设备值"
 * 和实际在跑的控制器对不上。位置环 = ELEVATING_POS_K*, 速度环 = ELEVATING_SPEED_K*. */
float   g_ec_lift_pos_kp      = 1.2f;    /* 位置环 Kp = ELEVATING_POS_KP */
float   g_ec_lift_pos_ki      = 0.3f;    /* 位置环 Ki = ELEVATING_POS_KI */
float   g_ec_lift_pos_kd      = 0.0f;    /* 位置环 Kd = ELEVATING_POS_KD */
float   g_ec_lift_spd_kp      = 600.0f;  /* 速度环 Kp = ELEVATING_SPEED_KP */
float   g_ec_lift_spd_ki      = 800.0f;  /* 速度环 Ki = ELEVATING_SPEED_KI */
float   g_ec_lift_spd_kd      = 0.0f;    /* 速度环 Kd = ELEVATING_SPEED_KD */
float   g_ec_lift_tol_mm      = 5.0f;    /* LIFT_ARRIVE_TOL_MM */
float   g_ec_lift_homing_duty = 25.0f;   /* 回零低速占空比 % */
float   g_ec_lift_max_mm      = 253.0f;  /* LIFT_TRAVEL_MAX_MM (只读镜像) */
uint8_t g_ec_lift_zero        = 0u;      /* 写 1 = 置零点动作(执行后自动清零) */
uint8_t g_ec_motion_state     = 0u;      /* 底盘运动状态机(只读镜像) */
float   g_ec_motion_target    = 0.0f;    /* 运动状态机目标(只读镜像) */
float   g_ec_hold_count       = 0.0f;    /* 底盘 HOLD 次数(只读镜像) */
float   g_ec_cmd_busy         = 0.0f;    /* 底盘下发忙次数(只读镜像) */
float   g_ec_task_count       = 0.0f;    /* 底盘 Task 次数(只读镜像) */
uint8_t g_ec_bd_ready         = 0u;      /* 新鲜有效 MAll 且无 PID 待提交/恢复 */
uint8_t g_ec_pid_pending      = 0u;      /* RAM 期望值待提交或重启/反馈恢复, 非 Flash ACK */
uint8_t g_ec_estop_reset      = 0u;      /* 写 1 = 解除急停锁存(执行后自动清零) */

float   g_ec_heading_kp       = 1.2f;    /* HEADING_HOLD_KP (航向环, 里程计推算) */
float   g_ec_heading_kd       = 0.0f;    /* HEADING_HOLD_KD */

/* 底盘四轮速度环跑在 AT8236 驱动板内部(主控只发 $spd 目标速度), 所以这三个值
 * 是**板内量纲**, 出厂 P0.8/I0.06/D0.5, 范围 0..1000 —— 与升降速度环的
 * 「‰占空比/rps」(Kp≈600) 完全不是一个标度, 不能照抄. */
float   g_ec_chassis_spd_kp   = 0.690f;  /* 2026-12-06 实车整定 (关 D 消除低速断续) */
float   g_ec_chassis_spd_ki   = 0.048f;
float   g_ec_chassis_spd_kd   = 0.000f;

float   g_ec_chassis_v_max    = 400.0f;  /* CHASSIS_V_MAX_MMS */
float   g_ec_chassis_w_max    = 90.0f;   /* CHASSIS_W_MAX_DPS */
float   g_ec_chassis_acc      = 600.0f;  /* CHASSIS_ACC_MMS2 */
float   g_ec_pos_tol_mm       = 5.0f;    /* CHASSIS_POS_TOL_MM */
float   g_ec_pos_lag_s        = 0.06f;   /* CMOTION_LAG_S */

float   g_ec_servo_min_deg    = 45.0f;   /* 180° 舵机: 向下极限(90°-45°) */
float   g_ec_servo_max_deg    = 135.0f;  /* 180° 舵机: 向上极限(90°+45°) */

float   g_ec_wheel_dia_mm     = 80.0f;   /* WHEEL_DIAMETER_MM */
float   g_ec_gear_ratio       = 90.0f;   /* 减速比 */

uint8_t g_ec_fb_guard_en      = 1u;       /* 无编码器反馈 300ms 保护: 默认开 */
uint8_t g_ec_wheel_map_id     = 0u;       /* 协议 §2: 0={3,2,0,1}(实车), 1={0,1,2,3} */

/*------------------------------------------------------------------------------
 * 参数表 (>=15 项; 与 caps / 动作回调对应)
 *
 * persist 语义: BTDBG_RAM 运行期可变但不落 flash; BTDBG_RO 只读诊断量.
 * wmask: 允许写入的设备状态掩码 (BTDBG_W_ANY / BTDBG_W_IDLE_RUN / BTDBG_W_IDLE ...).
 *------------------------------------------------------------------------------*/
const btdbg_param_t g_example_car_params[] = {
    /* --- 升降位置环 (协议 §5: LIFT_POS_*) --- */
    BTDBG_PARAM("LIFT_POS_KP",     g_ec_lift_pos_kp,      BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   50.0f),
    BTDBG_PARAM("LIFT_POS_KI",     g_ec_lift_pos_ki,      BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   10.0f),
    BTDBG_PARAM("LIFT_POS_KD",     g_ec_lift_pos_kd,      BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   10.0f),

    /* --- 升降速度环 (协议 §5: LIFT_SPD_*)
     * 注意: 本车速度环用的是"‰占空比 / rps"的原始量纲(Kp≈600), 不是归一化增益,
     * 所以范围放宽到 0..5000, 与协议 §5 写的 0..50 不一致 —— 见移植报告偏差表. */
    BTDBG_PARAM("LIFT_SPD_KP",     g_ec_lift_spd_kp,      BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f, 5000.0f),
    BTDBG_PARAM("LIFT_SPD_KI",     g_ec_lift_spd_ki,      BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f, 5000.0f),
    BTDBG_PARAM("LIFT_SPD_KD",     g_ec_lift_spd_kd,      BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,  100.0f),
    BTDBG_PARAM("LIFT_TOL_MM",     g_ec_lift_tol_mm,      BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.5f,   30.0f),
    BTDBG_PARAM("LIFT_HOMING_DUTY", g_ec_lift_homing_duty, BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,   0.0f,   100.0f),
    BTDBG_PARAM("LIFT_MAX_MM",     g_ec_lift_max_mm,      BTDBG_F32, BTDBG_RO,  BTDBG_W_ANY,      0.0f,   500.0f),

    /* 动作型参数: 写 1 -> 把当前位置设为零点(不动作), 执行后固件自动清回 0.
     * 用于"手动把平台放到机械最低后重新对零"(上电零点只会取一次). */
    BTDBG_PARAM("LIFT_ZERO",       g_ec_lift_zero,        BTDBG_U8,  BTDBG_RAM, BTDBG_W_IDLE,     0.0f,   1.0f),

    /* 只读诊断: 底盘运动状态机 (0 IDLE / 1 RUN / 2 DONE / 3 TIMEOUT / 4 FAULT).
     * 用于排查"指令被接受但不动/不停"时状态机到底在哪一步. */
    BTDBG_PARAM("MOTION_STATE",    g_ec_motion_state,     BTDBG_U8,  BTDBG_RO,  BTDBG_W_ANY,      0.0f,   5.0f),
    BTDBG_PARAM("MOTION_TARGET",   g_ec_motion_target,    BTDBG_F32, BTDBG_RO,  BTDBG_W_ANY,  -10000.0f, 10000.0f),
    BTDBG_PARAM("HOLD_COUNT",      g_ec_hold_count,       BTDBG_F32, BTDBG_RO,  BTDBG_W_ANY,      0.0f, 1e9f),
    BTDBG_PARAM("CMD_BUSY",        g_ec_cmd_busy,         BTDBG_F32, BTDBG_RO,  BTDBG_W_ANY,      0.0f, 1e9f),
    BTDBG_PARAM("TASK_COUNT",      g_ec_task_count,       BTDBG_F32, BTDBG_RO,  BTDBG_W_ANY,      0.0f, 1e9f),
    BTDBG_PARAM("BD_READY",        g_ec_bd_ready,         BTDBG_U8,  BTDBG_RO,  BTDBG_W_ANY,      0.0f, 1.0f),
    BTDBG_PARAM("PID_PENDING",     g_ec_pid_pending,      BTDBG_U8,  BTDBG_RO,  BTDBG_W_ANY,      0.0f, 1.0f),

    /* 动作型参数: 写 1 -> 显式解除急停/故障锁存(执行后自动清回 0).
     * 安全设计: 急停锁存只能由操作员显式复位, 发运动指令**不会**顺带解除. */
    BTDBG_PARAM("ESTOP_RESET",     g_ec_estop_reset,      BTDBG_U8,  BTDBG_RAM,
                (BTDBG_W_IDLE | BTDBG_W(BTDBG_ST_FAULT)), 0.0f, 1.0f),

    /* --- 无陀螺仪航向保持 --- */
    BTDBG_PARAM("HEADING_KP",      g_ec_heading_kp,       BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   10.0f),
    BTDBG_PARAM("HEADING_KD",      g_ec_heading_kd,       BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,      0.0f,   5.0f),

    /* --- 底盘速度/加速度限制 --- */
    BTDBG_PARAM("CHASSIS_V_MAX",   g_ec_chassis_v_max,    BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     0.0f,   1000.0f),
    BTDBG_PARAM("CHASSIS_W_MAX",   g_ec_chassis_w_max,    BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     0.0f,   360.0f),
    BTDBG_PARAM("CHASSIS_ACC",     g_ec_chassis_acc,      BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     0.0f,   5000.0f),
    BTDBG_PARAM("CHASSIS_POS_TOL", g_ec_pos_tol_mm,       BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     0.5f,     50.0f),
    BTDBG_PARAM("CHASSIS_POS_LAG", g_ec_pos_lag_s,        BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     0.0f,      0.5f),

    /* 底盘四轮速度环(AT8236 板内 PID). 写入会让驱动板重启一次并停转,
     * 所以限 W_IDLE; 量纲是板内的 0..1000.
     * 本车基线 0.690/0.048/0.000 (出厂 0.8/0.06/0.5; 关 D 后低速不再断续). */
    BTDBG_PARAM("CHASSIS_SPD_KP",  g_ec_chassis_spd_kp,   BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     0.0f,   1000.0f),
    BTDBG_PARAM("CHASSIS_SPD_KI",  g_ec_chassis_spd_ki,   BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     0.0f,   1000.0f),
    BTDBG_PARAM("CHASSIS_SPD_KD",  g_ec_chassis_spd_kd,   BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     0.0f,   1000.0f),

    /* --- 铲斗舵机安全限位 --- */
    BTDBG_PARAM("SERVO_MIN_DEG",   g_ec_servo_min_deg,    BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,    0.0f,   270.0f),
    BTDBG_PARAM("SERVO_MAX_DEG",   g_ec_servo_max_deg,    BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,    0.0f,   270.0f),

    /* --- 机械常数 --- */
    BTDBG_PARAM("WHEEL_DIA_MM",    g_ec_wheel_dia_mm,     BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     1.0f,   200.0f),
    BTDBG_PARAM("GEAR_RATIO",      g_ec_gear_ratio,       BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE,     1.0f,   1000.0f),

    /* --- 诊断 / 保护开关 --- */
    BTDBG_PARAM("FB_GUARD_EN",     g_ec_fb_guard_en,      BTDBG_U8,  BTDBG_RAM, BTDBG_W_IDLE,    0.0f,   1.0f),
    /* 轮序映射编号: 纯诊断量, 不可持久化 -> CMD_SAVE 命中本项必须回 3 (NotPersistable) */
    BTDBG_PARAM("WHEEL_MAP_ID",    g_ec_wheel_map_id,     BTDBG_U8,  BTDBG_RO,  BTDBG_W_ANY,      0.0f,   255.0f),
};

const uint16_t g_example_car_param_count =
    (uint16_t)(sizeof(g_example_car_params) / sizeof(g_example_car_params[0]));
