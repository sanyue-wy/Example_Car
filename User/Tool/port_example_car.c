/*
 * port_example_car.c - Example_Car 对 btdbg v1.3 核心的移植层实现
 *
 * 职责:
 *   1. 提供 BtDbg_HalOps_t  (USART1 异步整帧发送 + HAL_GetTick);
 *   2. 提供 BtDbg_AppHooks_t (0x31 ESTOP / 0x32 MOTOR / 0x33 SERVO / 0x34 CHASSIS);
 *   3. 填 BtDbg_Config_t 并调 BtDbg_Init;
 *   4. 提供本地物理急停 / 故障上报入口给 APP 层 (app.c / debug_vision.c).
 *
 * 接入 (protocol-v1.3.md §3):
 *   - 非阻塞: 所有动作回调只下发目标, 由各模块 Task 完成实际输出, 严禁 HAL_Delay;
 *   - timeout_ms: 设备端动作最长持续时间, 到时自动停机并 BtDbg_NotifyMotionDone();
 *   - 越界回 1(OutOfRange), 未支持的指令/模式回 2(UnsupportedParam) 或 8(UnknownCmd).
 *
 * 本文件是"唯一允许包裹 #if (DEBUG_VISION_ENABLE == 1) 的文件之一":
 *   - 核心接入 (HalOps/AppHooks/Init/Run/遥测钩子) 仅在 DEBUG_VISION_ENABLE==1 编译;
 *   - 本地急停 / 故障上报 / NotifyMotionDone 始终编译 (强符号覆盖 wave0 弱桩),
 *     且核心未初始化时只做硬件停机, 不触碰协议栈 -> RUN_DEBUG 下物理急停永远有效.
 *
 * 本文件是 Teammate-3 独占文件.
 */
#include "port_example_car.h"
#include "params_example_car.h"

#include <string.h>

#if defined(PORT_HOST_TEST)
/* 宿主桩测试: 用最小 shim 替换全部 STM32/业务头 (见 tests/host/stubs/). */
#include "port_host_shim.h"
#else
#include "debug_config.h"       /* DEBUG_VISION_ENABLE */
#include "chassis_map.h"        /* CHASSIS_WHEEL_MAP */
#include "app.h"                /* App_GetBoard */
#include "chassis_motion.h"     /* ChassisMotion_* */
#include "lift.h"               /* Lift_* */
#include "bucket.h"             /* Bucket_* */
#include "dc_motor.h"           /* DC_Motor_* */
#include "at8236.h"             /* AT8236_SetSpeedArray / SetPwmArray / Stop */
#include "drv_uart.h"           /* uart1_port */
#include "main.h"               /* HAL_GetTick */
#endif

/*==============================================================================
 * 与并发 worktree 的契约 (签名锁定)
 *   DrvUart1_WriteFrameAsync - Teammate-2 (uart-async) 提供强实现.
 *   C 允许与 drv_uart.h 的同名声明重复 (类型一致).
 *============================================================================*/
extern bool DrvUart1_WriteFrameAsync(const uint8_t *frame, uint16_t len, bool is_priority);

/*==============================================================================
 * 运行期状态 (急停/故障入口与核心接入共用, 故放在 gate 之外)
 *============================================================================*/
static uint8_t  s_core_inited = 0u;          /* BtDbg_Init 是否已调用 */
static uint8_t  s_motion_active = 0u;        /* 有需要跟踪终态或 timeout 的动作在跑 */
/* 收到无法解析的帧导致的停车必须锁存: 否则 port_retry_single / port_service_board
 * 会在下一次 tick 把目标重新发出去, 等于停车失败。只有新的合法动作指令才清。 */
static uint8_t  s_garbage_stop = 0u;
/* 已上报过 FAULT/急停锁存: 此时不得再用 IDLE+0x07 覆盖, 否则上位机会把故障
 * 状态降级成空闲, 锁存条消失。由 ESTOP_RESET 显式解除。 */
static uint8_t  s_fault_latched = 0u;
static uint8_t  s_motion_is_chassis = 0u;    /* 当前动作是否由底盘轮驱动(FB 守卫只对底盘有效) */
static uint8_t  s_motion_is_cmotion = 0u;    /* 当前动作是否由 ChassisMotion 状态机管理 */
#if (DEBUG_VISION_ENABLE == 1)
static uint8_t  s_motion_has_deadline = 0u;  /* 仅 s_motion_active 为真时读取 */
static uint32_t s_motion_deadline_ms = 0u;
#endif

/* 最近一次 0x32 的目标电机/模式/目标值 —— 0x11 单电机波形通道跟随它。
 * 协议 §4: 0x11 在"激活 0x32 时"上报, 语义就是"当前被控的那台电机". */
static uint8_t  s_last_motor_id     = 0xFFu;  /* 0xFF = 还没收到过 0x32 */
static uint8_t  s_last_motor_mode   = 0u;
static float    s_last_motor_target = 0.0f;

void PortExampleCar_GetLastMotorCmd(uint8_t *id, uint8_t *mode, float *target)
{
    if (id != NULL)     { *id = s_last_motor_id; }
    if (mode != NULL)   { *mode = s_last_motor_mode; }
    if (target != NULL) { *target = s_last_motor_target; }
}

#if (DEBUG_VISION_ENABLE == 1)
/* 定义在下方, 供 port_on_motor_ctrl / port_on_chassis_move 提前使用 */
static uint8_t port_ensure_chassis_enabled(void);
#endif

/* 外控只抑制 Chassis 的普通周期输出, Task 的反馈/里程/停车必须继续运行。 */
static uint8_t s_single_wheel_active = 0u;
#if (DEBUG_VISION_ENABLE == 1)
static int16_t s_single_targets[AT8236_MOTOR_NUM];
static uint8_t s_single_mode;
static uint32_t s_single_last_tx_ms;
static uint8_t s_pid_dirty;
static uint8_t s_pid_recovering;
static uint8_t s_pid_hold_requested;
static uint32_t s_pid_edit_ms;
static uint32_t s_pid_sent_ms;
static uint8_t s_upload_retry_pending;
static uint8_t s_upload_attempted;
static uint32_t s_upload_last_ms;
#define PORT_TOTAL_FRESH_MS 300u
#define PORT_PID_QUIET_MS 100u
#define PORT_PID_BOOT_MS 600u

static uint8_t port_pid_pending(void)
{
    return (uint8_t)(s_pid_dirty || s_pid_recovering);
}

static uint8_t port_board_ready(uint32_t now)
{
    return (uint8_t)(!port_pid_pending() &&
        AT8236_HasFreshTotals(App_GetBoard(), now, PORT_TOTAL_FRESH_MS));
}
#endif

bool PortExampleCar_SingleWheelActive(void)
{
    return (s_single_wheel_active != 0u);
}

/* 硬件停机: 非阻塞, 用于故障/显式急停/watchdog. */
static void port_hw_stop(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ChassisMotion_Hold();          /* 底盘立即 hold */
    DC_Motor_EmergencyStopAll();   /* 全部执行器紧急停止并锁存 */
    /* 急停最终一定要落一帧 $pwm:0: 这块板子零目标闭环可能压不住轮子。
       必须放在 EmergencyStopAll 之后, 否则 SetEnabled(0) 内部的 Hold 会清掉它。 */
    (void)Chassis_BrakeAndCoast((Chassis_Object *)App_GetChassis());
    Lift_Stop();                   /* 升降输出 0 */
    Bucket_Disarm();               /* 停止舵机 PWM 输出 */
    s_single_wheel_active = 0u;
    s_motion_active = 0u;
    s_motion_is_chassis = 0u;
    s_motion_is_cmotion = 0u;

    /* hold_pending 由 5ms Chassis_Task 独占发送, BUSY 时保留到下一拍重试。 */
    __set_PRIMASK(primask);
}

#if (DEBUG_VISION_ENABLE == 1)
/* 普通动作超时停车: 停止各运动模块, 但不锁存全车急停故障. */
static void port_soft_stop(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ChassisMotion_Hold();          /* 无斜坡, 可靠排入下一拍零速; 不锁存急停 */
    /* 单轮调试/动作结束时同样追加 $pwm:0, 避免 $spd:0 压不住时轮子继续转 */
    (void)Chassis_BrakeAndCoast((Chassis_Object *)App_GetChassis());
    Lift_Stop();
    s_single_wheel_active = 0u;
    s_motion_active = 0u;
    s_motion_is_chassis = 0u;
    s_motion_is_cmotion = 0u;
    __set_PRIMASK(primask);
}
#endif

#if (DEBUG_VISION_ENABLE == 1)
/*==============================================================================
 * 核心接入 (仅在可视化调试态编译)
 *============================================================================*/
#define PORT_EXAMPLE_CAR_FW_VER   0x0001u
#define PORT_MODEL_STR            "example_car_warman39"

/* 声明能力位 (bit3..6); bit0..2 由核心按回调非 NULL 自动推导.
 * CAP_CHASSIS_DIFF(0x08) | CAP_LIFT_AXIS(0x40) -> 与回调一起得 caps=0x4F (无陀螺仪). */
/* ESTOP(0x01) | MOTOR_CTRL(0x02) | SERVO_CTRL(0x04) | CHASSIS_DIFF(0x08) | LIFT(0x40)
 * 上位机按 HELLO caps 失败关闭: 少报任何一位, 对应动作指令会被直接拒发. */
#define PORT_CAPS_MASK            0x4Fu

/* 越界/限幅常量 */
#define PORT_WHEEL_SPEED_MAX_MMS  1000.0f   /* 单轮速度上限 mm/s (驱动板 ±1000) */
#define PORT_OPENLOOP_PCT_MAX     100.0f    /* 开环指令 ±100% */
#define PORT_AT8236_PWM_SCALE     10.0f     /* % -> 驱动板 PWM 千分比 */
#define PORT_LIFT_ID              4u        /* motor_id==4 为升降 */

/* 逻辑轮 -> 驱动板物理通道 */
static const uint8_t s_wheel_map[CHASSIS_MOTOR_NUM] = CHASSIS_WHEEL_MAP;

/* ---- UID ---- */
#if defined(PORT_HOST_TEST)
static void port_read_uid(uint8_t uid[12])
{
    memset(uid, 0, 12);
}
#else
static void port_read_uid(uint8_t uid[12])
{
    const uint32_t *base = (const uint32_t *)0x1FFFF7E8u;  /* STM32F1 96bit UID */
    uint8_t i;
    for (i = 0u; i < 3u; i++)
    {
        uint32_t w = base[i];
        uid[i * 4u + 0u] = (uint8_t)(w);
        uid[i * 4u + 1u] = (uint8_t)(w >> 8);
        uid[i * 4u + 2u] = (uint8_t)(w >> 16);
        uid[i * 4u + 3u] = (uint8_t)(w >> 24);
    }
}
#endif

/* ---- 动作辅助 ---- */
static uint8_t port_map_cmotion_result(uint8_t rc)
{
    /* ChassisMotion_*: 0 接受 / 1 参数 / 2 上一动作未结束 */
    if (rc == 0u) { return BTDBG_OK; }
    if (rc == 1u) { return BTDBG_E_RANGE; }
    if (rc == 2u) { return BTDBG_IN_PROGRESS; }
    return BTDBG_E_UNSUPPORTED;
}

static void port_arm_motion_timeout(uint32_t now_ms, uint16_t timeout_ms,
                                    uint8_t is_chassis, uint8_t is_cmotion)
{
    if (timeout_ms == 0u)
    {
        if (is_cmotion != 0u)
        {
            /* 运动层使用默认 timeout: 仍跟踪终态与反馈, 仅禁用端口 deadline. */
            s_motion_active = 1u;
            s_motion_is_chassis = is_chassis;
            s_motion_is_cmotion = 1u;
            s_motion_has_deadline = 0u;
        }
        else
        {
            /* 非 ChassisMotion 保持原行为, 由停止指令或核心看门狗兜底. */
            s_motion_active = 0u;
            s_motion_is_chassis = 0u;
            s_motion_is_cmotion = 0u;
            s_motion_has_deadline = 0u;
        }
    }
    else
    {
        s_motion_active     = 1u;
        /* FB 守卫累加的是 4 路底盘编码器, 只有底盘动作才可能让它增长;
         * 升降/舵机动作必须置 0, 否则 "到位保持不动" 会被误判成 0x10 无反馈. */
        s_motion_is_chassis = is_chassis;
        s_motion_is_cmotion = is_cmotion;
        s_motion_has_deadline = 1u;
        s_motion_deadline_ms = now_ms + (uint32_t)timeout_ms;
    }
}

/* ---- 0x31 ESTOP ---- */
static uint8_t port_on_estop(void)
{
    port_hw_stop();
    return BTDBG_OK;
}

/* ---- 0x32 MOTOR_CTRL ----
 * motor_id 0..3 = 逻辑轮 (左前/左后/右前/右后), 4 = 升降.
 * @note 单轮指令直接经 AT8236 板对象按物理通道下发 (对应 single_motor 自检场景):
 *       未指定的通道下发 0, 因此是"单电机测试"语义, 非同时多轮控制. */
static uint8_t port_on_motor_ctrl(uint8_t motor_id, uint8_t mode,
                                  float target, uint16_t timeout_ms)
{
    if (mode != 0u) { s_garbage_stop = 0u; }   /* 只有新的合法动作指令才解除锁存 */
    if (motor_id <= 3u)
    {
        struct AT8236_Object *board = App_GetBoard();
        int16_t arr[AT8236_MOTOR_NUM];
        uint8_t phys;

        memset(arr, 0, sizeof(arr));
        phys = s_wheel_map[motor_id];   /* 逻辑轮 -> 物理通道 */

        if ((mode == 0u) || (((mode == 1u) || (mode == 3u)) && target == 0.0f))
        {
            port_soft_stop(); /* 不依赖 ready; 所有停车统一 pending HOLD */
            s_last_motor_id     = motor_id;
            s_last_motor_mode   = mode;
            s_last_motor_target = 0.0f;   /* 让 0x11 的目标线同步归零 */
            BtDbg_NotifyMotionDone();
            return BTDBG_OK;
        }
        if (board == NULL) { return BTDBG_E_STATE; }
        switch (mode)
        {
        case 1u:
            if ((target < -PORT_WHEEL_SPEED_MAX_MMS) ||
                (target > PORT_WHEEL_SPEED_MAX_MMS)) { return BTDBG_E_RANGE; }
            /* 与底盘 0x34 使用同一套逐轮换向: 逻辑轮 invert_mask 决定符号。
               以前这里统一取反, 导致"正=向前"在单轮和底盘两条路径上不一致。 */
            arr[phys] = (int16_t)(((CHASSIS_INVERT_MASK >> motor_id) & 0x1U) ?
                                  -target : target);
            break;
        case 3u:
            if ((target < -PORT_OPENLOOP_PCT_MAX) ||
                (target > PORT_OPENLOOP_PCT_MAX)) { return BTDBG_E_RANGE; }
            arr[phys] = (int16_t)(target * PORT_AT8236_PWM_SCALE);
            break;
        default: return BTDBG_E_RANGE;
        }
        {
            uint32_t primask = __get_PRIMASK();
            uint8_t result;
            const Chassis_Object *chassis;
            __disable_irq();
            chassis = App_GetChassis();
            if (DC_Motor_IsEmergencyStopped()) { result = BTDBG_E_STATE; }
            else if (port_pid_pending() || ChassisMotion_GetState() == CMOTION_RUN ||
                     (chassis != NULL && (chassis->hold_pending || chassis->coast_pending)))
            { result = BTDBG_E_BUSY; }
            else if (!port_board_ready(HAL_GetTick())) { result = BTDBG_E_STATE; }
            else
            {
                result = (mode == 1u) ? AT8236_SetSpeedArray(board, arr) :
                                       AT8236_SetPwmArray(board, arr);
                if (result == 0u)
                {
                    DC_Motor_Enable(DC_MOTOR_FL, true);
                    Chassis_SetExternalControl((Chassis_Object *)chassis, 1u);
                    memcpy(s_single_targets, arr, sizeof(arr));
                    s_single_mode = mode;
                    s_single_last_tx_ms = HAL_GetTick();
                    s_single_wheel_active = 1u;
                    s_last_motor_id = motor_id;
                    s_last_motor_mode = mode;
                    s_last_motor_target = target;
                    port_arm_motion_timeout(HAL_GetTick(), timeout_ms, 1u, 0u);
                    /* timeout=0 仅关闭 deadline, 不关闭反馈守卫/外控跟踪。 */
                    s_motion_active = 1u;
                    s_motion_is_chassis = 1u;
                }
                else { result = (result == AT8236_ERR_BUSY) ? BTDBG_E_BUSY : BTDBG_E_STATE; }
            }
            __set_PRIMASK(primask);
            return result;
        }
    }
    else if (motor_id == PORT_LIFT_ID)
    {
        s_last_motor_id = motor_id;
        s_last_motor_mode = mode;
        s_last_motor_target = target;
        switch (mode)
        {
        case 0u:   /* 停 */
            Lift_Stop();
            s_motion_active = 0u;
            s_motion_is_chassis = 0u;
            s_motion_is_cmotion = 0u;
            BtDbg_NotifyMotionDone();
            return BTDBG_OK;

        case 2u:   /* 位置 mm */
            switch (Lift_SetHeight(target))
            {
            case 0u: port_arm_motion_timeout(HAL_GetTick(), timeout_ms, 0u, 0u); return BTDBG_OK;
            case 1u: return BTDBG_E_RANGE;      /* 越过软限位 */
            default: return BTDBG_E_STATE;
            }

        case 1u:   /* 速度 mm/s: 台架整定速度环用 (正=向上) */
        {
            uint8_t rc = Lift_SetSpeedMmS(target);

            if (rc == 0u)
            {
                port_arm_motion_timeout(HAL_GetTick(), timeout_ms, 0u, 0u);
                return BTDBG_OK;
            }
            return (rc == 1u) ? BTDBG_E_STATE : BTDBG_E_RANGE;
        }

        case 3u:   /* 开环 %: 本车升降未提供开环接口 */
        default:
            return BTDBG_E_UNSUPPORTED;
        }
    }

    return BTDBG_E_RANGE;   /* motor_id 越界 */
}

/* ---- 0x33 SERVO_CTRL (servo_id 0 = 铲斗舵机) ---- */
static uint8_t port_on_servo_ctrl(uint8_t servo_id, float angle_deg,
                                  uint16_t duration_ms, float *clamped_deg)
{
    float lo = g_ec_servo_min_deg;
    float hi = g_ec_servo_max_deg;
    float a  = angle_deg;

    (void)duration_ms;   /* 铲斗舵机由 Bucket 模块按固定速度插值 */

    if (servo_id != 0u)
    {
        return BTDBG_E_RANGE;   /* 仅 1 路舵机 */
    }
    /* 【安全取舍, 已知并接受】台架调试通道里"显式舵机指令 = 操作员意图", 因此
     * 收到 0x33 时若已 Disarm 会自动重新武装. 理由与代价:
     *   - 急停/故障会 Bucket_Disarm(), 而本通道**没有**单独的 Arm 指令, 若严格
     *     deny-by-default, 一次看门狗超时就会让舵机永久不可控, 台架无法整定;
     *   - 本通道本身已是"无鉴权动作通道"(0x32/0x33/0x34 均无授权门, 见移植报告
     *     §5.7(a)), 自动武装不改变该通道的威胁模型;
     *   - 整段代码在 #if (DEBUG_VISION_ENABLE == 1) 内, 比赛固件(Match)不编译,
     *     已用 nm 确认 Match 镜像无任何 PortExampleCar_* 符号, R11/R14/G27 不受影响.
     * 若将来要收紧, 正确做法是新增一条显式 ARM 指令, 而不是恢复 deny-by-default. */
    if (!Bucket_IsArmed())
    {
        Bucket_Arm();
    }

    if (a < lo) { a = lo; }
    if (a > hi) { a = hi; }
    if (clamped_deg != NULL) { *clamped_deg = a; }

    (void)Bucket_SetAngle((uint16_t)(a + 0.5f));
    port_arm_motion_timeout(HAL_GetTick(), duration_ms, 0u, 0u);
    return BTDBG_OK;
}

/* ---- 0x34 CHASSIS_MOVE ---- */
static uint8_t port_on_chassis_move(uint8_t mode, float value,
                                    float speed, uint16_t timeout_ms)
{
    float spd = (speed < 0.0f) ? -speed : speed;

    if (mode != 0u) { s_garbage_stop = 0u; }   /* 只有新的合法动作指令才解除锁存 */

    switch (mode)
    {
    case 0u:   /* 停车不需要 ready, 且不允许旧单轮目标复活 */
        port_soft_stop();
        BtDbg_NotifyMotionDone();
        return BTDBG_OK;

    case 1u:   /* 前后 mm */
    case 2u:   /* 原地转 deg */
    {
        uint8_t rc;
        uint32_t primask = __get_PRIMASK();
        const Chassis_Object *chassis;
        __disable_irq();
        chassis = App_GetChassis();
        if (DC_Motor_IsEmergencyStopped()) { rc = BTDBG_E_STATE; }
        else if (s_single_wheel_active)
        {
            port_soft_stop(); /* 模式切换先确保 HOLD, 上位机收到 BUSY 后重试 */
            rc = BTDBG_E_BUSY;
        }
        else if (port_pid_pending() ||
                 (chassis != NULL && (chassis->hold_pending || chassis->coast_pending)))
        { rc = BTDBG_E_BUSY; }
        else if (!port_board_ready(HAL_GetTick())) { rc = BTDBG_E_STATE; }
        else if (!port_ensure_chassis_enabled()) { rc = BTDBG_E_STATE; }
        else
        {
            rc = port_map_cmotion_result((mode == 1u) ?
                ChassisMotion_MoveStraight(value, spd, (uint32_t)timeout_ms) :
                ChassisMotion_Turn(value, spd, (uint32_t)timeout_ms));
            if (rc == BTDBG_OK)
            {
                s_single_wheel_active = 0u;
                Chassis_SetExternalControl((Chassis_Object *)chassis, 0u);
                port_arm_motion_timeout(HAL_GetTick(), timeout_ms, 1u, 1u);
            }
        }
        __set_PRIMASK(primask);
        return rc;
    }

    case 3u:   /* 横移: 差速底盘不支持 */
        return BTDBG_E_RANGE;

    default:
        return BTDBG_E_RANGE;
    }
}

/* ---- 参数保存: Wave1 未接参数 flash, 一律 NotPersistable(3) ----
 * WHEEL_MAP_ID 是纯诊断量, 按 protocol-v1.3.md §2 必须回 3. */
static uint8_t port_save_param(const btdbg_param_t *p)
{
    (void)p;
    return BTDBG_E_NOPERSIST;
}

/* ---- HalOps ---- */
static bool port_hal_write(const uint8_t *frame, uint16_t len, bool is_priority)
{
    return DrvUart1_WriteFrameAsync(frame, len, is_priority);
}
static uint32_t port_hal_tick(void)
{
    return HAL_GetTick();
}
static const BtDbg_HalOps_t s_hal = {
    port_hal_write,
    port_hal_tick,
    NULL,           /* enter_critical */
    NULL            /* exit_critical */
};

/* ---- AppHooks ---- */
static const BtDbg_AppHooks_t s_app = {
    PORT_MODEL_STR,
    PORT_CAPS_MASK,
    port_on_estop,
    port_on_motor_ctrl,
    port_on_servo_ctrl,
    port_on_chassis_move
};

/* ---- USART1 接收回调 (中断上下文): 逐字节喂核心 (ISR 安全) ---- */
void PortExampleCar_RxBytes(struct UART_PortObject *port, uint8_t *data, uint16_t size)
{
    uint16_t i;
    (void)port;
    for (i = 0u; i < size; i++)
    {
        BtDbg_RxByte(data[i]);
    }
}

/* ---- 遥测钩子 (弱桩): 由 debug_vision.c 提供强实现 ----
 * 【重要】Vision 构建里真正的发送逻辑在 User/APP/debug_vision.c 的同名强符号里,
 * 本处实现只在没有该强符号时生效。新增/修改遥测通道时必须改 debug_vision.c,
 * 改这里不会生效 —— 0x13 就因为只写在弱桩里, 整轮联调一帧都没发出去。 */
#if defined(__GNUC__)
__attribute__((weak))
#endif
/*
 * 遥测通道(与上位机 telemetry 表一致, 负载顺序不得改动):
 *   0x10 rate/2 : odom_x, odom_y, yaw_deg, measured_v, total_frames, cmd_busy, tx_drops
 *   0x11 rate   : motor_id, target, measured, output_pct, encoder_count  (仅 0x32 激活时)
 *   0x12 10Hz   : servo_cur, servo_tgt, lift_pos, lift_tgt
 *   0x13 rate   : 四轮 raw total 与速度交错 (上位机用 0x41 的 ch=0x13 收)
 * 三个计数器都按 &0xFFFFFF 截断: float 只能精确表示 24 位整数, 不截断会在
 * 长时间运行后出现跳变。
 */
void PortExampleCar_TelemetryTick(uint32_t now)
{
#if defined(PORT_HOST_TEST)
    /* 宿主 shim 只提供协议钩子所需的最小声明, 没有 Chassis_Odometry_t /
       AT8236_GetSpeedMmps 等业务接口。遥测组帧属于胶水代码, 这里保持空实现,
       协议本身的正确性由 golden frames 与端口用例覆盖。 */
    (void)now;
#else
    static uint8_t  s_half;
    static uint32_t s_12_ms;
    const Chassis_Object  *ch = App_GetChassis();
    struct AT8236_Object  *bd = App_GetBoard();
    float v[8];

    /* ---- 0x10 整车状态, 频率减半 ---- */
    if (BtDbg_TelemetryDue(0x10u))
    {
        s_half ^= 1u;
        if (s_half == 0u)
        {
            Chassis_Odometry_t odom = {0};
            const btdbg_stats_t *st = BtDbg_GetStats();

            if (ch != NULL) { Chassis_GetOdometry(ch, &odom); }
            v[0] = odom.x_mm;
            v[1] = odom.y_mm;
            v[2] = odom.yaw_deg;
            v[3] = Chassis_GetLinearMmps(ch);
            v[4] = (bd != NULL) ? (float)(bd->stats.total_frames & 0xFFFFFFu) : 0.0f;
            v[5] = (bd != NULL) ? (float)(bd->stats.tx_busy & 0xFFFFFFu) : 0.0f;
            v[6] = (st != NULL) ? (float)(st->tx_drops & 0xFFFFFFu) : 0.0f;
            BtDbg_SendTelemetry(0x10u, v, 7u);
        }
    }

    /* ---- 0x11 单电机波形: 只有 0x32 处于激活模式时才发 ---- */
    if ((s_last_motor_id <= 3u) && (s_last_motor_mode != 0u) &&
        BtDbg_TelemetryDue(0x11u))
    {
        uint8_t phys = s_wheel_map[s_last_motor_id];
        float measured = (bd != NULL) ? AT8236_GetSpeedMmps(bd, phys) : 0.0f;

        v[0] = (float)s_last_motor_id;
        v[1] = s_last_motor_target;
        v[2] = measured;
        /* output_pct: 开环模式给占空比千分比换算的百分数, 闭环模式没有直接量, 给 0 */
        v[3] = (s_last_motor_mode == 3u) ? (s_last_motor_target / 36.0f) : 0.0f;
        v[4] = (bd != NULL) ?
            (float)(AT8236_GetEncoderTotal(bd, phys) & 0xFFFFFF) : 0.0f;
        BtDbg_SendTelemetry(0x11u, v, 5u);
    }

    /* ---- 0x12 舵机/升降, 固定 10 Hz ---- */
    if (BtDbg_TelemetryDue(0x12u) && ((uint32_t)(now - s_12_ms) >= 100u))
    {
        uint16_t angle;

        s_12_ms = now;
        angle = Bucket_GetAngle();
        v[0] = (float)angle;
        /* 舵机没有独立的"目标角"读数, 目标位置即当前设定, 两列同源 */
        v[1] = (float)angle;
        v[2] = Lift_GetHeight();
        v[3] = Lift_GetTarget();
        BtDbg_SendTelemetry(0x12u, v, 4u);
    }

    /* ---- 0x13 四轮原始计数与速度交错 ---- */
    if (BtDbg_TelemetryDue(0x13u))
    {
        for (uint8_t i = 0u; i < 4u; i++)
        {
            uint8_t phys = s_wheel_map[i];
            v[2u * i] = (bd != NULL) ?
                (float)(AT8236_GetEncoderTotal(bd, phys) & 0xFFFFFF) : 0.0f;
            v[(2u * i) + 1u] = (bd != NULL) ?
                AT8236_GetSpeedMmps(bd, phys) : 0.0f;
        }
        BtDbg_SendTelemetry(0x13u, v, 8u);
    }
#endif /* !PORT_HOST_TEST */
}

/* ---- 运动中收到无法解析的帧 -> 立即停车 ----
 * 台架镜像"任何串口字节即停车"在 BLE 下不能照搬: 0x31/0x32/0x34 本身就是
 * 字节流, 逐字节停车会把自己的控制指令也打断。判据只用 rx_errors。
 *
 * 【不要用 unknown_cmds】它统计的是"帧完整但命令号不认识", 属于合法通信:
 * 上位机界面会周期性发一些本设备未实现的命令, 一旦计入就会把正常动作打断。
 * 实测: 0x34 ACK 后 0.6s 就冒出一条 0x07, 远小于 1500ms 看门狗, 就是它导致的。 */
static void port_garbage_guard(void)
{
    static uint32_t s_last_bad;
    const btdbg_stats_t *st = BtDbg_GetStats();
    uint32_t bad;

    if (st == NULL) { return; }
    bad = st->rx_errors;
    if (bad == s_last_bad) { return; }

    s_last_bad = bad;
    if (s_motion_active != 0u)
    {
        s_garbage_stop = 1u;   /* 锁存: 重发/恢复路径不得把目标再发出去 */
        port_soft_stop();
        BtDbg_NotifyMotionDone();
        /* IDLE + 0x07 = "通信/链路保护停车", 按契约不锁存, 上位机不弹复位条。
           每次触发都推一帧, 不是只在第一次推。装错成 FAULT 会要求 ESTOP_RESET,
           与这里"由下一条合法动作指令自行解除"的语义打架。 */
        /* 只在没有更高优先级锁存时上报: 急停/故障锁存期间推 IDLE 会把上位机的
           锁存状态降级成空闲, 故障条直接消失。这种 fail-open 必须避免。 */
        if (s_core_inited && (s_fault_latched == 0u) &&
            (DC_Motor_IsEmergencyStopped() == false))
        {
            BtDbg_SetState(BTDBG_ST_IDLE, BTDBG_R_WDG_TIMEOUT);
        }
    }
}

/* ---- 无编码器反馈 300ms 保护 (FB_GUARD_EN) ---- */
static void port_fb_guard(uint32_t now)
{
    static int32_t  s_last_count[CHASSIS_MOTOR_NUM];
    static uint32_t s_last_change_ms = 0u;
    static uint8_t  s_started = 0u;
    struct AT8236_Object *board = App_GetBoard();
    uint8_t changed = 0u;
    uint8_t i;

    /* 只有"由底盘轮驱动"的动作才适用本守卫: 累加的是 4 路底盘编码器,
     * 升降/舵机动作期间底盘本来就不转, 否则到位保持 300ms 就会被误判为 0x10. */
    if ((g_ec_fb_guard_en == 0u) || (board == NULL) ||
        (!s_motion_active) || (s_motion_is_chassis == 0u))
    {
        s_started = 0u;
        return;
    }

    for (i = 0u; i < CHASSIS_MOTOR_NUM; i++)
    {
        int32_t count = AT8236_GetEncoderTotal(board, i);

        if (!s_started || (count != s_last_count[i]))
        {
            changed = 1u;
        }
        s_last_count[i] = count;
    }

    if (!s_started)
    {
        s_started = 1u;
        s_last_change_ms = now;
        return;
    }

    if (changed != 0u)
    {
        s_last_change_ms = now;
        return;
    }

    /* 窗口从 300ms 放宽到 800ms: 底盘从 0 加速到目标速度需要 150~250ms
     * (600 mm/s² 斜坡) + 驱动板响应, 300ms 会在起步阶段误判"无反馈". */
    if ((uint32_t)(now - s_last_change_ms) >= 800u)
    {
        PortExampleCar_ReportFault(BTDBG_R_FAULT_NO_FB);
        s_started = 0u;
    }
}

/*==============================================================================
 * 对外接口 (DEBUG_VISION_ENABLE == 1)
 *============================================================================*/
/* 把参数表里的环增益真正下发到控制器。没有这一步, 上位机写 LIFT_*_KP 只会
 * 改一个没人读的变量, 整定等于白做(之前就是这样)。 */
static void port_apply_lift_gains(void)
{
    Lift_SetPosGains(g_ec_lift_pos_kp, g_ec_lift_pos_ki, g_ec_lift_pos_kd);
    Lift_SetSpeedGains(g_ec_lift_spd_kp, g_ec_lift_spd_ki, g_ec_lift_spd_kd);
}

/* PID SET 的 ACK 只承认 RAM 期望值。dirty 合并静默窗口, UART 成功后不重复写 Flash;
 * recovering 必须等 boot + upload + 新有效 MAll, 不是板端 Flash ACK 的证明。 */
static void port_service_board(uint32_t now)
{
    AT8236_Object *board = App_GetBoard();
    const Chassis_Object *ch = App_GetChassis();
    uint32_t primask;

    if (s_garbage_stop != 0u) { return; }   /* 锁存期间不做任何恢复/配置 */
    primask = __get_PRIMASK();
    __disable_irq();
    if (board == NULL) { goto out; }
    if (s_pid_recovering &&
        (uint32_t)(now - s_pid_sent_ms) >= PORT_PID_BOOT_MS &&
        !s_upload_retry_pending &&
        (int32_t)(board->last_total_rx_ms - s_pid_sent_ms) >= (int32_t)PORT_PID_BOOT_MS &&
        (int32_t)(board->last_total_rx_ms - now) <= 0 &&
        AT8236_HasFreshTotals(board, now, PORT_TOTAL_FRESH_MS))
    {
        s_pid_recovering = 0u;
    }
    /* 在整个判定和最终提交期间屏蔽 ISR, pending 停车绝不被配置或上报抢占。 */
    if (s_motion_active || s_single_wheel_active || ChassisMotion_GetState() == CMOTION_RUN ||
        (ch != NULL && (ch->hold_pending || ch->coast_pending))) { goto out; }
    if (s_pid_dirty && !s_pid_recovering &&
        (uint32_t)(now - s_pid_edit_ms) >= PORT_PID_QUIET_MS)
    {
        if (!s_pid_hold_requested)
        {
            ChassisMotion_Hold();
            s_pid_hold_requested = 1u;
            goto out; /* 至少给 Task 一拍落实 HOLD */
        }
        if (!UART_Port_TxBusy(&board->uart) &&
            AT8236_ConfigPID(board, g_ec_chassis_spd_kp,
                            g_ec_chassis_spd_ki, g_ec_chassis_spd_kd) == 0u)
        {
            s_pid_dirty = 0u;
            s_pid_hold_requested = 0u;
            s_pid_recovering = 1u;
            s_pid_sent_ms = now;
            s_upload_retry_pending = 1u;
        }
    }
    if (s_pid_recovering && (uint32_t)(now - s_pid_sent_ms) < PORT_PID_BOOT_MS)
    { goto out; }
    if (!s_upload_retry_pending)
    {
        if (AT8236_HasFreshTotals(board, now, PORT_TOTAL_FRESH_MS) ||
            (s_upload_attempted && (uint32_t)(now - s_upload_last_ms) < 2000u))
        { goto out; }
    }
    if (!UART_Port_TxBusy(&board->uart) && AT8236_SetUpload(board, 1u, 0u, 1u) == 0u)
    {
        s_upload_retry_pending = 0u; /* BUSY/失败保留重试, 成功不是 ready */
        s_upload_attempted = 1u;
        s_upload_last_ms = now;
    }
out:
    g_ec_pid_pending = port_pid_pending();
    g_ec_bd_ready = port_board_ready(now);
    __set_PRIMASK(primask);
}

/* 底盘执行器默认是"禁用 + 强制 HOLD"的(App_InitDrivers 里关掉, 等启动键).
 * btdbg 通道没有启动键, 所以收到**显式运动指令**时解除急停锁存并整组使能;
 * 否则 0x34 会返回 result=0 但 Chassis_Task 把速度强制成 HOLD —— 车不动. */
/* 返回 1 = 已使能可用; 0 = 急停锁存中, 拒绝(调用方回 4 State).
 * 【安全】不再隐式解除急停锁存: 锁存只能由操作员显式写 ESTOP_RESET 清除,
 * 否则"发一条运动指令"就等于把急停复位掉 —— 这正是自动评审指出的 fail-open. */
static uint8_t port_ensure_chassis_enabled(void)
{
    if (DC_Motor_IsEmergencyStopped())
    {
        return 0u;                         /* 锁存中: 运动指令无效, 需显式复位 */
    }
    DC_Motor_Enable(DC_MOTOR_FL, true);    /* id <= DC_MOTOR_RR 即整组底盘 */
    return 1u;
}

static void port_apply_chassis_gains(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_pid_dirty = 1u;
    s_pid_edit_ms = HAL_GetTick();
    g_ec_pid_pending = 1u;
    g_ec_bd_ready = 0u;
    __set_PRIMASK(primask);
}

/* 把参数表里的底盘运动参数真正下发到 Chassis / ChassisMotion。
 * 不调用这里, 上位机写 HEADING_KP/CHASSIS_ACC 只会改一个没人读的变量。 */
static void port_apply_motion_params(void)
{
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();

    if (ch != NULL)
    {
        Chassis_SetLimits(ch, g_ec_chassis_v_max, g_ec_chassis_w_max);
    }
    ChassisMotion_SetStraightTuning(g_ec_chassis_v_max, g_ec_chassis_acc,
                                    g_ec_pos_tol_mm, g_ec_pos_lag_s);
    ChassisMotion_SetTurnTuning(g_ec_chassis_w_max, CHASSIS_ACC_DPS2,
                                CHASSIS_ANG_TOL_DEG);
    ChassisMotion_SetHeadingTuning(g_ec_heading_kp, g_ec_heading_kd,
                                   HEADING_HOLD_MAX_DPS);
}

static void port_on_param_changed(const btdbg_param_t *p)
{
    if (p == NULL || p->id == NULL) { return; }

    if (strcmp(p->id, "LIFT_POS_KP") == 0 || strcmp(p->id, "LIFT_POS_KI") == 0 ||
        strcmp(p->id, "LIFT_POS_KD") == 0)
    {
        Lift_SetPosGains(g_ec_lift_pos_kp, g_ec_lift_pos_ki, g_ec_lift_pos_kd);
    }
    else if (strcmp(p->id, "LIFT_SPD_KP") == 0 || strcmp(p->id, "LIFT_SPD_KI") == 0 ||
             strcmp(p->id, "LIFT_SPD_KD") == 0)
    {
        Lift_SetSpeedGains(g_ec_lift_spd_kp, g_ec_lift_spd_ki, g_ec_lift_spd_kd);
    }
    else if (strcmp(p->id, "CHASSIS_SPD_KP") == 0 || strcmp(p->id, "CHASSIS_SPD_KI") == 0 ||
             strcmp(p->id, "CHASSIS_SPD_KD") == 0)
    {
        port_apply_chassis_gains();
    }
    else if (strcmp(p->id, "HEADING_KP") == 0 || strcmp(p->id, "HEADING_KD") == 0 ||
             strcmp(p->id, "CHASSIS_V_MAX") == 0 || strcmp(p->id, "CHASSIS_W_MAX") == 0 ||
             strcmp(p->id, "CHASSIS_ACC") == 0 ||
             strcmp(p->id, "CHASSIS_POS_TOL") == 0 ||
             strcmp(p->id, "CHASSIS_POS_LAG") == 0)
    {
        port_apply_motion_params();
    }
    else if (strcmp(p->id, "ESTOP_RESET") == 0)
    {
        /* 动作型参数: 写非 0 -> 显式解除急停锁存, 随即清回 0 */
        if (g_ec_estop_reset != 0u)
        {
            DC_Motor_ClearFaults();
            g_ec_estop_reset = 0u;
            s_fault_latched = 0u;   /* 显式复位后才允许再次上报 IDLE */
            BtDbg_SetState(BTDBG_ST_IDLE, BTDBG_R_IDLE_CONN);
        }
    }
    else if (strcmp(p->id, "LIFT_ZERO") == 0)
    {
        /* 动作型参数: 写非 0 -> 把当前位置设为零点(不动作), 随即清回 0 */
        if (g_ec_lift_zero != 0u)
        {
            Lift_SetZero();
            g_ec_lift_zero = 0u;
        }
    }
}

void PortExampleCar_Init(void)
{
    BtDbg_Config_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.hal            = &s_hal;
    cfg.app            = &s_app;
    cfg.params         = g_example_car_params;
    cfg.param_count    = g_example_car_param_count;
    cfg.fw_ver         = PORT_EXAMPLE_CAR_FW_VER;
    cfg.pset_ver       = BTDBG_PROTO_VER;
    cfg.save_param     = port_save_param;
    cfg.on_param_changed = port_on_param_changed;
    /* 1500ms 是契约(附录 A §2 / ws_v13_contract)写死的值, 不单方面放宽。
       若联调仍出现空闲时误报 0x07, 优先由上位机把空闲 PING 周期压到 700ms,
       或改为"连续两次未喂狗"才判超时(需两边同步改文档)。 */
    cfg.watchdog_ms    = 1500u;
    port_read_uid(cfg.uid);

    BtDbg_Init(&cfg);

    /* 上电先把参数表里的增益同步到控制器, 保证"读到的设备值"就是"在跑的值" */
    port_apply_lift_gains();
    port_apply_motion_params();

    /* 台架调试态允许舵机输出: 否则 0x33 永远回 4(State) —— Bucket 默认不 Armed,
     * 而 btdbg 通道里没有别的途径去 Arm 它(比赛流程的 Arm 在 app.c 起跑分支里). */
    Bucket_Arm();

    /* USART1 空闲中断回调 -> 逐字节喂核心.
     * 电气铁律: USART1 同一时刻只能接 "有线 USB-TTL" 或 "蓝牙模块" 之一. */
    uart1_port.on_rx = PortExampleCar_RxBytes;

    s_pid_dirty = s_pid_recovering = s_pid_hold_requested = 0u;
    s_upload_retry_pending = s_upload_attempted = 0u;
    s_upload_last_ms = 0u;
    s_single_wheel_active = 0u;
    g_ec_pid_pending = 0u;
    g_ec_bd_ready = port_board_ready(HAL_GetTick());
    s_core_inited = 1u;
}

static void port_finish_motion(void)
{
    s_motion_active = 0u;
    s_motion_is_chassis = 0u;
    s_motion_is_cmotion = 0u;
    s_single_wheel_active = 0u;
    BtDbg_SetState(BTDBG_ST_IDLE, 0u);
    BtDbg_NotifyMotionDone();
}

static void port_motion_timeout(void)
{
    port_soft_stop();
    BtDbg_SetState(BTDBG_ST_IDLE, BTDBG_R_MOTION_TIMEOUT);
    BtDbg_NotifyMotionDone();
}

static void port_retry_single(uint32_t now)
{
    uint32_t primask;
    const Chassis_Object *ch;

    if (s_garbage_stop != 0u)
    {
        port_soft_stop();   /* 锁存期间禁止重发; 停车优先于一切 */
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    ch = App_GetChassis();
    if (s_single_wheel_active)
    {
        if (DC_Motor_IsEmergencyStopped() || ch == NULL || !ch->enabled ||
            !ch->external_control || ch->hold_pending || ch->coast_pending)
        {
            port_soft_stop(); /* 不允许 Hold/disable 后保存的目标再次发送 */
        }
        else if ((uint32_t)(now - s_single_last_tx_ms) >= 50u)
        {
            uint8_t rc = (s_single_mode == 1u) ?
                AT8236_SetSpeedArray(App_GetBoard(), s_single_targets) :
                AT8236_SetPwmArray(App_GetBoard(), s_single_targets);
            if (rc == 0u) { s_single_last_tx_ms = now; }
            /* BUSY/错误保留最新目标, 下轮重试, 停车始终优先。 */
        }
    }
    __set_PRIMASK(primask);
}

void PortExampleCar_Run(uint32_t now)
{
    if (!s_core_inited) { return; }

    BtDbg_Poll();

    /* 先检查运动层的终态, 使动作已正常 DONE 时不会被同一时刻的端口 deadline 误报. */
    if (s_motion_active && s_motion_is_cmotion)
    {
        int motion_state = ChassisMotion_GetState();

        if (motion_state != CMOTION_RUN)
        {
            if (motion_state == CMOTION_TIMEOUT)
            {
                port_motion_timeout();
            }
            else if (motion_state == CMOTION_FAULT)
            {
                /* 防御性复用 0x10; 硬停清除 active, 避免同拍再命中 deadline. */
                PortExampleCar_ReportFault(BTDBG_R_FAULT_NO_FB);
                BtDbg_NotifyMotionDone();
            }
            else
            {
                port_finish_motion();
            }
        }
    }

    /* 端口级 timeout 兜底: 软停并报告, 不锁存急停故障. */
    if (s_motion_active && s_motion_has_deadline && ((int32_t)(now - s_motion_deadline_ms) >= 0))
    {
        port_motion_timeout();
    }

    /* 只读诊断: 把底盘运动状态机暴露给上位机 */
    {
        ChassisMotionReport_t  rep;
        const Chassis_Object  *ch = App_GetChassis();

        g_ec_motion_state = (uint8_t)ChassisMotion_GetState();
        ChassisMotion_GetReport(&rep);
        g_ec_motion_target = rep.target;
#if !defined(PORT_HOST_TEST)   /* 宿主桩里 Chassis_Object 是不完整类型 */
        if (ch != NULL)
        {
            g_ec_hold_count = (float)ch->stats.hold_count;
            g_ec_cmd_busy   = (float)ch->stats.cmd_busy;
            g_ec_task_count = (float)ch->stats.task_count;
        }
#else
        (void)ch;
#endif
    }

    PortExampleCar_TelemetryTick(now);
    port_fb_guard(now);           /* 先处理故障/停车请求, 上报恢复不能抢 STOP。 */
    port_retry_single(now);
    port_service_board(now);       /* PID 重启补发 + 离线 >2s 的节流恢复, 从不 flash_reset。 */
    /* 必须放在重发/恢复之后: 先置锁存再让重发路径看到它, 否则这一拍会把目标再发出去 */
    port_garbage_guard();
}

#else  /* DEBUG_VISION_ENABLE == 0: 核心接入整体编译为空 */
void PortExampleCar_Init(void) { }
void PortExampleCar_Run(uint32_t now) { (void)now; }
#endif /* DEBUG_VISION_ENABLE == 1 */

/*==============================================================================
 * 始终编译的入口 (强符号覆盖 wave0 弱桩)
 *============================================================================*/
void PortExampleCar_NotifyMotionDone(void)
{
    s_motion_active = 0u;
    if (s_core_inited) { BtDbg_NotifyMotionDone(); }
}

void PortExampleCar_LocalEstop(void)
{
    /* 本地物理急停 (PB12, 调试态运行中, 由 app.c 边沿去抖触发).
     * 先硬件停机 (即使核心未初始化也有效), 再推 STATE(IDLE, 0x08). */
    port_hw_stop();
    if (s_core_inited)
    {
        BtDbg_SetState(BTDBG_ST_IDLE, BTDBG_R_ESTOP_LOCAL);
    }
}

void PortExampleCar_ReportFault(uint8_t reason)
{
    /* reason: 0x10 无编码器反馈 / 0x11 堵转 / 0x12 软限位.
     * 任一故障都必须 fail-closed: 先硬件停机再上报, 杜绝"检出故障却不停执行器". */
    port_hw_stop();
    s_fault_latched = 1u;   /* 故障态优先于链路保护态, 直到 ESTOP_RESET 显式解除 */
    if (s_core_inited)
    {
        BtDbg_SetState(BTDBG_ST_FAULT, reason);
    }
}
