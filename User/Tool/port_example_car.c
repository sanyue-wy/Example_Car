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
static uint8_t  s_motion_active = 0u;        /* 有带 timeout 的动作在跑 */
static uint32_t s_motion_deadline_ms = 0u;

/* 硬件停机: 非阻塞, 只置请求, 由各模块 Task 完成实际输出. */
static void port_hw_stop(void)
{
    ChassisMotion_Hold();          /* 底盘立即 hold */
    DC_Motor_EmergencyStopAll();   /* 全部执行器紧急停止 */
    Lift_Stop();                   /* 升降输出 0 */
    Bucket_Disarm();               /* 停止舵机 PWM 输出 */
    s_motion_active = 0u;
}

#if (DEBUG_VISION_ENABLE == 1)
/*==============================================================================
 * 核心接入 (仅在可视化调试态编译)
 *============================================================================*/
#define PORT_EXAMPLE_CAR_FW_VER   0x0001u
#define PORT_MODEL_STR            "example_car_warman39"

/* 声明能力位 (bit3..6); bit0..2 由核心按回调非 NULL 自动推导.
 * CAP_CHASSIS_DIFF(0x08) | CAP_LIFT_AXIS(0x40) -> 与回调一起得 caps=0x4F (无陀螺仪). */
#define PORT_CAPS_MASK            0x48u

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

static void port_arm_motion_timeout(uint32_t now_ms, uint16_t timeout_ms)
{
    if (timeout_ms == 0u)
    {
        /* timeout_ms==0: 一直执行到收到停止指令或 1500ms 看门狗 (核心看门狗兜底) */
        s_motion_active = 0u;
    }
    else
    {
        s_motion_active = 1u;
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
    if (motor_id <= 3u)
    {
        struct AT8236_Object *board = App_GetBoard();
        int16_t arr[AT8236_MOTOR_NUM];
        uint8_t phys;

        if (board == NULL) { return BTDBG_E_STATE; }

        memset(arr, 0, sizeof(arr));
        phys = s_wheel_map[motor_id];   /* 逻辑轮 -> 物理通道 */

        switch (mode)
        {
        case 0u:   /* 停 */
            (void)AT8236_Stop(board);
            BtDbg_NotifyMotionDone();
            return BTDBG_OK;

        case 1u:   /* 速度 mm/s */
            if ((target < -PORT_WHEEL_SPEED_MAX_MMS) ||
                (target >  PORT_WHEEL_SPEED_MAX_MMS))
            {
                return BTDBG_E_RANGE;
            }
            arr[phys] = (int16_t)target;
            (void)AT8236_SetSpeedArray(board, arr);
            port_arm_motion_timeout(HAL_GetTick(), timeout_ms);
            return BTDBG_OK;

        case 3u:   /* 开环 -100..100 % */
            if ((target < -PORT_OPENLOOP_PCT_MAX) ||
                (target >  PORT_OPENLOOP_PCT_MAX))
            {
                return BTDBG_E_RANGE;
            }
            arr[phys] = (int16_t)(target * PORT_AT8236_PWM_SCALE);
            (void)AT8236_SetPwmArray(board, arr);
            port_arm_motion_timeout(HAL_GetTick(), timeout_ms);
            return BTDBG_OK;

        case 2u:   /* 差速底盘轮无位置环 */
        default:
            return BTDBG_E_RANGE;
        }
    }
    else if (motor_id == PORT_LIFT_ID)
    {
        switch (mode)
        {
        case 0u:   /* 停 */
            Lift_Stop();
            BtDbg_NotifyMotionDone();
            return BTDBG_OK;

        case 2u:   /* 位置 mm */
            switch (Lift_SetHeight(target))
            {
            case 0u: port_arm_motion_timeout(HAL_GetTick(), timeout_ms); return BTDBG_OK;
            case 1u: return BTDBG_E_RANGE;      /* 越过软限位 */
            default: return BTDBG_E_STATE;
            }

        case 1u:   /* 速度 mm/s: 未提供升降速度环接口 */
        case 3u:   /* 开环 %: 未提供升降开环接口 */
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
    if (!Bucket_IsArmed())
    {
        return BTDBG_E_STATE;   /* 未 Arm 不允许输出 (R11/R14/G27) */
    }

    if (a < lo) { a = lo; }
    if (a > hi) { a = hi; }
    if (clamped_deg != NULL) { *clamped_deg = a; }

    (void)Bucket_SetAngle((uint16_t)(a + 0.5f));
    port_arm_motion_timeout(HAL_GetTick(), duration_ms);
    return BTDBG_OK;
}

/* ---- 0x34 CHASSIS_MOVE ---- */
static uint8_t port_on_chassis_move(uint8_t mode, float value,
                                    float speed, uint16_t timeout_ms)
{
    float spd = (speed < 0.0f) ? -speed : speed;

    switch (mode)
    {
    case 0u:   /* 停 (解除 wdg_armed) */
        ChassisMotion_Stop();
        s_motion_active = 0u;
        BtDbg_NotifyMotionDone();
        return BTDBG_OK;

    case 1u:   /* 前后 mm */
        return port_map_cmotion_result(
            ChassisMotion_MoveStraight(value, spd, (uint32_t)timeout_ms));

    case 2u:   /* 原地转 deg */
        return port_map_cmotion_result(
            ChassisMotion_Turn(value, spd, (uint32_t)timeout_ms));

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

/* ---- 遥测钩子 (弱桩): 由 debug_vision.c 提供强实现 ---- */
#if defined(__GNUC__)
__attribute__((weak))
#endif
void PortExampleCar_TelemetryTick(uint32_t now)
{
    (void)now;
}

/* ---- 无编码器反馈 300ms 保护 (FB_GUARD_EN) ---- */
static void port_fb_guard(uint32_t now)
{
    static uint32_t s_last_count_sum = 0u;
    static uint32_t s_last_change_ms = 0u;
    static uint8_t  s_started = 0u;
    struct AT8236_Object *board = App_GetBoard();
    uint32_t sum = 0u;
    uint8_t i;

    if ((g_ec_fb_guard_en == 0u) || (board == NULL) || (!s_motion_active))
    {
        s_started = 0u;
        return;
    }

    for (i = 0u; i < CHASSIS_MOTOR_NUM; i++)
    {
        sum += (uint32_t)AT8236_GetEncoderTotal(board, i);
    }

    if (!s_started)
    {
        s_started = 1u;
        s_last_count_sum = sum;
        s_last_change_ms = now;
        return;
    }

    if (sum != s_last_count_sum)
    {
        s_last_count_sum = sum;
        s_last_change_ms = now;
        return;
    }

    if ((uint32_t)(now - s_last_change_ms) >= 300u)
    {
        PortExampleCar_ReportFault(BTDBG_R_FAULT_NO_FB);
        s_started = 0u;
    }
}

/*==============================================================================
 * 对外接口 (DEBUG_VISION_ENABLE == 1)
 *============================================================================*/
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
    cfg.watchdog_ms    = 1500u;
    port_read_uid(cfg.uid);

    BtDbg_Init(&cfg);

    /* USART1 空闲中断回调 -> 逐字节喂核心.
     * 电气铁律: USART1 同一时刻只能接 "有线 USB-TTL" 或 "蓝牙模块" 之一. */
    uart1_port.on_rx = PortExampleCar_RxBytes;

    s_core_inited = 1u;
}

void PortExampleCar_Run(uint32_t now)
{
    if (!s_core_inited) { return; }

    BtDbg_Poll();

    /* 动作超时: timeout_ms 到时自动停机并解除运动态 */
    if (s_motion_active && ((int32_t)(now - s_motion_deadline_ms) >= 0))
    {
        port_hw_stop();
        BtDbg_NotifyMotionDone();
    }

    PortExampleCar_TelemetryTick(now);
    port_fb_guard(now);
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
    /* reason: 0x10 无编码器反馈 / 0x11 堵转 / 0x12 软限位 */
    if ((reason == BTDBG_R_FAULT_STALL) || (reason == BTDBG_R_FAULT_LIMIT))
    {
        port_hw_stop();
    }
    if (s_core_inited)
    {
        BtDbg_SetState(BTDBG_ST_FAULT, reason);
    }
}
