/**
 * @file    debug_vision.c
 * @brief   蓝牙可视化调试服务 (btdbg v1.3 核心) 实现, 串口: USART1, 115200 8N1
 *
 * @note    【本次改动】旧实现直连 v1.2 btdbg 库 (USART2 / bt_vision_debug); 本版
 *          改为薄适配层: 协议接入全部下沉到 User/Tool/port_example_car.c,
 *          本文件只负责 (a) 转发 Init/Loop, (b) 采集业务快照, (c) 发送 v1.3 遥测,
 *          (d) 把 App 的故障码映射成 btdbg reason.
 *
 * @note    【串口共用策略】蓝牙/有线按用户要求接 USART1(PA9/PA10), 与文本打印同口.
 *          DEBUG_VISION_ENABLE==1 时全工程关闭文本打印(见 app.c / debug.c),
 *          该串口只跑 btdbg 的 COBS 二进制帧. 两种数据流不会混帧, 但同一时刻
 *          **只能物理接其一** (USB-TTL / 蓝牙模块), 否则双 TX 争抢 PA10(RX).
 *
 * @note    【数据流 (v1.3)】
 *          USART1 空闲中断(drv_uart) -> PortExampleCar_RxBytes -> BtDbg_RxByte()  (中断上下文)
 *          主循环 DebugVision_Loop -> PortExampleCar_Run -> BtDbg_Poll() -> AppHooks
 *          5ms 控制环 DebugVision_Snapshot -> 只写 volatile 快照
 *          主循环 PortExampleCar_TelemetryTick -> BtDbg_SendTelemetry(0x10/0x11/0x12)
 */

#include "debug_vision.h"

#if (DEBUG_VISION_ENABLE == 1)

#include "port_example_car.h"
#include "btdbg_core.h"
#include "app.h"
#include "chassis.h"
#include "chassis_motion.h"
#include "chassis_map.h"
#include "lift.h"
#include "bucket.h"
#include "at8236.h"
#include "main.h"

#include <string.h>

/* 移植层提供的弱遥测钩子 (本文件给出强实现) */
void PortExampleCar_TelemetryTick(uint32_t now);

/*==============================================================================
 * 控制环 -> 遥测 的快照(volatile, 只写不读, 主循环读)
 *============================================================================*/
typedef struct
{
    volatile uint32_t seq;
    volatile float    odom_x_mm;
    volatile float    odom_y_mm;
    volatile float    yaw_deg;
    volatile float    v_mmps;
    volatile float    motor_target;
    volatile float    lift_pos_mm;
    volatile float    lift_tgt_mm;
    volatile float    servo_deg;
    volatile uint32_t enc_count0;
    volatile uint32_t at8236_total_frames;
    volatile uint32_t at8236_tx_busy;
    volatile uint8_t  valid;
} DvSnap_t;

static DvSnap_t s_snap;

/*==============================================================================
 * 生命周期
 *============================================================================*/
void DebugVision_Init(void)
{
    uint8_t i;
    volatile uint32_t *p = (volatile uint32_t *)&s_snap;
    for (i = 0u; i < (uint8_t)(sizeof(s_snap) / sizeof(uint32_t)); i++)
    {
        p[i] = 0u;
    }
    PortExampleCar_Init();
}

void DebugVision_Loop(void)
{
    PortExampleCar_Run(HAL_GetTick());
}

/*==============================================================================
 * 5ms 控制环快照 (禁止调用 btdbg)
 *============================================================================*/
void DebugVision_Snapshot(void)
{
    const Chassis_Object *ch = App_GetChassis();
    struct AT8236_Object *board = App_GetBoard();
    static const uint8_t wheel_map[CHASSIS_MOTOR_NUM] = CHASSIS_WHEEL_MAP;

    if (ch != NULL)
    {
        Chassis_Odometry_t od;
        Chassis_GetOdometry(ch, &od);
        s_snap.odom_x_mm    = od.x_mm;
        s_snap.odom_y_mm    = od.y_mm;
        s_snap.yaw_deg      = od.yaw_deg;
        s_snap.v_mmps       = od.linear_mmps;
        s_snap.motor_target = Chassis_GetTargetLinearMmps(ch);
    }

    s_snap.lift_pos_mm = Lift_GetHeight();
    s_snap.lift_tgt_mm = Lift_GetTarget();
    s_snap.servo_deg   = (float)Bucket_GetAngle();

    if (board != NULL)
    {
        s_snap.enc_count0          = (uint32_t)AT8236_GetEncoderTotal(board, wheel_map[0]);
        s_snap.at8236_total_frames = board->stats.total_frames;
        s_snap.at8236_tx_busy      = board->stats.tx_busy;
    }

    s_snap.valid = 1u;
    s_snap.seq++;
}

/*==============================================================================
 * 遥测上报 (主循环上下文, 由 PortExampleCar_Run 调用)
 *============================================================================*/
void PortExampleCar_TelemetryTick(uint32_t now)
{
    static const float kMod = 16777216.0f;   /* 2^24: 大计数防 f32 精度丢失 */
    (void)now;

    /* 0x10 诊断: [odom_x, odom_y, yaw, v, at8236_frames, at8236_busy, tx_drops] */
    if (BtDbg_TelemetryDue(BTDBG_CH_DIAG))
    {
        float v[7];
        v[0] = s_snap.odom_x_mm;
        v[1] = s_snap.odom_y_mm;
        v[2] = s_snap.yaw_deg;
        v[3] = s_snap.v_mmps;
        v[4] = (float)((uint32_t)s_snap.at8236_total_frames & 0x00FFFFFFu);
        v[5] = (float)((uint32_t)s_snap.at8236_tx_busy      & 0x00FFFFFFu);
        v[6] = (float)(BtDbg_GetTxDrops() & 0x00FFFFFFu);
        (void)kMod;
        BtDbg_SendTelemetry(BTDBG_CH_DIAG, v, 7u);
    }

    /* 0x11 单电机: [motor_id, target, measured, output_pct, enc_cnt] */
    if (BtDbg_TelemetryDue(BTDBG_CH_MOTOR1))
    {
        float v[5];
        v[0] = 0.0f;                                 /* motor_id = 左前 */
        v[1] = s_snap.motor_target;
        v[2] = s_snap.v_mmps;
        v[3] = 0.0f;                                 /* output_pct (无直读接口) */
        v[4] = (float)(s_snap.enc_count0 & 0x00FFFFFFu);
        BtDbg_SendTelemetry(BTDBG_CH_MOTOR1, v, 5u);
    }

    /* 0x12 舵机/升降: [servo_cur, servo_tgt, lift_pos, lift_tgt] */
    if (BtDbg_TelemetryDue(BTDBG_CH_SERVO))
    {
        float v[4];
        v[0] = s_snap.servo_deg;
        v[1] = s_snap.servo_deg;                     /* 无独立目标角, 以当前值代 */
        v[2] = s_snap.lift_pos_mm;
        v[3] = s_snap.lift_tgt_mm;
        BtDbg_SendTelemetry(BTDBG_CH_SERVO, v, 4u);
    }
}

/*==============================================================================
 * App 故障码 -> btdbg reason -> 状态推送
 *============================================================================*/
void DebugVision_SetFault(uint8_t reason)
{
    uint8_t r;
    switch (reason)
    {
    case DV_FAULT_NO_FEEDBACK: r = BTDBG_R_FAULT_NO_FB;  break;
    case DV_FAULT_STALL:       r = BTDBG_R_FAULT_STALL;  break;
    case DV_FAULT_LIFT_RANGE:  r = BTDBG_R_FAULT_LIMIT;  break;
    default:                   r = 0u;                   break;
    }
    if (r != 0u)
    {
        PortExampleCar_ReportFault(r);
    }
}

#endif /* DEBUG_VISION_ENABLE == 1 */
