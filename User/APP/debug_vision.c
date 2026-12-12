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
#if defined(BTDBG_BOOT_BEACON) && (BTDBG_BOOT_BEACON == 1)
#include "drv_uart.h"
#endif

#include <string.h>

/* 移植层提供的弱遥测钩子 (本文件给出强实现) */
void PortExampleCar_TelemetryTick(uint32_t now);

/* 0x13: 四轮原始计数 + 实测速度。上限 BTDBG_MAX_TELEM_VALS(13) 内, 8 个字段。 */
#define BTDBG_CH_WHEELS   0x13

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
    volatile float    lift_speed_mms;   /* 升降实测线速度 (0x11 波形) */
    volatile int32_t  lift_count;       /* 升降编码器计数 */
    volatile int32_t  lift_duty;        /* 升降输出占空比 ‰ */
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
#if defined(BTDBG_BOOT_BEACON) && (BTDBG_BOOT_BEACON == 1)
    /* 【临时诊断】上电后每 1 s 往 USART1 发一串 ASCII 信标。
     * 用途: 只判断 "MCU -> 模块" 方向通不通, 与 btdbg 帧无关.
     *   蓝牙/USB-TTL 侧能看到 "BTDBG-BEACON n" 递增 -> MCU 发送方向正常,
     *   问题在 MCU 收方向(模块没转发 / 接线 / 波特率);
     *   完全看不到 -> MCU 发送方向就不通(接线 / 模块在 AT 模式 / 烧错镜像).
     * 正常固件不定义该宏, 本段不参与编译. */
    {
        static uint32_t s_next_ms = 0u;
        static uint32_t s_seq     = 0u;
        uint32_t now = HAL_GetTick();

        if ((int32_t)(now - s_next_ms) >= 0)
        {
            char msg[40];
            int  n = 0;
            const char *p = "BTDBG-BEACON ";

            s_next_ms = now + 1000u;
            while (*p != '\0') { msg[n++] = *p++; }
            /* 无 itoa: 手写十进制 */
            {
                char d[10];
                int  k = 0;
                uint32_t v = s_seq++;
                if (v == 0u) { d[k++] = '0'; }
                while (v > 0u) { d[k++] = (char)('0' + (v % 10u)); v /= 10u; }
                while (k > 0) { msg[n++] = d[--k]; }
            }
            msg[n++] = '\r';
            msg[n++] = '\n';
            /* 末尾补一个 0x00: 上位机按 COBS(以 0x00 结束) 解帧, 于是每秒
             * 会产生一段非法帧并稳定打印 BadCobs 告警 —— 用于在不改主机、
             * 不换线的前提下确认 "MCU -> 模块 -> 主机" 方向通不通. */
            msg[n++] = '\0';
            (void)DrvUart1_WriteTextAsync((const uint8_t *)msg, (uint16_t)n);
        }
    }
#endif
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

    s_snap.lift_pos_mm   = Lift_GetHeight();
    s_snap.lift_tgt_mm   = Lift_GetTarget();
    s_snap.lift_speed_mms= Lift_GetSpeedMmS();
    s_snap.lift_count    = Lift_GetCount();
    s_snap.lift_duty     = (int32_t)Lift_GetDuty();
    /* 线上角度以物理 135° 为 0 位(相对角, 范围 ±135) */
    s_snap.servo_deg   = (float)Bucket_GetAngle() - (float)BUCKET_ANG_ZERO;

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

    /* 0x11 单电机波形: [motor_id, target, measured, output_pct, enc_cnt]
     * 跟随"最近一次 0x32 控制的电机"(协议 §4: 0x11 在激活 0x32 时上报),
     * 这样整定升降时能拿到 motor 4 的实测速度, 而不是固定报 0 号轮. */
    if (BtDbg_TelemetryDue(BTDBG_CH_MOTOR1))
    {
        float   v[5];
        uint8_t mid = 0u, mmode = 0u;
        float   mtgt = 0.0f;

        PortExampleCar_GetLastMotorCmd(&mid, &mmode, &mtgt);
        if (mid == 0xFFu) { mid = 0u; }      /* 还没收到过 0x32: 报 0 号 */

        v[0] = (float)mid;

        if (mid == 4u)                        /* 升降 */
        {
            if (mmode == 1u)                  /* 速度模式: 目标/实测都是 mm/s */
            {
                v[1] = mtgt;
                v[2] = s_snap.lift_speed_mms;
            }
            else                              /* 位置模式: 目标/实测都是 mm */
            {
                v[1] = s_snap.lift_tgt_mm;
                v[2] = s_snap.lift_pos_mm;
            }
            v[3] = (float)s_snap.lift_duty / 10.0f;                   /* ‰ -> % */
            v[4] = (float)((uint32_t)s_snap.lift_count & 0x00FFFFFFu);
        }
        else                                  /* 底盘轮: 目标/实测都是 mm/s */
        {
            v[1] = s_snap.motor_target;
            v[2] = s_snap.v_mmps;
            v[3] = 0.0f;                      /* 底盘无占空比直读接口 */
            v[4] = (float)(s_snap.enc_count0 & 0x00FFFFFFu);
        }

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

    /* 0x13 四轮原始计数与实测速度, 轮 0..3 交错:
     *   [w0_cnt, w0_v, w1_cnt, w1_v, w2_cnt, w2_v, w3_cnt, w3_v]
     * 计数按 2^24 取模: f32 只能精确表示 24 位整数, 不截断会在大计数后跳变
     * (上位机按 wrap_mod=16777216 还原)。底盘动作期间 0x11 不发, 这里补上轮速。 */
    if (BtDbg_TelemetryDue(BTDBG_CH_WHEELS))
    {
        static const uint8_t wheel_map[CHASSIS_MOTOR_NUM] = CHASSIS_WHEEL_MAP;
        float v[8];
        struct AT8236_Object *bd = App_GetBoard();

        for (uint8_t i = 0u; i < CHASSIS_MOTOR_NUM; i++)
        {
            uint8_t phys = wheel_map[i];

            v[2u * i] = (bd != NULL) ?
                (float)((uint32_t)AT8236_GetEncoderTotal(bd, phys) & 0x00FFFFFFu) : 0.0f;
            v[(2u * i) + 1u] = (bd != NULL) ? AT8236_GetSpeedMmps(bd, phys) : 0.0f;
        }
        BtDbg_SendTelemetry(BTDBG_CH_WHEELS, v, 8u);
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
