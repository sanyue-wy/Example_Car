/**
 * @file    debug_wheel_probe.h
 * @brief   M1~M4 逐轮"转向 + 编码器 A/B 相序"探测(会动, 必须架空)
 *
 * @note    驱动板串口协议不暴露 A/B 引脚原始电平, 只能从
 *          "开环 PWM 方向 vs MAll 计数变化方向"推断相序:
 *            正 PWM 计数增大、负 PWM 计数减小 -> A/B 相序与驱动方向一致
 *            正 PWM 计数减小、负 PWM 计数增大 -> 相序相反(或电机线反接)
 *
 *          刻意使用**开环 $pwm**, 不使用 $spd 闭环: 相序错误时闭环 PID
 *          可能持续加速, 之前实车"超时后转个不停"就是闭环保持型指令的风险。
 *
 *          每个方向从小 PWM 逐级加大, 一旦检测到计数变化立即停车, 避免
 *          在死区未知时一上来就给大占空比。
 *
 *          本模块不碰硬件; IO 由调用方注入, 便于宿主机回归。
 */

#ifndef __DEBUG_WHEEL_PROBE_H__
#define __DEBUG_WHEEL_PROBE_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WPROBE_CHANNELS   4U
#define WPROBE_LEVEL_NUM  8U

/* 事件位: 调用方取走后清 event */
#define WPROBE_EV_ARMED            0x01U
#define WPROBE_EV_MOTION           0x02U
#define WPROBE_EV_NO_MOTION        0x04U
#define WPROBE_EV_FINISHED         0x08U
#define WPROBE_EV_ABORTED          0x10U
#define WPROBE_EV_FEEDBACK_TIMEOUT 0x20U
#define WPROBE_EV_LEVEL_CHANGED    0x40U
#define WPROBE_EV_SETTLE_TIMEOUT   0x80U  /* $pwm:0 后仍停不下来 */

typedef enum
{
    WPROBE_WAIT_FEEDBACK = 0,
    WPROBE_ARM,
    WPROBE_STEP,
    WPROBE_STOP,
    WPROBE_DONE,
    WPROBE_ABORTED
} WProbe_State_e;

typedef struct
{
    uint8_t  (*feedback_fresh)(void *ctx, uint32_t now_ms);
    void     (*read_counts)(void *ctx, int32_t out[WPROBE_CHANNELS]);
    uint8_t  (*abort_requested)(void *ctx);  /* 1 = 立即停 */
    uint8_t  (*set_pwm)(void *ctx, uint8_t ch, int16_t pwm); /* 0=已提交, 非0=忙 */
    uint8_t  (*coast)(void *ctx);            /* $pwm:0; 0=已提交, 非0=忙 */
    void     *ctx;
} WProbe_IO;

typedef struct
{
    WProbe_State_e state;
    uint8_t  ch;          /* 物理通道 0=M1 ... 3=M4 */
    int8_t   dir;         /* +1 / -1 */
    uint8_t  level_idx;
    uint8_t  event;

    uint32_t start_ms;
    uint32_t state_ms;
    uint32_t wait_ms;
    uint32_t coast_ms;
    uint32_t last_fresh_ms;

    int32_t  base[WPROBE_CHANNELS];      /* 当前方向开始前计数 */
    int32_t  delta_pos[WPROBE_CHANNELS]; /* 正 PWM 检出的计数变化 */
    int32_t  delta_neg[WPROBE_CHANNELS]; /* 负 PWM 检出的计数变化 */
    int16_t  pwm_pos[WPROBE_CHANNELS];   /* 正方向检出时的小 PWM, 0=没动 */
    int16_t  pwm_neg[WPROBE_CHANNELS];

    uint8_t  moved_at_level; /* 当前方向本轮是否检出 */
    uint8_t  level_started;  /* 本级 PWM 已成功提交, 计时才有效 */
    uint8_t  coast_ok;
    uint32_t last_tx_ms;     /* 限频: 主循环远快于 115200 */
    uint8_t  still_ok;       /* 停车后已开始等待"计数静止" */
    int32_t  still_ref[WPROBE_CHANNELS];
} WProbe;

void WProbe_Init(WProbe *p, uint32_t now_ms);

/**
  * @brief  周期调用(建议 5~10ms)
  * @note   所有停止都通过 io->coast; 只要还在 STEP 之后就会持续补发.
  */
void WProbe_Tick(WProbe *p, uint32_t now_ms, const WProbe_IO *io);

/**
  * @brief  相序判定: 1=一致, 0=相反, 2=数据不一致, 0xFF=没有数据
  */
uint8_t WProbe_EncoderMatchesPwm(const WProbe *p, uint8_t ch);

/** 当前这一级将下发的 PWM(从 0 开始逐级加大) */
int16_t WProbe_CurrentPwm(const WProbe *p);

#ifdef __cplusplus
}
#endif

#endif /* __DEBUG_WHEEL_PROBE_H__ */
