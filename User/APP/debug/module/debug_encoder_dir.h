/**
 * @file    debug_encoder_dir.h
 * @brief   逐轮编码器方向标定(只读, 不驱动电机)
 *
 * @note    用途: 实车"前进时某个轮子的累计计数反而变小"时, 先确认原始
 *          MAll 计数方向, 再决定改接线还是改 feedback_invert_mask。
 *
 *          判定基准是"整车向车头方向推":
 *            raw FWD  = 该物理通道累计计数增大
 *            raw REV  = 该物理通道累计计数减小
 *          再按当前 feedback_invert_mask 换算成对底盘的等效方向:
 *            PASS         = 底盘认为该轮在前进
 *            NEEDS-INVERT = 需要翻转该轮在 mask 里的位
 *            BOTH-DIR     = 同一轮先正后反, 本次数据不可信, 重测
 *            NOT-MOVED    = 没观察到该轮移动
 *
 *          本模块不碰硬件; 计数采集和打印由调用方完成。
 */

#ifndef __DEBUG_ENCODER_DIR_H__
#define __DEBUG_ENCODER_DIR_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ENCDIR_WHEELS            4U

#define ENCDIR_FEEDBACK_WAIT_MS  5000U  /* 等第一帧有效 MAll 的上限 */
#define ENCDIR_STABLE_MS          300U  /* 起测前要求计数静止的时间 */
#define ENCDIR_MOVE_COUNTS         20   /* 判定"动过"的最小计数变化 */
#define ENCDIR_STILL_MS           800U  /* 所有轮子静止多久后出结果 */
#define ENCDIR_REARM_MS          3000U  /* 出结果后静止多久重新布防 */

typedef enum
{
    ENCDIR_WAIT_FEEDBACK = 0, /* 等有效 MAll */
    ENCDIR_BASELINE,          /* 计数静止后取基准 */
    ENCDIR_MEASURE,           /* 观察各轮方向 */
    ENCDIR_RESULT             /* 结果已锁存, 等待静止后重测 */
} EncDir_State_e;

typedef enum
{
    ENCDIR_WHEEL_NOT_MOVED = 0,
    ENCDIR_WHEEL_PASS,
    ENCDIR_WHEEL_NEEDS_INVERT,
    ENCDIR_WHEEL_BOTH_DIR
} EncDir_Verdict_e;

typedef struct
{
    EncDir_State_e state;

    uint8_t  wheel_map[ENCDIR_WHEELS];  /* 逻辑轮序 -> 物理通道(0=M1) */
    uint8_t  invert_mask;               /* 当前 feedback_invert_mask, 逻辑轮序 */

    /* 以下全部按**物理通道**下标, 与驱动板 MAll 顺序一致 */
    int32_t  baseline[ENCDIR_WHEELS];
    int32_t  last_count[ENCDIR_WHEELS];
    int32_t  delta[ENCDIR_WHEELS];
    int8_t   raw_dir[ENCDIR_WHEELS];    /* +1 增大, -1 减小, 0 还没动 */
    uint8_t  mixed[ENCDIR_WHEELS];      /* 1 = 两个方向都出现过 */
    uint8_t  observed_mask;             /* 物理通道位图 */

    uint8_t  result_ready;              /* EncDir_Tick 出结果时置 1 */
    uint32_t state_ms;
    uint32_t wait_ms;
    uint8_t  feedback_timeout;
} EncDir_Monitor;

/**
  * @brief  初始化监控器(不访问硬件)
  * @param  wheel_map    逻辑轮序 -> 物理通道, 来自 Chassis_Config_t
  * @param  invert_mask  当前 feedback_invert_mask, 来自 Chassis_Config_t
  */
void EncDir_Init(EncDir_Monitor *m, uint32_t now_ms,
                 const uint8_t wheel_map[ENCDIR_WHEELS], uint8_t invert_mask);

/**
  * @brief  周期调用(建议 5~10ms)
  * @param  fresh   当前 MAll 反馈是否新鲜有效
  * @param  counts  四路原始累计计数, 物理通道顺序
  * @retval 1 = 本次刚产生新结果(打印后调用方清 result_ready)
  */
uint8_t EncDir_Tick(EncDir_Monitor *m, uint32_t now_ms,
                    uint8_t fresh, const int32_t counts[ENCDIR_WHEELS]);

/**
  * @brief  取某个**逻辑轮**的判定(0=左前 1=左后 2=右前 3=右后)
  */
EncDir_Verdict_e EncDir_VerdictFor(const EncDir_Monitor *m, uint8_t logical);

/**
  * @brief  建议的 feedback_invert_mask: 已观察且方向相反的轮位翻转,
  *         未观察/双方向的轮位保持原值。
  */
uint8_t EncDir_SuggestedMask(const EncDir_Monitor *m);

#ifdef __cplusplus
}
#endif

#endif /* __DEBUG_ENCODER_DIR_H__ */
