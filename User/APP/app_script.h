/**
 * @file    app_script.h
 * @brief   比赛动作脚本: 纯数据表 + 供执行器遍历的段定义
 *
 * @note    【设计原则】脚本是数据, 执行器是逻辑。调参只改 app_script.c 里的
 *          距离/角度, 不改 app.c 的执行流程。
 *
 * @note    【当前流程】固定地图: 前进/舵机/前进/舵机/后退/左转/前进/舵机/前进,
 *          每步之后停 0.5s。数值见 app_script.c 的"待调参数"。
 */

#ifndef __APP_SCRIPT_H__
#define __APP_SCRIPT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "app_config.h"

/*==============================================================================
 * 动作类型
 *============================================================================*/
typedef enum
{
    ACT_MOVE       = 0,   /* p1 = 距离 mm(正=前进), p2 = 速度 mm/s(0=SLOW) */
    ACT_TURN       = 1,   /* p1 = 角度 deg(正=逆时针), p2 = 角速度 deg/s */
    ACT_WAIT       = 2,   /* p1 = ms */
    ACT_LIFT       = 3,   /* p1 = 高度 mm */
    ACT_BUCKET     = 4,   /* p1 = BucketPose_e, p2 = 慢速时间 ms(0=默认) */
    ACT_CHECK_LIFT = 5,   /* p1 = 期望高度 mm, p2 = 容差 mm; 不满足 -> 降级 */
    ACT_END        = 6,
    ACT_SERVO      = 7    /* p1 = 相对零位的舵机角度 deg(正=向上, 负=向下) */
} ActType_t;

/* 单步超时后的去向 */
typedef enum
{
    ON_TO_NEXT     = 0,   /* 继续下一条(不推荐用于运动步) */
    ON_TO_FALLBACK = 1,   /* 跳到降级段 */
    ON_TO_FINISH   = 2    /* 直接进入收尾 */
} ActTimeoutAction_e;

typedef struct
{
    ActType_t type;
    int32_t   p1;
    int32_t   p2;
    uint16_t  timeout_ms;   /* 0 = 用自动估算 */
    uint8_t   on_timeout;   /* ActTimeoutAction_e */
    const char *tag;        /* 调试打印用 */
} ActStep_t;

/*==============================================================================
 * 段索引(program 表的顺序)
 *============================================================================*/
typedef enum
{
    SEG_FIXED_MAP = 0,
    SEG_NUM
} ScriptSegment_e;

typedef struct
{
    const char      *name;
    const ActStep_t *steps;
    uint16_t         count;
} ScriptSegDef_t;

/**
 * @brief  取某段的定义
 */
const ScriptSegDef_t *AppScript_GetSegment(uint8_t index);

/**
 * @brief  取"从比赛开始到结束"的默认程序(段索引序列)
 * @param  out   输出缓冲, 至少 AppScript_ProgramMax() 个
 * @retval 实际长度
 * @note   当前程序只有 SEG_FIXED_MAP 一段。
 */
uint8_t AppScript_GetProgram(uint8_t *out, uint8_t max);

uint8_t AppScript_ProgramMax(void);

/**
 * @brief  降级段索引(当前流程只有一段, 返回 SEG_FIXED_MAP)
 */
uint8_t AppScript_FallbackSegment(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_SCRIPT_H__ */