/**
 * @file    app_script.c
 * @brief   固定地图动作流程(APP_RUN 按顺序执行)
 *
 * @note    整个流程就是下面这一张表, 调参只改"待调参数"里的数值。
 *          每个动作之间由 ACT_WAIT 停 FIXED_GAP_MS(0.5s);
 *          左转之后、前进85之前停 FIXED_GAP_TURN_MS(1.5s)。
 */

/* Includes ------------------------------------------------------------------*/
#include "app_script.h"
#include <stddef.h>     /* NULL */

/*==============================================================================
 * 待调参数: 按执行顺序排列, 只改这一段
 *   距离 cm(负=后退), 舵机角度相对零位(正=向上, 负=向下), 转向正=左转
 *============================================================================*/
#define FIXED_SPEED_MMPS     100.0f   /* 直行速度 */
#define FIXED_TURN_SPEED_DPS    45    /* 原地转向速度 deg/s */
#define FIXED_GAP_MS           500U   /* 每一步之后停顿 0.5s */
#define FIXED_GAP_TURN_MS     1500U   /* 左转之后、前进85之前停 1.5s */

#define FIXED_MOVE1_CM          16
#define FIXED_SERVO1_DEG      (-76)
#define FIXED_MOVE2_CM          16
#define FIXED_SERVO2_DEG      (-30)
#define FIXED_MOVE3_CM         (-3)
#define FIXED_TURN1_DEG        120
#define FIXED_MOVE4_CM          85
#define FIXED_SERVO3_DEG      (-76)
#define FIXED_MOVE5_CM          20

#define FIXED_MOVE_MM(cm)   ((int32_t)((cm) * 10))

/*==============================================================================
 * 流程表
 *============================================================================*/
static const ActStep_t s_seg_fixed_map[] =
{
    { ACT_MOVE,  FIXED_MOVE_MM(FIXED_MOVE1_CM), (int32_t)FIXED_SPEED_MMPS, 0U, ON_TO_FINISH, "move1" },
    { ACT_WAIT,  FIXED_GAP_MS, 0, 0U, ON_TO_FINISH, "gap" },
    { ACT_SERVO, FIXED_SERVO1_DEG, 0, 0U, ON_TO_FINISH, "servo1" },
    { ACT_WAIT,  FIXED_GAP_MS, 0, 0U, ON_TO_FINISH, "gap" },
    { ACT_MOVE,  FIXED_MOVE_MM(FIXED_MOVE2_CM), (int32_t)FIXED_SPEED_MMPS, 0U, ON_TO_FINISH, "move2" },
    { ACT_WAIT,  FIXED_GAP_MS, 0, 0U, ON_TO_FINISH, "gap" },
    { ACT_SERVO, FIXED_SERVO2_DEG, 0, 0U, ON_TO_FINISH, "servo2" },
    { ACT_WAIT,  FIXED_GAP_MS, 0, 0U, ON_TO_FINISH, "gap" },
    { ACT_MOVE,  FIXED_MOVE_MM(FIXED_MOVE3_CM), (int32_t)FIXED_SPEED_MMPS, 0U, ON_TO_FINISH, "move3" },
    { ACT_WAIT,  FIXED_GAP_MS, 0, 0U, ON_TO_FINISH, "gap" },
    { ACT_TURN,  FIXED_TURN1_DEG, (int32_t)FIXED_TURN_SPEED_DPS, 0U, ON_TO_FINISH, "turn1" },
    { ACT_WAIT,  FIXED_GAP_TURN_MS, 0, 0U, ON_TO_FINISH, "gap_turn" },
    { ACT_MOVE,  FIXED_MOVE_MM(FIXED_MOVE4_CM), (int32_t)FIXED_SPEED_MMPS, 0U, ON_TO_FINISH, "move4" },
    { ACT_WAIT,  FIXED_GAP_MS, 0, 0U, ON_TO_FINISH, "gap" },
    { ACT_SERVO, FIXED_SERVO3_DEG, 0, 0U, ON_TO_FINISH, "servo3" },
    { ACT_WAIT,  FIXED_GAP_MS, 0, 0U, ON_TO_FINISH, "gap" },
    { ACT_MOVE,  FIXED_MOVE_MM(FIXED_MOVE5_CM), (int32_t)FIXED_SPEED_MMPS, 0U, ON_TO_FINISH, "move5" },
};

/*==============================================================================
 * 段表 / 对外接口
 *============================================================================*/
static const ScriptSegDef_t s_segments[SEG_NUM] =
{
    [SEG_FIXED_MAP] = { "FIXED_MAP", s_seg_fixed_map,
                        (uint16_t)(sizeof(s_seg_fixed_map) / sizeof(s_seg_fixed_map[0])) },
};

const ScriptSegDef_t *AppScript_GetSegment(uint8_t index)
{
    if (index >= (uint8_t)SEG_NUM)
    {
        return NULL;
    }
    return &s_segments[index];
}

uint8_t AppScript_ProgramMax(void)
{
    return (uint8_t)SEG_NUM;
}

uint8_t AppScript_GetProgram(uint8_t *out, uint8_t max)
{
    if ((out == NULL) || (max == 0U))
    {
        return 0U;
    }

    out[0] = (uint8_t)SEG_FIXED_MAP;
    return 1U;
}

uint8_t AppScript_FallbackSegment(void)
{
    return (uint8_t)SEG_FIXED_MAP;
}
