/**
 * @file    app_script.c
 * @brief   比赛固定路线: 取料 -> 去平台 -> L1 投放 -> 后退脱离
 * @note    带 "TUNE:" 的距离须按实际赛道和机构实测。
 */

#include "app_script.h"
#include "bucket.h"
#include <stddef.h>

static const ActStep_t s_match_route[] =
{
    /* 取料(倾倒区 30x30 DAR, 允许接触 R22) */
    { ACT_BUCKET, BUCKET_STOW, 0, 0U, "bucket stow" },
    { ACT_LIFT, (int32_t)LIFT_H_CLEAR, 0, 6000U, "lift to clear" },
    { ACT_TURN, 90, (int32_t)CHASSIS_W_MAX_DPS, 8000U, "turn +Y" },
    { ACT_MOVE, 250, (int32_t)CHASSIS_V_SLOW_MMS, 0U, "approach dump" }, /* TUNE */
    { ACT_BUCKET, BUCKET_SCOOP, 0, 0U, "bucket scoop" },
    { ACT_LIFT, (int32_t)LIFT_H_FLOOR, 0, 6000U, "lift to floor" },
    { ACT_MOVE, 120, (int32_t)(CHASSIS_V_SLOW_MMS / 2), 0U, "push into dump" }, /* TUNE */
    { ACT_BUCKET, BUCKET_CARRY, 0, 0U, "bucket carry" },
    { ACT_LIFT, (int32_t)LIFT_H_CARRY, 0, 6000U, "lift carry" },
    { ACT_MOVE, -200, (int32_t)CHASSIS_V_SLOW_MMS, 0U, "back out of dump" }, /* TUNE */
    { ACT_TURN, -90, (int32_t)CHASSIS_W_MAX_DPS, 8000U, "turn back +X" },

    /* 去平台(避开 Y 0~400 的坡道) */
    { ACT_MOVE, 1500, (int32_t)CHASSIS_V_MAX_MMS, 0U, "run to platform" }, /* TUNE */
    { ACT_TURN, 90, (int32_t)CHASSIS_W_MAX_DPS, 8000U, "face -Y" },
    { ACT_MOVE, 250, (int32_t)CHASSIS_V_SLOW_MMS, 0U, "approach platform" }, /* TUNE */

    /* L1 投放 */
    { ACT_LIFT, (int32_t)LIFT_H_LEVEL1, 0, 6000U, "lift L1" },
    { ACT_MOVE, (int32_t)REACH_MM, (int32_t)(CHASSIS_V_SLOW_MMS / 2), 0U, "reach onto L1" }, /* TUNE */
    { ACT_BUCKET, BUCKET_DUMP, 600, 0U, "dump slow L1" },
    { ACT_WAIT, 300, 0, 0U, "wait settle" },
    { ACT_MOVE, -(int32_t)REACH_MM, (int32_t)(CHASSIS_V_SLOW_MMS / 2), 0U, "back off L1" }, /* TUNE */
    { ACT_BUCKET, BUCKET_STOW, 0, 0U, "stow L1" },
    { ACT_LIFT, (int32_t)LIFT_H_HOME, 0, 8000U, "lift home" },

    /* 后退脱离平台/坡道/支撑管(R34: 结束时不得接触) */
    { ACT_MOVE, -(int32_t)RETREAT_CLEARANCE_MM, (int32_t)CHASSIS_V_SLOW_MMS, 0U, "retreat" },
    { ACT_BUCKET, BUCKET_STOW, 0, 0U, "final stow" },
};

const ActStep_t *AppScript_GetStep(uint16_t index)
{
    return (index < sizeof(s_match_route) / sizeof(s_match_route[0]))
           ? &s_match_route[index] : NULL;
}
