/**
 * @file    app_script.h
 * @brief   比赛动作脚本: 固定 L1 路线的数据接口
 * @note    距离/角度在 app_script.c 里按实测调整, 不改 app.c 的执行流程。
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
    ACT_BUCKET     = 4    /* p1 = BucketPose_e, p2 = 慢速时间 ms(0=默认) */
} ActType_t;

typedef struct
{
    ActType_t type;
    int32_t   p1;
    int32_t   p2;
    uint16_t  timeout_ms;   /* 0 = 由执行器/底盘模块确定结束时间 */
    const char *tag;        /* 调试打印用 */
} ActStep_t;

/* 路线中的只读步; index 到达路线尾部时返回 NULL。 */
const ActStep_t *AppScript_GetStep(uint16_t index);

#ifdef __cplusplus
}
#endif

#endif /* __APP_SCRIPT_H__ */