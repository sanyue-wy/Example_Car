/**
 * @file    lift.c
 * @brief   升降台实现: 回零流程 + 高度指令 + 故障汇总
 */

/* Includes ------------------------------------------------------------------*/
#include "lift.h"
#include "main.h"
#include <stdlib.h>     /* abs */

/* Private macros ------------------------------------------------------------*/

/* 回零: 低速向下, 用很小的占空比顶到机械下限, 避免撞坏丝杆 */
#define LIFT_HOMING_DUTY        120        /* 占空比 ‰, 粗略约 12% */
#define LIFT_HOMING_STALL_MS    500U       /* 连续这么久编码器不动 -> 认为到底 */
#define LIFT_HOMING_MOVE_MIN_CNT 4         /* 至少动了这么多计数才算"在动" */
#define LIFT_HOMING_TIMEOUT_MS  8000U      /* 下行总超时, 防止一直顶 */
#define LIFT_HOMING_SETTLE_MS   200U

/* P1-3: "不动 500ms" 无法区分"到底了"和"12% 占空比根本推不动"。
   要求下行阶段**累计**移动过 10 倍阈值, 才有资格判"到底";
   一个计数都没走就开始计时, 应当判回零失败而不是成功。 */
#define LIFT_HOMING_MOVE_TOTAL_CNT  (LIFT_HOMING_MOVE_MIN_CNT * 10)

/* Private variables ---------------------------------------------------------*/

static Elevating_Object  s_lift;
static uint8_t           s_ready;

static LiftHomingState_e s_homing_state;
static uint32_t          s_homing_start_ms;
static uint32_t          s_homing_last_move_ms;
static int32_t           s_homing_last_cnt;
static int32_t           s_homing_first_cnt;   /* 下行起点计数(P1-3) */
static uint8_t           s_homing_moved;       /* 已累计走够 LIFT_HOMING_MOVE_TOTAL_CNT */

static volatile uint8_t  s_fault;

/* Private functions ---------------------------------------------------------*/

static void Lift_UpdateFault(void)
{
    Elevating_State_e st = Elevating_GetState(&s_lift);
    float pos;

    if (st == ELEVATING_STATE_ERROR)
    {
        s_fault |= LIFT_FAULT_TIMEOUT;
    }
    if (s_lift.motor.stats.fault_count != 0U)
    {
        s_fault |= LIFT_FAULT_MOTOR;
    }

    /* P0-2: 超程只在一处物理意义上成立 —— 电机正在闭环运动时越界。
       回零下行时平台本来就会走到"上电零点"以下, 此时判超程是必然误报;
       静止时编码器抖动几个计数也不应升级成故障。 */
    if ((s_homing_state == LIFT_HOMING_DOWN) ||
        (s_homing_state == LIFT_HOMING_SETTLE))
    {
        return;
    }
    if (st != ELEVATING_STATE_MOVING)
    {
        return;
    }

    pos = Elevating_GetPositionMm(&s_lift);
    if ((pos < (Elevating_GetMinMm(&s_lift) - 0.5f)) ||
        (pos > (Elevating_GetMaxMm(&s_lift) + 0.5f)))
    {
        s_fault |= LIFT_FAULT_RANGE;
    }
}

/* Exported functions ---------------------------------------------------------*/

uint8_t Lift_Init(void)
{
    uint8_t ret;

    s_fault       = LIFT_FAULT_NONE;
    s_homing_state = LIFT_HOMING_IDLE;
    s_ready       = 0U;

    ret = Elevating_Init(&s_lift);
    if (ret != 0U)
    {
        return ret;
    }

    /* 上电当前位置暂定为零点; 正式零点由 Lift_StartHoming 建立 */
    Elevating_SetZero(&s_lift);
    Elevating_Stop(&s_lift);

#if (LIFT_ZERO_AT_POWERUP == 1)
    /* P1-3: 上电即零点。把状态置为 DONE, 上层(含调试层)看到的就是
       "零点已建立", 不会再去启动一次堵转回零。 */
    s_homing_state = LIFT_HOMING_DONE;
#else
    s_homing_state = LIFT_HOMING_IDLE;
#endif

    s_ready = 1U;
    return 0U;
}

void Lift_Tick(void)
{
    int32_t cnt;

    if (s_ready == 0U)
    {
        return;
    }

    Elevating_Task(&s_lift);
    Lift_UpdateFault();

    if (s_homing_state != LIFT_HOMING_DOWN && s_homing_state != LIFT_HOMING_SETTLE)
    {
        return;
    }

    /* ---- 回零: 下行 ---- */
    if (s_homing_state == LIFT_HOMING_DOWN)
    {
        cnt = ENCODER_GetCount(&s_lift.motor.encoder);

        if (abs((int)(cnt - s_homing_last_cnt)) >= LIFT_HOMING_MOVE_MIN_CNT)
        {
            s_homing_last_cnt      = cnt;
            s_homing_last_move_ms  = HAL_GetTick();
        }

        /* P1-3: 只有"确实下行过一段"才允许把静止解释为到底 */
        if (!s_homing_moved &&
            (abs((int)(cnt - s_homing_first_cnt)) >= LIFT_HOMING_MOVE_TOTAL_CNT))
        {
            s_homing_moved = 1U;
        }

        /* 到达机械下限: 长时间不动, 且此前确实动过 */
        if (((HAL_GetTick() - s_homing_last_move_ms) >= LIFT_HOMING_STALL_MS) &&
            (s_homing_moved != 0U))
        {
            Elevating_Stop(&s_lift);
            s_homing_state = LIFT_HOMING_SETTLE;
            s_homing_start_ms = HAL_GetTick();
            return;
        }

        /* 总超时 */
        if ((HAL_GetTick() - s_homing_start_ms) >= LIFT_HOMING_TIMEOUT_MS)
        {
            Elevating_Stop(&s_lift);
            s_fault |= LIFT_FAULT_HOMING;
            s_homing_state = LIFT_HOMING_FAILED;
            return;
        }

        /* 低速下行: 直接开环给占空比, 不走位置环 */
        EncoderMotor_SetDuty(&s_lift.motor, -LIFT_HOMING_DUTY);
        return;
    }

    /* ---- 回零: 停稳后清零 ---- */
    if ((HAL_GetTick() - s_homing_start_ms) >= LIFT_HOMING_SETTLE_MS)
    {
        Elevating_Stop(&s_lift);
        Elevating_SetZero(&s_lift);
        /* P0-2: 零点重建后, 回零过程中若曾越界, 该判定已失效 —— 清掉 */
        s_fault &= (uint8_t)~LIFT_FAULT_RANGE;
        s_homing_state = LIFT_HOMING_DONE;
    }
}

uint8_t Lift_StartHoming(void)
{
    if ((s_ready == 0U) ||
        (s_homing_state == LIFT_HOMING_DOWN) ||
        (s_homing_state == LIFT_HOMING_SETTLE))
    {
        return 1U;
    }

#if LIFT_HAS_HOME_SWITCH
    /* 下限位开关分支: 本工程未配置该引脚, 直接判失败,
       防止把"有开关但没接"当成"无限位"去堵转。 */
    s_fault |= LIFT_FAULT_HOMING;
    s_homing_state = LIFT_HOMING_FAILED;
    return 1U;
#else
    s_homing_state        = LIFT_HOMING_DOWN;
    s_homing_start_ms     = HAL_GetTick();
    s_homing_last_move_ms = HAL_GetTick();
    s_homing_last_cnt     = ENCODER_GetCount(&s_lift.motor.encoder);
    s_homing_first_cnt    = s_homing_last_cnt;
    s_homing_moved        = 0U;
    return 0U;
#endif
}

LiftHomingState_e Lift_GetHomingState(void)
{
    return s_homing_state;
}

uint8_t Lift_SetHeight(float mm)
{
    if (!(mm >= 0.0f && mm <= LIFT_TRAVEL_MAX_MM))
    {
        s_fault |= LIFT_FAULT_RANGE;
        return 1U;
    }
    return (Elevating_MoveTo(&s_lift, mm) == 0U) ? 0U : 1U;
}

uint8_t Lift_SetSpeedMmS(float mm_s)
{
    /* 原样透传: 0 接受 / 1 未初始化 / 2 超速度上限 */
    return Elevating_SetSpeedMmS(&s_lift, mm_s);
}

void Lift_SetPosGains(float kp, float ki, float kd)
{
    Elevating_SetPosGains(&s_lift, kp, ki, kd);
}

void Lift_SetSpeedGains(float kp, float ki, float kd)
{
    Elevating_SetSpeedGains(&s_lift, kp, ki, kd);
}

float Lift_GetHeight(void)
{
    return Elevating_GetPositionMm(&s_lift);
}

float Lift_GetTarget(void)
{
    return Elevating_GetTargetMm(&s_lift);
}

void Lift_SetZero(void)
{
    Elevating_SetZero(&s_lift);
}

float Lift_GetSpeedMmS(void)
{
    return Elevating_GetSpeedMmS(&s_lift);
}

int32_t Lift_GetCount(void)
{
    return EncoderMotor_GetCount(&s_lift.motor);
}

int16_t Lift_GetDuty(void)
{
    return EncoderMotor_GetDuty(&s_lift.motor);
}

bool Lift_HasReached(float mm, float tol)
{
    float err;
    Elevating_State_e st;

    if (s_ready == 0U)
    {
        return false;
    }

    err = Elevating_GetPositionMm(&s_lift) - mm;
    if (err < 0.0f) { err = -err; }

    st = Elevating_GetState(&s_lift);
    return (err <= tol) &&
           ((st == ELEVATING_STATE_ARRIVED) || (st == ELEVATING_STATE_IDLE));
}

void Lift_Stop(void)
{
    if (s_ready != 0U)
    {
        Elevating_Stop(&s_lift);
    }
    if (s_homing_state == LIFT_HOMING_DOWN)
    {
        s_homing_state = LIFT_HOMING_FAILED;
    }
}

uint8_t Lift_GetFault(void)
{
    return s_fault;
}

Elevating_Object *Lift_GetObject(void)
{
    return &s_lift;
}