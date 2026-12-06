/**
 * @file    chassis_motion.c
 * @brief   底盘运动原语实现: 非阻塞直线/转角 + 无陀螺仪航向保持
 */

/* Includes ------------------------------------------------------------------*/
#include "chassis_motion.h"
#include "main.h"        /* HAL_GetTick */
#include <math.h>

/* Private macros ------------------------------------------------------------*/

#define CMOTION_PI            3.14159265358979323846f
#define CMOTION_DEG2RAD       (CMOTION_PI / 180.0f)
#define CMOTION_RAD2DEG       (180.0f / CMOTION_PI)

#define CMOTION_MIN_V         30.0f    /* 低于此速度不启动, 防死区里打转 */
#define CMOTION_MIN_W         5.0f
#define CMOTION_DEFAULT_TMO   15000U   /* 未给超时时的兜底 */

/* P0-4: 指令延迟补偿(s) —— 从"算出目标速度"到"轮子真的跟上"的时间。
   包含 5ms 控制节拍 + 50ms 驱动板指令周期 + 驱动板速度环响应。
   补偿方式: 用 v_cmd * CMOTION_LAG_S 先从剩余距离里扣掉,
   相当于提前一点开始减速。  标注 TUNE: 需实车标定。 */
#define CMOTION_LAG_S         0.06f

/* 运行期可调参数: 初值 = app_config.h / chassis_motion.c 的编译期默认,
 * 由 ChassisMotion_Set*Tuning() 从 btdbg 参数表写入。 */
static float s_v_max    = CHASSIS_V_MAX_MMS;
static float s_w_max    = CHASSIS_W_MAX_DPS;
static float s_acc      = CHASSIS_ACC_MMS2;
static float s_acc_w    = CHASSIS_ACC_DPS2;
static float s_pos_tol  = CHASSIS_POS_TOL_MM;
static float s_ang_tol  = CHASSIS_ANG_TOL_DEG;
static float s_lag_s    = CMOTION_LAG_S;
static float s_head_kp  = HEADING_HOLD_KP;
static float s_head_kd  = HEADING_HOLD_KD;
static float s_head_max = HEADING_HOLD_MAX_DPS;
static float s_head_last_err;

/* Private variables ---------------------------------------------------------*/

static Chassis_Object *s_chassis;

static ChassisMotion_e      s_action = CMOVE_IDLE;
static ChassisMotionState_e s_state  = CMOTION_IDLE;

static float    s_target;        /* 距离 mm 或角度 deg */
static float    s_speed;         /* mm/s 或 deg/s */
static float    s_start_x, s_start_y, s_start_yaw;   /* 本动作起点(里程计原始值) */
static float    s_progress;      /* 已完成的距离/角度 */

/* P0-5: 转角按"每拍增量累积", 不折回 ±180。
   否则目标 270deg / -200deg 永远达不到, 只能靠超时结束。 */
static float    s_turn_accum;
static float    s_last_yaw;

/* SetPose 设定的起点偏置: GetPose = 里程计增量 + 偏置。
   与 s_start_* 分开存放 —— 后者每个动作都会被覆盖。 */
static float    s_pose_ofs_x;
static float    s_pose_ofs_y;
static float    s_pose_ofs_yaw;

static uint32_t s_start_ms;
static uint32_t s_timeout_ms = CMOTION_DEFAULT_TMO;

static ChassisMotionReport_t s_report;

/* 航向保持(直线) */
static float s_heading_ref_deg;

/* Private function declarations ---------------------------------------------*/

static float CMotion_Abs(float v) { return (v < 0.0f) ? -v : v; }
static float CMotion_Sign(float v) { return (v < 0.0f) ? -1.0f : 1.0f; }

static float CMotion_WrapDeg(float deg)
{
    while (deg > 180.0f)  { deg -= 360.0f; }
    while (deg < -180.0f) { deg += 360.0f; }
    return deg;
}

static uint32_t CMotion_EstimateTimeout(float magnitude, float speed)
{
    float sec;

    if (speed <= 0.0f)
    {
        return CMOTION_DEFAULT_TMO;
    }
    /* 理论时间 x 2 + 2s 余量 */
    sec = (magnitude / speed) * 2.0f + 2.0f;
    if (sec > 60.0f)
    {
        sec = 60.0f;
    }
    return (uint32_t)(sec * 1000.0f);
}

static void CMotion_Begin(ChassisMotion_e action, float target, float speed,
                          uint32_t timeout_ms)
{
    float x, y, yaw;

    ChassisMotion_GetPose(&x, &y, &yaw);

    /* P1-4: 先写完所有字段, 最后才写 s_state。
       ChassisMotion_Tick 在 5ms 中断里跑, 主循环在这里被抢占时
       若 s_state 已经等于 RUN, 中断会用上一动作的旧目标立刻判完成。
       整段只用赋值, 关中断的开销可以接受。 */
    __disable_irq();

    s_action      = action;
    s_target      = target;
    s_speed       = speed;
    s_start_x     = x;
    s_start_y     = y;
    s_start_yaw   = yaw;
    s_progress    = 0.0f;
    s_start_ms    = HAL_GetTick();

    s_timeout_ms  = (timeout_ms == 0U) ?
                    CMotion_EstimateTimeout(CMotion_Abs(target), CMotion_Abs(speed)) :
                    timeout_ms;

    s_heading_ref_deg = yaw;
    s_head_last_err   = 0.0f;

    /* P0-5: 转角累积量从 0 开始, 起点航向作为第一个参考 */
    s_turn_accum  = 0.0f;
    s_last_yaw    = yaw;

    s_report.action     = action;
    s_report.state      = CMOTION_RUN;
    s_report.target     = target;
    s_report.achieved   = 0.0f;
    s_report.error      = 0.0f;
    s_report.elapsed_ms = 0U;

    s_state = CMOTION_RUN;      /* 最后写 */

    __enable_irq();
}

/**
  * @brief  结束当前动作并记录报告
  */
static void CMotion_Finish(ChassisMotionState_e state)
{
    s_state        = state;
    s_report.state = state;
    s_report.achieved   = s_progress;
    s_report.elapsed_ms = HAL_GetTick() - s_start_ms;
    s_action       = CMOVE_IDLE;

    if (s_chassis != NULL)
    {
        /* P0-4: 已经靠减速段把速度降到最低, 用硬停而不是带斜坡的 Stop,
           避免"到位后再滑 0.2s" 的额外超程。
           BrakeAndCoast: 先 $spd:0 刹车, 下一拍 $pwm:0 断驱动 —— 实车驱动板
           在零目标闭环下可能压不住轮子, 单发 $spd:0 会失效。 */
        (void)Chassis_BrakeAndCoast(s_chassis);
    }
}

/* Exported functions ---------------------------------------------------------*/

void ChassisMotion_Bind(Chassis_Object *chassis)
{
    s_chassis = chassis;
}

void ChassisMotion_SetPose(float x_mm, float y_mm, float theta_deg)
{
    if (s_chassis == NULL)
    {
        return;
    }

    /* 里程计清零后再设偏置: 之后 GetPose() = 清零后的增量 + 本偏置,
       等价于"现在车处在 (x_mm, y_mm, theta_deg)"。 */
    Chassis_ResetOdometry(s_chassis);

    s_pose_ofs_x   = x_mm;
    s_pose_ofs_y   = y_mm;
    s_pose_ofs_yaw = theta_deg;

    s_heading_ref_deg = theta_deg;
}

void ChassisMotion_GetPose(float *x_mm, float *y_mm, float *theta_deg)
{
    Chassis_Odometry_t odom;
    float ox = 0.0f, oy = 0.0f, oth = 0.0f;

    if (s_chassis != NULL)
    {
        Chassis_GetOdometry(s_chassis, &odom);
        ox  = odom.x_mm;
        oy  = odom.y_mm;
        oth = odom.yaw_deg;
    }

    if (x_mm != NULL)     { *x_mm = ox + s_pose_ofs_x; }
    if (y_mm != NULL)     { *y_mm = oy + s_pose_ofs_y; }
    if (theta_deg != NULL)
    {
        *theta_deg = CMotion_WrapDeg(oth + s_pose_ofs_yaw);
    }
}

/**
  * @brief  估计位置是否在赛道范围内(向外判, 而不是向内收边距)
  * @note   P1-2: R24 允许车体伸出赛道外缘, 所以判定条件是
  *         "超出外缘 GEOFENCE_MARGIN_MM 以上", 而不是"距离边缘不足 80mm"。
  */
bool ChassisMotion_PoseInField(float x_mm, float y_mm)
{
    return (x_mm >= -GEOFENCE_MARGIN_MM) &&
           (x_mm <= (TRACK_X_MAX + GEOFENCE_MARGIN_MM)) &&
           (y_mm >= -GEOFENCE_MARGIN_MM) &&
           (y_mm <= (TRACK_Y_MAX + GEOFENCE_MARGIN_MM));
}

/**
  * @brief  运行期设置直线动作参数(上位机 btdbg 用)
  * @note   任一入参越界则保持原值; 只在 IDLE 时调用, 不打断进行中的动作。
  */
void ChassisMotion_SetStraightTuning(float v_max_mms, float acc_mmps2,
                                     float pos_tol_mm, float lag_s)
{
    if ((v_max_mms > 0.0f) && (v_max_mms <= 1000.0f)) { s_v_max = v_max_mms; }
    if ((acc_mmps2 > 0.0f) && (acc_mmps2 <= 10000.0f)) { s_acc = acc_mmps2; }
    if ((pos_tol_mm > 0.0f) && (pos_tol_mm <= 100.0f)) { s_pos_tol = pos_tol_mm; }
    if ((lag_s >= 0.0f) && (lag_s <= 0.5f)) { s_lag_s = lag_s; }
}

/**
  * @brief  运行期设置原地转参数
  */
void ChassisMotion_SetTurnTuning(float w_max_dps, float acc_dps2, float ang_tol_deg)
{
    if ((w_max_dps > 0.0f) && (w_max_dps <= 720.0f)) { s_w_max = w_max_dps; }
    if ((acc_dps2 > 0.0f) && (acc_dps2 <= 10000.0f)) { s_acc_w = acc_dps2; }
    if ((ang_tol_deg > 0.0f) && (ang_tol_deg <= 90.0f)) { s_ang_tol = ang_tol_deg; }
}

/**
  * @brief  运行期设置无陀螺仪航向保持参数
  */
void ChassisMotion_SetHeadingTuning(float kp, float kd, float max_dps)
{
    if ((kp >= 0.0f) && (kp <= 10.0f)) { s_head_kp = kp; }
    if ((kd >= 0.0f) && (kd <= 5.0f)) { s_head_kd = kd; }
    if ((max_dps > 0.0f) && (max_dps <= 360.0f)) { s_head_max = max_dps; }
}

uint8_t ChassisMotion_MoveStraight(float dist_mm, float v_mms, uint32_t timeout_ms)
{
    float v;

    if ((s_chassis == NULL) || (s_state == CMOTION_RUN))
    {
        return (s_chassis == NULL) ? 1U : 2U;
    }
    if ((dist_mm == 0.0f) || !(v_mms == v_mms))
    {
        return 1U;
    }

    v = CMotion_Abs(v_mms);
    if (v < CMOTION_MIN_V) { v = CMOTION_MIN_V; }
    if (v > s_v_max) { v = s_v_max; }

    CMotion_Begin(CMOVE_STRAIGHT, dist_mm, v, timeout_ms);
    return 0U;
}

uint8_t ChassisMotion_Turn(float angle_deg, float w_dps, uint32_t timeout_ms)
{
    float w;

    if ((s_chassis == NULL) || (s_state == CMOTION_RUN))
    {
        return (s_chassis == NULL) ? 1U : 2U;
    }
    if ((angle_deg == 0.0f) || !(w_dps == w_dps))
    {
        return 1U;
    }

    w = CMotion_Abs(w_dps);
    if (w < CMOTION_MIN_W) { w = CMOTION_MIN_W; }
    if (w > s_w_max) { w = s_w_max; }

    CMotion_Begin(CMOVE_TURN, angle_deg, w, timeout_ms);
    return 0U;
}

uint8_t ChassisMotion_SetVelocity(float v_mms, float w_dps)
{
    if ((s_chassis == NULL) || (s_state == CMOTION_RUN))
    {
        return (s_chassis == NULL) ? 1U : 2U;
    }
    CMotion_Begin(CMOVE_VELOCITY, 0.0f, 0.0f, 0U);
    s_timeout_ms = 0xFFFFFFFFU; /* 不自动超时, 由调用方 Stop */
    return Chassis_SetVelocity(s_chassis, v_mms, w_dps);
}

void ChassisMotion_Stop(void)
{
    uint32_t primask;

    if (s_chassis == NULL)
    {
        return;
    }
    /* P1-4: 状态与 Chassis 请求一起落地, 嵌套调用不打开调用者已关闭的中断。 */
    primask = __get_PRIMASK();
    __disable_irq();
    if (s_state == CMOTION_RUN)
    {
        s_state        = CMOTION_DONE;
        s_report.state = CMOTION_DONE;
        s_report.achieved   = s_progress;
        s_report.error      = s_target - s_progress;
        s_report.elapsed_ms = HAL_GetTick() - s_start_ms;
        s_action       = CMOVE_IDLE;
    }
    (void)Chassis_Stop(s_chassis);
    __set_PRIMASK(primask);
}

void ChassisMotion_Hold(void)
{
    uint32_t primask;

    if (s_chassis == NULL)
    {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    s_state  = CMOTION_IDLE;
    s_action = CMOVE_IDLE;
    (void)Chassis_Hold(s_chassis);
    __set_PRIMASK(primask);
}

void ChassisMotion_Tick(void)
{
    float x, y, yaw;
    float dx, dy;
    float err, w_cmd;

    if ((s_chassis == NULL) || (s_state != CMOTION_RUN))
    {
        return;
    }

    /* 超时检查(优先级最高) */
    if ((s_timeout_ms != 0xFFFFFFFFU) &&
        ((HAL_GetTick() - s_start_ms) >= s_timeout_ms))
    {
        CMotion_Finish(CMOTION_TIMEOUT);
        return;
    }

    ChassisMotion_GetPose(&x, &y, &yaw);

    dx = x - s_start_x;
    dy = y - s_start_y;

    switch (s_action)
    {
        case CMOVE_STRAIGHT:
        {
            /* 沿起点朝向的投影 = 有符号前进距离 */
            float rad = s_start_yaw * CMOTION_DEG2RAD;
            float along = dx * cosf(rad) + dy * sinf(rad);
            float dir = CMotion_Sign(s_target);
            float remaining = (s_target - along) * dir;   /* 沿运动方向的剩余量 */
            float v_cmd;

            s_progress = along;

            if (remaining <= s_pos_tol)
            {
                s_report.error = s_target - along;
                CMotion_Finish(CMOTION_DONE);
                return;
            }

            /* P0-4: 梯形速度 —— 接近目标时按 v=sqrt(2*a*s) 减速,
               并扣掉指令延迟对应的"还会多走"的距离 */
            v_cmd = s_speed;
            {
                float decel = sqrtf(2.0f * s_acc * remaining);
                if (decel < v_cmd) { v_cmd = decel; }
            }
            v_cmd -= v_cmd * s_lag_s;          /* 等效提前量 */
            if (v_cmd < CMOTION_MIN_V) { v_cmd = CMOTION_MIN_V; }
            if (v_cmd > s_speed)       { v_cmd = s_speed; }

            /* 航向保持: 编码器航向误差 -> 角速度修正 */
            err   = CMotion_WrapDeg(s_heading_ref_deg - yaw);
            w_cmd = s_head_kp * err;
            if (s_head_kd > 0.0f)
            {
                /* Tick 周期 5ms; D 项对编码器航向量化噪声敏感, 默认 Kd=0 */
                w_cmd += s_head_kd * ((err - s_head_last_err) / 0.005f);
            }
            s_head_last_err = err;
            if (w_cmd > s_head_max)  { w_cmd = s_head_max; }
            if (w_cmd < -s_head_max) { w_cmd = -s_head_max; }

            (void)Chassis_SetVelocity(s_chassis, dir * v_cmd, w_cmd);
            break;
        }

        case CMOVE_TURN:
        {
            /* P0-5: 累积未折返的转角 */
            float dnow = CMotion_WrapDeg(yaw - s_last_yaw);
            float dir  = CMotion_Sign(s_target);
            float remaining;
            float w_cmd_t;

            s_last_yaw = yaw;
            s_turn_accum = s_turn_accum + dnow;

            s_progress = s_turn_accum;
            remaining  = (s_target - s_turn_accum) * dir;

            if (remaining <= s_ang_tol)
            {
                s_report.error = s_target - s_turn_accum;
                CMotion_Finish(CMOTION_DONE);
                return;
            }

            /* P0-4: 转向同样减速 */
            w_cmd_t = s_speed;
            {
                float decel = sqrtf(2.0f * s_acc_w * remaining);
                if (decel < w_cmd_t) { w_cmd_t = decel; }
            }
            w_cmd_t -= w_cmd_t * s_lag_s;
            if (w_cmd_t < CMOTION_MIN_W) { w_cmd_t = CMOTION_MIN_W; }
            if (w_cmd_t > s_speed)       { w_cmd_t = s_speed; }

            (void)Chassis_SetVelocity(s_chassis, 0.0f, dir * w_cmd_t);
            break;
        }

        case CMOVE_VELOCITY:
        default:
            /* 速度模式: 由调用方自行停止, 这里只累计走过的距离 */
            s_progress = sqrtf(dx * dx + dy * dy);
            break;
    }
}

/**
  * @brief  当前动作是否已停止(含正常完成 / 超时 / 故障)
  * @note   P0-3: 这只是"不再动"的语义, 不能用来判断"达成目标"。
  *         判成功请用 ChassisMotion_Succeeded()。
  */
bool ChassisMotion_IsDone(void)
{
    return (s_state == CMOTION_DONE) ||
           (s_state == CMOTION_TIMEOUT) ||
           (s_state == CMOTION_FAULT) ||
           (s_state == CMOTION_IDLE);
}

bool ChassisMotion_Succeeded(void)
{
    return (s_state == CMOTION_DONE);
}

ChassisMotionState_e ChassisMotion_GetState(void)
{
    return s_state;
}

void ChassisMotion_GetReport(ChassisMotionReport_t *out)
{
    if (out != NULL)
    {
        *out = s_report;
    }
}