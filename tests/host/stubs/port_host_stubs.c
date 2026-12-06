/*
 * port_host_stubs.c - 宿主桩测试: 业务层 + btdbg 核心的桩实现
 *
 * 说明: 宿主测试不链接真实业务模块, 也不链接 btdbg_core.c;
 *       这里给出最小实现并记录关键调用供测试断言.
 */
#include "port_example_car.h"     /* btdbg_core.h 类型 */
#include "port_host_shim.h"

#include <string.h>

/*==============================================================================
 * 可观测的桩状态 (供 test 断言)
 *============================================================================*/
const BtDbg_Config_t *g_stub_cfg = 0;

btdbg_state_t g_stub_state = (btdbg_state_t)0;
uint8_t       g_stub_reason = 0;
int           g_stub_state_calls = 0;
int           g_stub_notify_calls = 0;
int           g_stub_rx_bytes = 0;

/* 业务侧记录 */
float  g_stub_motor_speed_pct_last = -1.0f;
int    g_stub_turn_calls = 0;
int    g_stub_straight_calls = 0;
int    g_stub_hold_calls = 0;
int    g_stub_bucket_angle = -1;
int    g_stub_bucket_armed = 1;      /* 测试默认已 Arm */
float  g_stub_lift_target = -1.0f;
float  g_stub_lift_speed  = -1.0f;

/*==============================================================================
 * HAL / USART1 整帧异步入队
 *============================================================================*/
uint32_t g_stub_tick = 1000u;
uint32_t HAL_GetTick(void) { return g_stub_tick; }
uint32_t g_stub_primask = 0u;
uint32_t __get_PRIMASK(void) { return g_stub_primask; }
void __disable_irq(void) { g_stub_primask = 1u; }
void __set_PRIMASK(uint32_t value) { g_stub_primask = value; }

/* 协议帧捕获: 供 test_port_example_car.c 的"真实核心 + 完整 COBS/CRC 帧"用例
 * 回读核心发出的应答/事件帧. 普通桩测试不读取, 无副作用. */
uint8_t  g_stub_tx_frames[32][BTDBG_MAX_FRAME];
uint16_t g_stub_tx_lens[32];
int      g_stub_tx_count = 0;

void Stub_ClearTx(void) { g_stub_tx_count = 0; }

bool DrvUart1_WriteFrameAsync(const uint8_t *frame, uint16_t len, bool is_priority)
{
    (void)is_priority;
    if (g_stub_tx_count < 32 && len <= BTDBG_MAX_FRAME)
    {
        memcpy(g_stub_tx_frames[g_stub_tx_count], frame, len);
        g_stub_tx_lens[g_stub_tx_count] = len;
        g_stub_tx_count++;
    }
    return true;
}

/*==============================================================================
 * USART1 端口 / 板对象
 *============================================================================*/
int g_stub_at8236_stop_calls = 0;
int32_t g_stub_encoder_total = 0;
int32_t g_stub_encoder_wheel_totals[AT8236_MOTOR_NUM] = {0, 0, 0, 0};
int g_stub_encoder_wheel_mode = 0;
static struct AT8236_Object s_board;
Chassis_Object g_stub_chassis;
UART_PortObject uart1_port;
uint8_t g_stub_uart_busy = 0u;
uint8_t g_stub_board_online = 1u;
uint32_t g_stub_board_last_rx_ms = 1000u;
uint8_t UART_Port_TxBusy(UART_PortObject *port) { (void)port; return g_stub_uart_busy; }
uint8_t AT8236_IsOnline(const AT8236_Object *dev, uint32_t now, uint32_t timeout)
{ (void)dev; return g_stub_board_online && (uint32_t)(now - g_stub_board_last_rx_ms) <= timeout; }

struct AT8236_Object *App_GetBoard(void) { return &s_board; }
const Chassis_Object *App_GetChassis(void) { return &g_stub_chassis; }
/* 默认持续有效反馈保留旧回归; 显式失效/时间戳模式覆盖真实准入路径。 */
int g_stub_fresh_mode = 1;
uint8_t AT8236_HasFreshTotals(const AT8236_Object *dev, uint32_t now, uint32_t timeout)
{
    if (g_stub_fresh_mode == 1) { return 1u; }
    if (g_stub_fresh_mode == 0) { return 0u; }
    return (uint8_t)(dev->last_total_rx_ms != 0u &&
                    (uint32_t)(now - dev->last_total_rx_ms) <= timeout);
}
void Chassis_SetExternalControl(Chassis_Object *chassis, uint8_t enabled)
{
    if (chassis != NULL) { chassis->external_control = enabled; }
}

static float stub_max_abs(const int16_t *arr)
{
    int i;
    int16_t m = 0;
    for (i = 0; i < AT8236_MOTOR_NUM; i++)
    {
        int16_t a = (arr[i] < 0) ? (int16_t)(-arr[i]) : arr[i];
        if (a > m) { m = a; }
    }
    return (float)m;
}
uint8_t g_stub_motor_result = 0u;
int g_stub_motor_send_calls;
int16_t g_stub_motor_targets[AT8236_MOTOR_NUM];
uint8_t AT8236_SetSpeedArray(struct AT8236_Object *dev, const int16_t *speed)
{
    (void)dev;
    g_stub_motor_send_calls++;
    if (g_stub_motor_result != 0u) { return g_stub_motor_result; }
    memcpy(g_stub_motor_targets, speed, sizeof(g_stub_motor_targets));
    g_stub_motor_speed_pct_last = stub_max_abs(speed);
    return 0u;
}
uint8_t AT8236_SetPwmArray(struct AT8236_Object *dev, const int16_t *pwm)
{
    (void)dev;
    g_stub_motor_send_calls++;
    if (g_stub_motor_result != 0u) { return g_stub_motor_result; }
    memcpy(g_stub_motor_targets, pwm, sizeof(g_stub_motor_targets));
    g_stub_motor_speed_pct_last = stub_max_abs(pwm);
    return 0u;
}
uint8_t AT8236_Stop(struct AT8236_Object *dev)
{ (void)dev; g_stub_at8236_stop_calls++; return 0u; }
float g_stub_chassis_kp = -1.0f, g_stub_chassis_ki, g_stub_chassis_kd;
int g_stub_pid_calls;
uint8_t g_stub_pid_result;
uint8_t AT8236_ConfigPID(struct AT8236_Object *dev, float kp, float ki, float kd)
{
    g_stub_pid_calls++;
    if (g_stub_pid_result != 0u) { return g_stub_pid_result; }
    g_stub_chassis_kp = kp; g_stub_chassis_ki = ki; g_stub_chassis_kd = kd;
    dev->last_total_rx_ms = 0u;
    return 0u;
}
int g_stub_upload_calls = 0;
uint8_t g_stub_upload_result = 0u;
uint8_t g_stub_upload_args[3];
uint8_t AT8236_SetUpload(struct AT8236_Object *dev, uint8_t a, uint8_t b, uint8_t c)
{
    (void)dev;
    g_stub_upload_calls++;
    g_stub_upload_args[0] = a;
    g_stub_upload_args[1] = b;
    g_stub_upload_args[2] = c;
    return g_stub_upload_result;
}
int32_t AT8236_GetEncoderTotal(const struct AT8236_Object *dev, uint8_t index)
{
    (void)dev;
    if ((g_stub_encoder_wheel_mode != 0) && (index < AT8236_MOTOR_NUM))
    {
        return g_stub_encoder_wheel_totals[index];
    }
    return g_stub_encoder_total;
}

/*==============================================================================
 * 业务层桩
 *============================================================================*/
int g_stub_motion_state = CMOTION_IDLE;
int g_stub_chassis_stop_calls = 0;
void ChassisMotion_Hold(void)
{
    g_stub_hold_calls++;
    g_stub_chassis.external_control = 0u;
    g_stub_motion_state = CMOTION_IDLE;
}
int g_stub_brake_coast_calls = 0;
uint8_t Chassis_BrakeAndCoast(Chassis_Object *chassis)
{
    g_stub_brake_coast_calls++;
    if (chassis != NULL) { chassis->external_control = 0u; }
    g_stub_motion_state = CMOTION_IDLE;
    return 0u;
}
void ChassisMotion_Stop(void)
{
    g_stub_chassis_stop_calls++;
    if (g_stub_motion_state == CMOTION_RUN) { g_stub_motion_state = CMOTION_DONE; }
}
uint8_t ChassisMotion_MoveStraight(float dist_mm, float v_mms, uint32_t t)
{
    (void)dist_mm; (void)v_mms; (void)t;
    g_stub_straight_calls++;
    return 0u;
}
uint8_t ChassisMotion_Turn(float angle_deg, float w_dps, uint32_t t)
{
    (void)angle_deg; (void)w_dps; (void)t;
    g_stub_turn_calls++;
    return 0u;
}
float g_stub_straight_v_max = -1.0f;
float g_stub_straight_acc = -1.0f;
float g_stub_straight_pos_tol = -1.0f;
float g_stub_straight_lag = -1.0f;
float g_stub_heading_kp = -1.0f;
float g_stub_heading_kd = -1.0f;
float g_stub_chassis_v_limit = -1.0f;
float g_stub_chassis_w_limit = -1.0f;
void ChassisMotion_SetStraightTuning(float v_max_mms, float acc_mmps2,
                                     float pos_tol_mm, float lag_s)
{
    g_stub_straight_v_max = v_max_mms;
    g_stub_straight_acc = acc_mmps2;
    g_stub_straight_pos_tol = pos_tol_mm;
    g_stub_straight_lag = lag_s;
}
void ChassisMotion_SetTurnTuning(float w_max_dps, float acc_dps2, float ang_tol_deg)
{
    (void)w_max_dps; (void)acc_dps2; (void)ang_tol_deg;
}
void ChassisMotion_SetHeadingTuning(float kp, float kd, float max_dps)
{
    (void)max_dps;
    g_stub_heading_kp = kp;
    g_stub_heading_kd = kd;
}
void Chassis_SetLimits(Chassis_Object *chassis, float max_linear_mmps,
                       float max_angular_dps)
{
    (void)chassis;
    g_stub_chassis_v_limit = max_linear_mmps;
    g_stub_chassis_w_limit = max_angular_dps;
}
int  ChassisMotion_GetState(void) { return g_stub_motion_state; }
void ChassisMotion_GetReport(ChassisMotionReport_t *out)
{ if (out != NULL) { out->target = 0.0f; out->achieved = 0.0f; } }
static bool s_stub_estop;
int g_stub_emergency_stop_calls = 0;
void DC_Motor_EmergencyStopAll(void)
{ s_stub_estop = true; g_stub_emergency_stop_calls++; }
int  g_stub_chassis_enable_calls = 0;
static bool s_stub_estop = false;
void DC_Motor_ClearFaults(void) { s_stub_estop = false; }
bool DC_Motor_IsEmergencyStopped(void) { return s_stub_estop; }
void DC_Motor_Enable(int id, bool enable)
{ (void)id; if (enable) { g_stub_chassis_enable_calls++; g_stub_chassis.enabled = 1u; } }
int g_stub_lift_stop_calls = 0;
void Lift_Stop(void) { g_stub_lift_stop_calls++; }
uint8_t Lift_SetHeight(float mm) { g_stub_lift_target = mm; return 0u; }
uint8_t Lift_SetSpeedMmS(float mm_s) { g_stub_lift_speed = mm_s; return 0u; }
int     g_stub_lift_zero_calls = 0;
void    Lift_SetZero(void) { g_stub_lift_zero_calls++; }
float  g_stub_lift_pos_kp = -1.0f, g_stub_lift_spd_kp = -1.0f;
void Lift_SetPosGains(float kp, float ki, float kd)
{ (void)ki; (void)kd; g_stub_lift_pos_kp = kp; }
void Lift_SetSpeedGains(float kp, float ki, float kd)
{ (void)ki; (void)kd; g_stub_lift_spd_kp = kp; }
void Bucket_Arm(void) { g_stub_bucket_armed = 1; }
void Bucket_Disarm(void) { g_stub_bucket_armed = 0; }
bool Bucket_IsArmed(void) { return g_stub_bucket_armed != 0; }
uint8_t Bucket_SetAngle(uint16_t deg) { g_stub_bucket_angle = (int)deg; return 0u; }

/*==============================================================================
 * btdbg 核心桩
 *   定义 BTDBG_HOST_REAL_CORE 时改用真实 btdbg_core.c, 本段桩必须整体排除,
 *   否则同名强符号冲突. 此时 g_stub_cfg 保持 NULL, 用例据此确认走的是真实核心.
 *============================================================================*/
#ifndef BTDBG_HOST_REAL_CORE
void BtDbg_Init(const BtDbg_Config_t *cfg)
{
    static BtDbg_Config_t s_cfg;

    s_cfg = *cfg;
    g_stub_cfg = &s_cfg;
}
void BtDbg_RxByte(uint8_t b) { (void)b; g_stub_rx_bytes++; }
void BtDbg_Poll(void) { }
bool BtDbg_IsSessionActive(void) { return false; }
bool BtDbg_IsWatchdogArmed(void) { return false; }
uint32_t BtDbg_GetTxDrops(void) { return 0u; }
void BtDbg_NotifyMotionDone(void) { g_stub_notify_calls++; }
void BtDbg_SetState(btdbg_state_t state, uint8_t reason)
{
    g_stub_state = state;
    g_stub_reason = reason;
    g_stub_state_calls++;
}
void BtDbg_SendTelemetry(uint8_t ch, const float *vals, uint16_t n)
{
    (void)ch; (void)vals; (void)n;
}
bool BtDbg_TelemetryDue(uint8_t ch) { (void)ch; return false; }

static btdbg_stats_t s_stats;
const btdbg_stats_t *BtDbg_GetStats(void) { return &s_stats; }
#endif /* !BTDBG_HOST_REAL_CORE */
