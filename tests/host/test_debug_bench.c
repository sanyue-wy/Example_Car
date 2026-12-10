/* Exercise the real console with fake clock, UART input and actuators only. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "app.h"
#include "at8236.h"
#include "bucket.h"
#include "chassis.h"
#include "chassis_motion.h"
#include "dc_motor.h"
#include "debug_bench.h"
#include "lift.h"

UART_PortObject uart1_port;
static AT8236_Object board;
static Chassis_Object chassis;
static Elevating_Object lift = { .initialized = 1U };
static uint32_t now, irq;
static bool chassis_present, lift_enabled, servo_enabled;
static uint16_t servo_angle;
static unsigned servo_calls, zero_calls, lift_calls, motion_calls;
static ChassisMotionState_e motion;
static float height;
uint32_t HAL_GetTick(void) { return now; }
uint32_t __get_PRIMASK(void) { return irq; }
void __disable_irq(void) { irq = 1U; }
void __set_PRIMASK(uint32_t state) { irq = state; }
void AppLog_Printf(const char *fmt, ...) { (void)fmt; }
AT8236_Object *App_GetBoard(void) { return chassis_present ? &board : NULL; }
const Chassis_Object *App_GetChassis(void) { return chassis_present ? &chassis : NULL; }
uint8_t AT8236_HasFreshTotals(const AT8236_Object *bd, uint32_t at, uint32_t limit)
{
    return bd && bd->totals_valid && at - bd->last_total_rx_ms <= limit;
}
uint8_t AT8236_SetSpeedArray(AT8236_Object *bd, const int16_t cmd[AT8236_MOTOR_NUM])
{
    assert(bd && cmd[0] != 0); return 0U;
}
void Chassis_GetOdometry(const Chassis_Object *ch, Chassis_Odometry_t *odom) { (void)ch; (void)odom; }
void Chassis_SetExternalControl(Chassis_Object *ch, uint8_t enabled) { ch->external_control = enabled; }
void ChassisMotion_Hold(void) { motion = CMOTION_IDLE; chassis.hold_pending = 1U; chassis.external_control = 0U; }
uint8_t ChassisMotion_MoveStraight(float mm, float speed, uint32_t timeout)
{
    assert(chassis.enabled && mm != 0.0f && speed != 0.0f && timeout != 0U);
    ++motion_calls; motion = CMOTION_RUN; return 0U;
}
bool ChassisMotion_IsDone(void) { return motion != CMOTION_RUN; }
bool ChassisMotion_Succeeded(void) { return motion == CMOTION_DONE; }
void DC_Motor_Enable(DC_MotorId_e id, bool enable)
{
    if (id == DC_MOTOR_LIFT) { lift_enabled = enable; }
    else { chassis.enabled = enable; }
}
bool DC_Motor_AnyStall(void) { return false; }
bool Bucket_EnableOutput(void) { servo_enabled = true; return true; }
bool Bucket_IsReady(void) { return true; }
uint8_t Bucket_SetAngle(uint16_t angle) { assert(servo_enabled); servo_angle = angle; ++servo_calls; return 0U; }
bool Bucket_IsDone(void) { return true; }
void Bucket_Disarm(void) { servo_enabled = false; }
Elevating_Object *Lift_GetObject(void) { return &lift; }
uint8_t Lift_GetFault(void) { return 0U; }
float Lift_GetHeight(void) { return height; }
int32_t Lift_GetCount(void) { return 0; }
void Lift_SetZero(void) { assert(!lift_enabled); height = 0.0f; ++zero_calls; }
void Lift_Stop(void) { }
uint8_t Lift_SetSpeedMmS(float mmps) { assert(lift_enabled && (mmps == 2.0f || mmps == -2.0f)); ++lift_calls; return 0U; }
uint8_t Lift_SetHeight(float mm) { assert(lift_enabled && mm == 10.0f); ++lift_calls; return 0U; }
bool Lift_HasReached(float mm, float tol) { return height >= mm - tol && height <= mm + tol; }

static void rx(const char *line)
{
    uart1_port.on_rx(&uart1_port, (uint8_t *)line, (uint16_t)strlen(line));
}
static void at(uint32_t ms, bool frame)
{
    now = ms;
    if (frame) { board.totals_valid = 1U; board.last_total_rx_ms = ms; ++board.stats.total_frames; }
    DebugBench_Run(ms);
}

int main(void)
{
    DebugBench_Init();
    at(0U, false);
    assert(!chassis.enabled && !lift_enabled && !servo_enabled);

    rx("RUN\r"); at(1U, false);
    assert(servo_calls == 0U && motion_calls == 0U);
    rx("SERVO ZERO\r"); at(2U, false);
    rx("\n"); /* CR and LF can be delivered by separate interrupts. */
    now = 7U; DebugBench_ControlTick(now);
    assert(servo_enabled && servo_angle == BUCKET_ANG_ZERO);
    at(702U, false);

    rx("LIFT JOG +\r"); at(703U, false);
    assert(lift_calls == 0U);
    rx("LIFT ZERO\r"); at(704U, false);
    assert(zero_calls == 1U && !lift_enabled);
    rx("LIFT JOG -\r"); at(705U, false);
    assert(lift_calls == 0U);
    rx("LIFT JOG +\r"); at(706U, false);
    assert(lift_calls == 1U && lift_enabled);
    /* Foreground stalls; the control tick still cuts output. */
    now = 806U; DebugBench_ControlTick(now);
    assert(!lift_enabled && !servo_enabled);
    at(807U, false);
    at(4807U, false);

    rx("LIFT ZERO\r"); at(4808U, false);
    rx("LIFT TEST\r"); at(4809U, false);
    assert(lift_calls == 2U && lift_enabled);
    height = 10.0f;
    at(4810U, false);
    assert(!lift_enabled);

    rx("SERVO SWING\r"); at(4811U, false);
    assert(servo_enabled && servo_angle == BUCKET_ANG_ZERO);
    for (uint32_t ms = 4861U; ms <= 5511U; ms += 50U) { at(ms, false); }
    assert(servo_angle == BUCKET_ANG_ZERO + 30U);
    for (uint32_t ms = 5561U; ms <= 6211U; ms += 50U) { at(ms, false); }
    assert(servo_angle == BUCKET_ANG_ZERO - 30U);
    for (uint32_t ms = 6261U; ms <= 6911U; ms += 50U) { at(ms, false); }
    assert(servo_angle == BUCKET_ANG_ZERO);
    for (uint32_t ms = 6961U; ms <= 7611U; ms += 50U) { at(ms, false); }
    assert(servo_enabled);

    /* The console keeps the servo output armed at center until an explicit stop. */
    assert(servo_enabled);
    rx("X\r"); at(8413U, false);
    assert(!servo_enabled);

    /* Reset feedback stop guard baseline before route test. */
    at(11000U, true);
    for (uint32_t ms = 11100U; ms <= 11900U; ms += 100U) { at(ms, true); }

    chassis_present = true;
    chassis.hold_pending = 0U;
    for (uint32_t ms = 12000U; ms <= 12800U; ms += 100U) { at(ms, true); }
    rx("LIFT ZERO\r"); at(12801U, true);
    rx("RUN\r"); at(12802U, true); at(12803U, true); /* fixed lift +10mm */
    height = 10.0f;
    at(12804U, true); /* lift target reached, lift stopped */
    at(12805U, true); /* servo center */
    at(13506U, true); /* servo +30 */
    at(14207U, true); /* servo center */
    at(14908U, true); /* servo -30 */
    at(15609U, true); /* servo center */
    at(16310U, true); /* route done */
    assert(!lift_enabled && servo_enabled && servo_angle == BUCKET_ANG_ZERO);
    for (uint32_t ms = 16400U; ms <= 17200U; ms += 100U) { at(ms, true); }
    assert(motion_calls == 0U && servo_calls >= 9U);
    chassis.hold_pending = 0U;
    board.encoder_total[0]++;
    for (uint32_t ms = 17400U; ms <= 18200U; ms += 100U) { at(ms, true); }
    rx("D\r"); at(18201U, true);
    assert(chassis.enabled && motion_calls == 1U);
    rx("X"); now = 18206U; DebugBench_ControlTick(now);
    assert(!chassis.enabled && chassis.hold_pending);
    at(18207U, true);
    assert(motion_calls == 1U);
    puts("ALL PASS: Debug console startup/zero/jog/lease/feedback-loss/stop input");
    return 0;
}
