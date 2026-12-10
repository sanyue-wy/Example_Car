#include "debug_config.h"

#if (bench_debug == 1)
#include "debug_bench.h"
#include "app.h"
#include "app_config.h"
#include "app_log.h"
#include "at8236.h"
#include "bench_cmd.h"
#include "bucket.h"
#include "chassis.h"
#include "chassis_motion.h"
#include "dc_motor.h"
#include "debug_stop_guard.h"
#include "drv_uart.h"
#include "lift.h"
#include "main.h"

#define LOG(...) AppLog_Printf(__VA_ARGS__)
#define BENCH_LINE_MAX         32U
#define BENCH_WATCH_MS        250U
#define BENCH_DIST_TIMEOUT_MS 8000U
#define BENCH_STOP_TIMEOUT_MS 4000U
#define BENCH_LOOP_LEASE_MS    100U   /* 前台卡住但定时器还在跑时, 撤销执行器输出 */
#define BENCH_LIFT_JOG_MMPS   2.0f
#define BENCH_LIFT_JOG_MS     300U
#define BENCH_LIFT_MARGIN_MM  1.0f
#define BENCH_LIFT_TOL_MM     0.5f
#define BENCH_LIFT_TIMEOUT_MS 8000U
#define BENCH_SERVO_SETTLE_MS (BUCKET_MOVE_MS + 300U)
#define BENCH_LIFT_TEST_MM      10.0f
#define BENCH_SERVO_SWING_DEG   30U
#define BENCH_SERVO_ANGLE_MAX  240U
#define BENCH_RUN_SETTLE_MS    (BUCKET_MOVE_MS + 300U)

/* 固定流程参数在这里改；中位/行程等机械标定仍来自 app_config.h。 */
typedef enum { STEP_ANGLE, STEP_WAIT, STEP_DRIVE, STEP_LIFT } StepKind;
typedef struct { StepKind kind; int16_t value; uint16_t speed; uint32_t ms; } Step;
static const Step s_route[] = {
    { STEP_LIFT,   10,                   0U, BENCH_LIFT_TIMEOUT_MS },
    { STEP_ANGLE,  BUCKET_ANG_ZERO,      0U, BENCH_SERVO_SETTLE_MS },
    { STEP_ANGLE,  BUCKET_ANG_ZERO + BENCH_SERVO_SWING_DEG, 0U, BENCH_SERVO_SETTLE_MS },
    { STEP_ANGLE,  BUCKET_ANG_ZERO,      0U, BENCH_SERVO_SETTLE_MS },
    { STEP_ANGLE,  BUCKET_ANG_ZERO - BENCH_SERVO_SWING_DEG, 0U, BENCH_SERVO_SETTLE_MS },
    { STEP_ANGLE,  BUCKET_ANG_ZERO,      0U, BENCH_SERVO_SETTLE_MS },
};
_Static_assert((BUCKET_ANG_ZERO >= BENCH_SERVO_SWING_DEG) &&
               (BUCKET_ANG_ZERO + BENCH_SERVO_SWING_DEG <= BENCH_SERVO_ANGLE_MAX),
               "bench servo swing out of command range");

/* 串口回调只收行或置中止标志。任何运动时非换行字节都请求中止，
 * 行尾 CR/LF 分帧到达不会误停；主循环以原子快照消费单行。 */
static struct {
    volatile char line[BENCH_LINE_MAX];
    volatile uint8_t len, ready, busy, abort, lease_tripped;
    volatile uint32_t foreground_ms;
} s_rx;

typedef enum {
    BENCH_IDLE, BENCH_ENCODER, BENCH_MOTOR, BENCH_DIST, BENCH_ROUTE,
    BENCH_SERVO, BENCH_LIFT_JOG, BENCH_LIFT_TEST, BENCH_STOPPING
} BenchState;

static struct {
    BenchState state;
    uint32_t deadline, next_report;
    uint8_t index, entered, drive_stopping, lift_zero;
    int8_t jog_sign;
    const char *stop_result;
    StopGuard stop;
} s;

static Chassis_Object *bench_chassis(void)
{
    return (Chassis_Object *)App_GetChassis();
}

static void bench_rx(UART_PortObject *port, uint8_t *data, uint16_t size)
{
    (void)port;
    if (data == NULL || size == 0U) { s_rx.abort = 1U; return; }
    for (uint16_t i = 0U; i < size; ++i)
    {
        char c = (char)data[i];
        if (c == '\r' || c == '\n')
        {
            if (s_rx.len != 0U && !s_rx.abort) { s_rx.ready = 1U; }
        }
        else if (s_rx.busy || s_rx.ready || s_rx.len >= BENCH_LINE_MAX)
        {
            s_rx.abort = 1U;
        }
        else if (!s_rx.abort)
        {
            s_rx.line[s_rx.len++] = c;
        }
    }
}

static void bench_rx_error(UART_PortObject *port)
{
    (void)port;
    s_rx.abort = 1U;
}

static bool bench_expired(uint32_t now)
{
    return (int32_t)(now - s.deadline) >= 0;
}

static bool bench_fresh(uint32_t now)
{
    return AT8236_HasFreshTotals(App_GetBoard(), now, STOP_GUARD_FRESH_MS) != 0U;
}

/* Bench 的 hold 映射到零 PWM；禁用后控制节拍优先重试并周期补发。
 * 主循环调用时应关中断；5ms 控制中断也可直接请求。 */
static void bench_cut_drive(void)
{
    ChassisMotion_Hold();
    DC_Motor_Enable(DC_MOTOR_FL, false);
}

static void bench_request_coast(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    bench_cut_drive();
    __set_PRIMASK(irq);
    StopGuard_Request(&s.stop);
}

static bool bench_coast_submitted(void)
{
    const Chassis_Object *ch = App_GetChassis();
    return ch != NULL && !ch->hold_pending && !ch->coast_pending;
}

static void bench_observe_stop(void)
{
    AT8236_Object *bd = App_GetBoard();
    StopGuard_Sample sample = {0};
    uint32_t irq = __get_PRIMASK();
    uint32_t now;
    bool submitted;

    __disable_irq();
    submitted = bench_coast_submitted();
    if (bd != NULL)
    {
        sample.valid = (uint8_t)(bd->totals_valid && bd->stats.total_frames != 0U);
        sample.received_ms = bd->last_total_rx_ms;
        sample.sequence = bd->stats.total_frames;
        for (uint8_t i = 0U; i < AT8236_MOTOR_NUM; ++i) { sample.count[i] = bd->encoder_total[i]; }
    }
    now = HAL_GetTick();
    __set_PRIMASK(irq);
    /* 先确认停车帧已提交，再采集静止窗口；等待时不把旧计数当作停车证据。 */
    StopGuard_Observe(&s.stop, now, submitted ? &sample : NULL);
}

static bool bench_still(void)
{
    return bench_coast_submitted() && s.stop.state == STOP_GUARD_STILL;
}

static void bench_idle(void)
{
    s.state = BENCH_IDLE;
    s_rx.busy = 0U;
}

static void bench_stop_lift(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    Lift_Stop();
    DC_Motor_Enable(DC_MOTOR_LIFT, false);
    __set_PRIMASK(irq);
}

void DebugBench_ControlTick(uint32_t now)
{
    if (s_rx.busy && !s_rx.lease_tripped &&
        (s_rx.abort || (uint32_t)(now - s_rx.foreground_ms) >= BENCH_LOOP_LEASE_MS))
    {
        s_rx.lease_tripped = 1U;
        bench_cut_drive();
        bench_stop_lift();
        Bucket_Disarm();
    }
}

static void bench_stop_all(const char *why, uint32_t now)
{
    bench_request_coast();
    bench_stop_lift();
    Bucket_Disarm();
    s.stop_result = why;
    s.deadline = now + BENCH_STOP_TIMEOUT_MS;
    s.state = BENCH_STOPPING;
    s_rx.busy = 1U;
    LOG("[bench] %s; stop requested\r\n", why);
}

static void bench_help(void)
{
    LOG("[bench] HELP | S status | E encoders | STOP or X | R idle\r\n");
    LOG("[bench] RUN (lift +10mm, servo zero/+30/-30/zero)\r\n");
    LOG("[bench] SERVO ZERO | SERVO SWING | LIFT ZERO | LIFT JOG +|- | LIFT TEST (+10mm)\r\n");
    LOG("[bench] M<1-4> [ms] [mmps] | D [mm] [mmps]\r\n");
}

static void bench_status(uint32_t now)
{
    const AT8236_Object *bd = App_GetBoard();
    const Chassis_Object *ch = App_GetChassis();
    Chassis_Odometry_t odom = {0};

    if (ch != NULL) { Chassis_GetOdometry(ch, &odom); }
    LOG("[bench] chassis=%u fresh=%u coastSubmitted=%u still=%u x=%ld y=%ld\r\n",
        (unsigned)(ch != NULL), (unsigned)bench_fresh(now), (unsigned)bench_coast_submitted(),
        (unsigned)bench_still(), (long)odom.x_mm, (long)odom.y_mm);
    LOG("[bench] MAll=%lu MSpd=%lu lift=%u zero=%u h_x100=%ld cnt=%ld fault=%u servo=%u\r\n",
        (unsigned long)(bd != NULL ? bd->stats.total_frames : 0U),
        (unsigned long)(bd != NULL ? bd->stats.speed_frames : 0U),
        (unsigned)Lift_GetObject()->initialized, (unsigned)s.lift_zero,
        (long)(Lift_GetHeight() * 100.0f), (long)Lift_GetCount(), (unsigned)Lift_GetFault(),
        (unsigned)Bucket_IsReady());
}

static bool bench_start_drive(int32_t mm, int16_t mmps, uint32_t ms, uint32_t now)
{
    uint32_t irq;
    uint8_t ret;
    if (!bench_still() || !bench_fresh(now)) { return false; }
    irq = __get_PRIMASK();
    __disable_irq();
    if (s_rx.abort || s_rx.lease_tripped) { __set_PRIMASK(irq); return false; }
    DC_Motor_Enable(DC_MOTOR_FL, true);
    ret = ChassisMotion_MoveStraight((float)mm, (float)mmps, ms);
    __set_PRIMASK(irq);
    return ret == 0U;
}

static bool bench_start_motor(const BenchCmd *cmd, uint32_t now)
{
    Chassis_Object *ch = bench_chassis();
    int16_t speed[AT8236_MOTOR_NUM] = {0};
    uint32_t irq;
    bool ok;
    if (ch == NULL || !bench_still() || !bench_fresh(now)) { return false; }
    speed[cmd->channel] = cmd->speed_mmps;
    irq = __get_PRIMASK();
    __disable_irq();
    if (s_rx.abort || s_rx.lease_tripped) { __set_PRIMASK(irq); return false; }
    DC_Motor_Enable(DC_MOTOR_FL, true);
    Chassis_SetExternalControl(ch, 1U); /* 暂停普通轮速输出, 不暂停反馈和停车任务 */
    ok = ch->external_control != 0U && AT8236_SetSpeedArray(App_GetBoard(), speed) == 0U;
    __set_PRIMASK(irq);
    return ok;
}

static bool bench_set_angle(uint16_t angle)
{
    uint32_t irq = __get_PRIMASK();
    bool ok;
    __disable_irq();
    ok = !s_rx.abort && !s_rx.lease_tripped &&
         Bucket_EnableOutput() && Bucket_SetAngle(angle) == 0U;
    __set_PRIMASK(irq);
    return ok;
}

static bool bench_can_lift(void)
{
    return Lift_GetObject()->initialized != 0U && s.lift_zero && Lift_GetFault() == 0U;
}

static bool bench_lift_inside(int8_t sign)
{
    float h = Lift_GetHeight();
    return (sign > 0) ? h < LIFT_TRAVEL_MAX_MM - BENCH_LIFT_MARGIN_MM : h > BENCH_LIFT_MARGIN_MM;
}

static bool bench_lift_start(int8_t sign, float value)
{
    uint32_t irq = __get_PRIMASK();
    uint8_t rc;

    __disable_irq();
    if (s_rx.abort || s_rx.lease_tripped) { __set_PRIMASK(irq); return false; }
    DC_Motor_Enable(DC_MOTOR_LIFT, true);
    rc = (sign == 0) ? Lift_SetHeight(value) : Lift_SetSpeedMmS((float)sign * value);
    __set_PRIMASK(irq);
    return rc == 0U;
}

static void bench_dispatch(const BenchCmd *cmd, uint32_t now)
{
    switch (cmd->type)
    {
        case BC_CMD_NONE: break;
        case BC_CMD_HELP: bench_help(); break;
        case BC_CMD_STATUS: bench_status(now); break;
        case BC_CMD_ENCODER:
            s.state = (s.state == BENCH_ENCODER) ? BENCH_IDLE : BENCH_ENCODER;
            s.next_report = now;
            break;
        case BC_CMD_STOP:
        case BC_CMD_RESET:
            bench_stop_all("operator stop", now);
            break;
        case BC_CMD_MOTOR:
            if (!bench_start_motor(cmd, now)) { bench_stop_all("[FAIL] motor start", now); break; }
            s.state = BENCH_MOTOR;
            s.deadline = now + cmd->duration_ms;
            break;
        case BC_CMD_DISTANCE:
            if (!bench_start_drive(cmd->distance_mm, cmd->speed_mmps, BENCH_DIST_TIMEOUT_MS, now))
            {
                bench_stop_all("[FAIL] distance start", now);
                break;
            }
            s.state = BENCH_DIST;
            s.deadline = now + BENCH_DIST_TIMEOUT_MS;
            break;
        case BC_CMD_RUN:
            if (!bench_can_lift() || !Lift_HasReached(0.0f, BENCH_LIFT_TOL_MM) ||
                !bench_lift_inside(1) || !bench_still() || !Bucket_IsReady())
            {
                LOG("[bench] [FAIL] RUN requires lift zero/bottom and +10mm margin, ready servo and stationary chassis\r\n");
                break;
            }
            s.state = BENCH_ROUTE;
            s.index = s.entered = s.drive_stopping = 0U;
            LOG("[bench] RUN: lift +10mm; servo center/+30/-30/center\r\n");
            break;
        case BC_CMD_SERVO_ZERO:
            if (!bench_set_angle(BUCKET_ANG_ZERO)) { bench_stop_all("[FAIL] servo start", now); break; }
            s.state = BENCH_SERVO;
            s.index = 0U;
            s.deadline = now + BENCH_SERVO_SETTLE_MS;
            break;
        case BC_CMD_SERVO_SWING:
            if (!Bucket_IsReady() || !bench_set_angle(BUCKET_ANG_ZERO))
            {
                bench_stop_all("[FAIL] servo swing start", now);
                break;
            }
            s.state = BENCH_SERVO;
            s.index = 1U;
            s.deadline = now + BENCH_SERVO_SETTLE_MS;
            break;
        case BC_CMD_LIFT_ZERO:
            if (!Lift_GetObject()->initialized || Lift_GetFault())
            {
                LOG("[bench] [FAIL] lift not ready or fault latched\r\n");
                break;
            }
            {
                uint32_t irq = __get_PRIMASK();
                __disable_irq();
                Lift_SetZero(); /* 操作者须先确认平台已在机械底部；本命令不移动。 */
                __set_PRIMASK(irq);
            }
            s.lift_zero = 1U;
            LOG("[bench] lift zero recorded at current position\r\n");
            break;
        case BC_CMD_LIFT_JOG_UP:
        case BC_CMD_LIFT_JOG_DOWN:
            s.jog_sign = (cmd->type == BC_CMD_LIFT_JOG_UP) ? 1 : -1;
            if (!bench_can_lift() || !bench_lift_inside(s.jog_sign))
            {
                LOG("[bench] [FAIL] jog requires confirmed zero, no fault and travel margin\r\n");
                break;
            }
            if (!bench_lift_start(s.jog_sign, BENCH_LIFT_JOG_MMPS))
            {
                bench_stop_all("[FAIL] jog start", now);
                break;
            }
            s.state = BENCH_LIFT_JOG;
            s.deadline = now + BENCH_LIFT_JOG_MS;
            break;
        case BC_CMD_LIFT_TEST:
            if (!bench_can_lift() || !Lift_HasReached(0.0f, BENCH_LIFT_TOL_MM) ||
                !bench_lift_inside(1))
            {
                LOG("[bench] [FAIL] LIFT TEST requires confirmed zero, bottom and +10mm travel margin\r\n");
                break;
            }
            if (!bench_lift_start(0, BENCH_LIFT_TEST_MM)) { bench_stop_all("[FAIL] lift start", now); break; }
            s.state = BENCH_LIFT_TEST;
            s.index = 0U;
            s.deadline = now + BENCH_LIFT_TIMEOUT_MS;
            break;
        default:
            bench_help();
            break;
    }
}

static void bench_run_route(uint32_t now)
{
    const Step *step;
    if (!bench_fresh(now))
    {
        bench_stop_all("[FAIL] route feedback lost", now);
        return;
    }
    if (s.index >= sizeof(s_route) / sizeof(s_route[0]))
    {
        LOG("[bench] RUN done; lift +10mm and servo swing complete\r\n");
        bench_idle();
        return;
    }
    step = &s_route[s.index];
    if (!s.entered)
    {
        bool ok = true;
        if (step->kind == STEP_ANGLE) { ok = bench_set_angle((uint16_t)step->value); }
        if (step->kind == STEP_LIFT)
        {
            ok = bench_can_lift() && bench_lift_inside(1) && bench_lift_start(0, BENCH_LIFT_TEST_MM);
        }
        if (!ok) { bench_stop_all("[FAIL] route step start", now); return; }
        s.deadline = now + step->ms;
        s.entered = 1U;
        LOG("[bench] RUN step %u\r\n", (unsigned)s.index + 1U);
        return;
    }

    if (step->kind == STEP_LIFT)
    {
        if (Lift_GetFault())
        {
            bench_stop_all("[FAIL] route lift fault", now);
            return;
        }
        if (Lift_HasReached(BENCH_LIFT_TEST_MM, BENCH_LIFT_TOL_MM))
        {
            bench_stop_lift();
            LOG("[bench] lift target +10mm reached, h_x100=%ld\r\n", (long)(Lift_GetHeight() * 100.0f));
        }
        else if (bench_expired(now))
        {
            bench_stop_all("[FAIL] route lift timeout", now);
            return;
        }
        else { return; }
    }
    else if (step->kind == STEP_DRIVE)
    {
        if (s.drive_stopping)
        {
            if (!bench_still())
            {
                if (bench_expired(now)) { bench_stop_all("[FAIL] route stop not confirmed", now); }
                return;
            }
        }
        else if (DC_Motor_AnyStall() || bench_expired(now) ||
                 (ChassisMotion_IsDone() && !ChassisMotion_Succeeded()))
        {
            bench_stop_all("[FAIL] route drive timeout/fault/feedback", now);
            return;
        }
        else
        {
            if (ChassisMotion_Succeeded())
            {
                bench_request_coast();
                s.drive_stopping = 1U;
                s.deadline = now + BENCH_STOP_TIMEOUT_MS;
            }
            return;
        }
    }
    else if (!bench_expired(now)) { return; }
    else if (step->kind == STEP_ANGLE && !Bucket_IsDone())
    {
        bench_stop_all("[FAIL] servo PWM deadline", now);
        return;
    }
    ++s.index;
    s.entered = s.drive_stopping = 0U;
}

void DebugBench_Init(void)
{
    StopGuard_Init(&s.stop);
    bench_request_coast();
    uart1_port.on_error = bench_rx_error;
    uart1_port.on_rx = bench_rx;
    LOG("[bench] READY; no automatic movement\r\n");
    bench_help();
}

void DebugBench_Run(uint32_t now)
{
    char line[BENCH_LINE_MAX];
    uint8_t len = 0U, abort, tripped;
    uint32_t irq = __get_PRIMASK();

    __disable_irq();
    s_rx.foreground_ms = HAL_GetTick();
    abort = s_rx.abort;
    tripped = s_rx.lease_tripped;
    if (s_rx.ready && !abort && !tripped)
    {
        len = s_rx.len;
        for (uint8_t i = 0U; i < len; ++i) { line[i] = s_rx.line[i]; }
        s_rx.busy = 1U; /* 若下一行在分发前到达, 请求中止而不是排队。 */
    }
    if (s_rx.ready || abort || tripped) { s_rx.len = s_rx.ready = s_rx.abort = s_rx.lease_tripped = 0U; }
    __set_PRIMASK(irq);

    bench_observe_stop();
    if ((abort || tripped) && s.state != BENCH_STOPPING)
    {
        bench_stop_all(abort ? "input abort or USART1 error" : "[FAIL] foreground lease expired", now);
        return;
    }
    if (len != 0U)
    {
        BenchCmd cmd;
        if (BenchCmd_Parse(line, len, &cmd)) { bench_dispatch(&cmd, now); }
        if (s.state == BENCH_IDLE || s.state == BENCH_ENCODER) { s_rx.busy = 0U; }
        return;
    }

    switch (s.state)
    {
        case BENCH_ENCODER:
            if ((int32_t)(now - s.next_report) >= 0)
            {
                s.next_report = now + BENCH_WATCH_MS;
                LOG("[bench] M1=%ld M2=%ld M3=%ld M4=%ld lift=%ld\r\n",
                    (long)s.stop.previous[0], (long)s.stop.previous[1], (long)s.stop.previous[2],
                    (long)s.stop.previous[3], (long)Lift_GetCount());
            }
            break;
        case BENCH_MOTOR:
            if (!bench_fresh(now)) { bench_stop_all("[FAIL] motor feedback lost", now); }
            else if (bench_expired(now)) { bench_stop_all("motor pulse ended", now); }
            break;
        case BENCH_DIST:
            if (!bench_fresh(now) || DC_Motor_AnyStall() || bench_expired(now) ||
                (ChassisMotion_IsDone() && !ChassisMotion_Succeeded()))
            {
                bench_stop_all("[FAIL] distance timeout/fault/feedback", now);
            }
            else if (ChassisMotion_Succeeded()) { bench_stop_all("distance target reached", now); }
            break;
        case BENCH_ROUTE:
            bench_run_route(now);
            break;
        case BENCH_SERVO:
            if (bench_expired(now))
            {
                if (!Bucket_IsDone())
                {
                    bench_stop_all("[FAIL] servo PWM deadline", now);
                }
                else if (s.index == 1U)
                {
                    if (!bench_set_angle(BUCKET_ANG_ZERO + BENCH_SERVO_SWING_DEG))
                    {
                        bench_stop_all("[FAIL] servo swing upper start", now);
                    }
                    else
                    {
                        s.index = 2U;
                        s.deadline = now + BENCH_SERVO_SETTLE_MS;
                        LOG("[bench] servo +30deg\r\n");
                    }
                }
                else if (s.index == 2U)
                {
                    if (!bench_set_angle(BUCKET_ANG_ZERO - BENCH_SERVO_SWING_DEG))
                    {
                        bench_stop_all("[FAIL] servo swing lower start", now);
                    }
                    else
                    {
                        s.index = 3U;
                        s.deadline = now + BENCH_SERVO_SETTLE_MS;
                        LOG("[bench] servo -30deg\r\n");
                    }
                }
                else if (s.index == 3U)
                {
                    if (!bench_set_angle(BUCKET_ANG_ZERO))
                    {
                        bench_stop_all("[FAIL] servo swing center start", now);
                    }
                    else
                    {
                        s.index = 4U;
                        s.deadline = now + BENCH_SERVO_SETTLE_MS;
                    }
                }
                else
                {
                    LOG("[bench] servo swing complete; center=%u deg\r\n", (unsigned)BUCKET_ANG_ZERO);
                    bench_idle();
                }
            }
            break;
        case BENCH_LIFT_JOG:
            if (Lift_GetFault()) { bench_stop_all("[FAIL] lift fault", now); }
            else if (!bench_lift_inside(s.jog_sign) || bench_expired(now))
            {
                bench_stop_lift();
                LOG("[bench] lift jog ended, h_x100=%ld cnt=%ld\r\n",
                    (long)(Lift_GetHeight() * 100.0f), (long)Lift_GetCount());
                bench_idle();
            }
            break;
        case BENCH_LIFT_TEST:
            if (Lift_GetFault() || bench_expired(now))
            {
                bench_stop_all("[FAIL] lift test timeout/fault", now);
            }
            else if (Lift_HasReached(BENCH_LIFT_TEST_MM, BENCH_LIFT_TOL_MM))
            {
                LOG("[bench] lift target +10mm reached, h_x100=%ld\r\n",
                    (long)(Lift_GetHeight() * 100.0f));
                bench_stop_lift();
                bench_idle();
            }
            break;
        case BENCH_STOPPING:
            if (bench_still())
            {
                LOG("[bench] %s; stationary counts confirmed\r\n", s.stop_result);
                bench_idle();
            }
            else if (bench_expired(now))
            {
                LOG("[bench] [WARN] stillness unknown; coastSubmitted=%u; keep retrying\r\n",
                    (unsigned)bench_coast_submitted());
                bench_idle(); /* 只释放控制台；底盘仍禁用/补发, 再运动须确认停稳。 */
            }
            break;
        case BENCH_IDLE:
        default:
            break;
    }
}
#endif
