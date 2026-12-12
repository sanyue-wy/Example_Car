/* Build this branch with real chassis.c and CHASSIS_ENABLE_AT8236=0. */
#if defined(PORT_CHASSIS_EXTERNAL_TEST)
#include "chassis.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned ext_speed_calls, ext_hold_calls, ext_coast_calls, ext_feedback_calls;
static uint8_t ext_send_result;
static Chassis_Feedback_t ext_feedback;
static uint8_t ext_speed(void *ctx, const float wheel[CHASSIS_MOTOR_NUM])
{ (void)ctx; (void)wheel; ext_speed_calls++; return ext_send_result; }
static uint8_t ext_hold(void *ctx)
{ (void)ctx; ext_hold_calls++; return ext_send_result; }
static uint8_t ext_coast(void *ctx)
{ (void)ctx; ext_coast_calls++; return ext_send_result; }
static uint8_t ext_read(void *ctx, Chassis_Feedback_t *feedback)
{ (void)ctx; ext_feedback_calls++; *feedback = ext_feedback; return 1u; }

int main(void)
{
    Chassis_Object ch;
    Chassis_Config_t cfg;
    const Chassis_MotorOps_t ops = {ext_speed, ext_hold, ext_coast, ext_read};
    unsigned hold_calls;
    Chassis_DefaultConfig(&cfg);
    cfg.invert_mask = 0u;
    cfg.command_timeout_ms = 100u;
    assert(Chassis_Init(&ch, &cfg, &ops, NULL) == CHASSIS_OK);
    Chassis_SetEnabled(&ch, 1u);
    ext_hold_calls = 0u; /* Init's synchronous safety HOLD is outside this test window. */
    Chassis_SetExternalControl(&ch, 1u);
    assert(ch.external_control);
    Chassis_Task(&ch, 1000u);
    for (unsigned i = 0; i < CHASSIS_MOTOR_NUM; i++) { ext_feedback.wheel_count[i] = 100; }
    Chassis_Task(&ch, 1500u);
    assert(ext_feedback_calls == 2u && ch.feedback_valid && ch.odom.x_mm > 0.0f);
    assert(ch.stats.task_count == 2u && !ch.stats.timeout_count);
    assert(!ext_speed_calls && !ext_hold_calls && !ext_coast_calls);

    /* Pending HOLD precedes external output and survives BUSY. */
    assert(Chassis_Hold(&ch) == CHASSIS_OK && !ch.external_control && ch.hold_pending);
    ext_send_result = CHASSIS_ERR_BUSY;
    Chassis_Task(&ch, 1505u);
    assert(ch.hold_pending && ext_hold_calls == 1u && ext_feedback_calls == 3u);
    Chassis_SetExternalControl(&ch, 1u);
    assert(!ch.external_control); /* Cannot override an undelivered stop. */
    ext_send_result = 0u;
    Chassis_Task(&ch, 1510u);
    assert(!ch.hold_pending && ext_hold_calls == 2u);

    Chassis_SetExternalControl(&ch, 1u);
    assert(ch.external_control);
    assert(Chassis_Stop(&ch) == CHASSIS_OK && !ch.external_control && ch.hold_pending);
    Chassis_Task(&ch, 1515u);
    Chassis_SetExternalControl(&ch, 1u);
    assert(Chassis_Coast(&ch) == CHASSIS_OK && !ch.external_control && ch.coast_pending);
    ext_send_result = CHASSIS_ERR_BUSY;
    Chassis_Task(&ch, 1520u);
    assert(ch.coast_pending && ext_coast_calls == 1u);
    ext_send_result = 0u;
    Chassis_Task(&ch, 1525u);
    assert(!ch.coast_pending && ext_coast_calls == 2u);

    Chassis_SetExternalControl(&ch, 1u);
    Chassis_SetEnabled(&ch, 0u);
    assert(!ch.external_control && ch.hold_pending);
    Chassis_SetExternalControl(&ch, 1u);
    assert(!ch.external_control);
    hold_calls = ext_hold_calls;
    Chassis_Task(&ch, 1530u);
    assert(ext_hold_calls == hold_calls + 1u && !ch.hold_pending);
    Chassis_SetEnabled(&ch, 1u);
    Chassis_Task(&ch, 1600u);
    assert(!ext_speed_calls && !ch.external_control);
    puts("ALL PASS: real chassis external gate (odometry/feedback/lease/HOLD/COAST/stop/disable)");
    return 0;
}
#else
/*
 * test_port_example_car.c - 宿主桩测试: 验证 Example_Car 移植层
 *
 * 覆盖:
 *   1. 初始化、动作回调越界码与舵机钳位;
 *   2. CMOTION_DONE 不误报 NO_FB, timeout 收尾幂等且不锁存急停;
 *   3. 单轮/升降 deadline 软停, RUN 无反馈仍锁存并可显式复位;
 *   4. 连续 0x34 可启动, 本地急停与故障状态上报.
 *
 * 编译 (gcc, 见 tests/host/run_host_tests.sh):
 *   gcc -Wall -Wextra -Werror -std=c99 -DPORT_HOST_TEST -DDEBUG_VISION_ENABLE=1 \
 *       -I User/Tool -I User/Tool/btdbg_core -I tests/host/stubs \
 *       User/Tool/port_example_car.c User/Tool/params_example_car.c \
 *       tests/host/stubs/port_host_stubs.c tests/host/test_port_example_car.c \
 *       -o t_port && ./t_port
 */
#include "port_example_car.h"
#include "params_example_car.h"
#include "port_host_shim.h"

#include <assert.h>
#include <string.h>
#include <stdio.h>

/* 桩状态 (port_host_stubs.c) */
extern const BtDbg_Config_t *g_stub_cfg;
extern btdbg_state_t g_stub_state;
extern uint8_t       g_stub_reason;
extern int           g_stub_state_calls;
extern int           g_stub_notify_calls;
extern int           g_stub_turn_calls;
extern int           g_stub_straight_calls;
extern int           g_stub_hold_calls;
extern int           g_stub_bucket_angle;
extern int           g_stub_bucket_armed;
extern float         g_stub_motor_speed_pct_last;
extern float         g_stub_lift_speed;
extern float         g_stub_lift_pos_kp, g_stub_lift_spd_kp;
extern float         g_ec_lift_pos_kp, g_ec_lift_spd_kp;
extern uint32_t      g_stub_tick;
extern int32_t       g_stub_encoder_total;
extern int32_t       g_stub_encoder_wheel_totals[4];
extern int           g_stub_encoder_wheel_mode;
extern int           g_stub_motion_state;
extern int           g_stub_at8236_stop_calls;
extern int           g_stub_chassis_stop_calls;
extern int           g_stub_emergency_stop_calls;
extern int           g_stub_lift_stop_calls;
extern int           g_stub_chassis_enable_calls;
extern bool          DC_Motor_IsEmergencyStopped(void);
extern uint8_t       g_ec_estop_reset;
extern uint8_t       g_ec_fb_guard_en;
extern int           g_stub_upload_calls;
extern uint8_t       g_stub_upload_result;
extern uint8_t       g_stub_upload_args[3];
extern uint8_t       g_stub_uart_busy;
extern uint8_t       g_stub_board_online;
extern uint32_t      g_stub_board_last_rx_ms;
extern uint32_t      g_stub_primask;
extern Chassis_Object g_stub_chassis;
extern int g_stub_fresh_mode;
extern uint8_t g_stub_motor_result, g_stub_pid_result;
extern int g_stub_motor_send_calls, g_stub_pid_calls;
extern int16_t g_stub_motor_targets[AT8236_MOTOR_NUM];
extern float g_stub_chassis_kp, g_stub_chassis_ki, g_stub_chassis_kd;

/* 桩捕获的核心 TX 帧 (port_host_stubs.c) */
extern uint8_t  g_stub_tx_frames[32][BTDBG_MAX_FRAME];
extern uint16_t g_stub_tx_lens[32];
extern int      g_stub_tx_count;
void Stub_ClearTx(void);

#ifndef BTDBG_HOST_REAL_CORE
static const btdbg_param_t *find_param(const char *id)
{
    uint16_t i;

    for (i = 0u; i < g_stub_cfg->param_count; i++)
    {
        if (strcmp(g_stub_cfg->params[i].id, id) == 0)
        {
            return &g_stub_cfg->params[i];
        }
    }
    return NULL;
}

static void reset_estop(const BtDbg_Config_t *cfg)
{
    const btdbg_param_t *param = find_param("ESTOP_RESET");

    assert(param != NULL);
    g_ec_estop_reset = 1u;
    cfg->on_param_changed(param);
}
#endif

/* 舵机行程来自参数默认值 (params_example_car.c)。不要写死数字: 换车/重新标定
 * 时这两个值会变(现为相对角 -135/+135, 物理 0~270), 写死会让测试与实车脱节。 */
extern float         g_ec_servo_min_deg;
extern float         g_ec_servo_max_deg;

#ifdef BTDBG_HOST_REAL_CORE
#include "btdbg_proto.h"  /* 协议测试载荷的大端编码 */

/*==============================================================================
 * 用例 4: 真实 btdbg_core + 完整 COBS/CRC 协议帧
 *   - 进入 FAULT 后, 经协议帧写 ESTOP_RESET=1: 权限放行 -> 清锁存 -> STATE(IDLE);
 *   - 随后经协议帧写普通 W_IDLE 参数成功.
 * 不直接调用内部回调 (on_param_changed), 全部走 BtDbg_BuildFrame/RxByte/Poll.
 *============================================================================*/
extern float g_ec_chassis_v_max;

/* 解码一帧线缆数据 (COBS(payload||CRC16)) -> 返回 L2 长度, 0=失败. */
static int proto_decode(const uint8_t *wire, uint16_t wl, uint8_t *raw, size_t cap)
{
    uint8_t tmp[BTDBG_MAX_FRAME];
    size_t  n;
    uint16_t crc;

    if (wl < 3u || wire[wl - 1u] != 0x00u) { return 0; }
    n = btdbg_cobs_decode(wire, (size_t)wl - 1u, tmp, sizeof tmp);
    if (n < 3u) { return 0; }
    crc = btdbg_crc16(tmp, n - 2u);
    if (tmp[n - 2u] != (uint8_t)(crc >> 8) || tmp[n - 1u] != (uint8_t)crc)
    {
        return 0;
    }
    n -= 2u;
    if (n > cap) { n = cap; }
    memcpy(raw, tmp, n);
    return (int)n;
}

/* 把一帧请求编码并喂给核心: 逐字节入 RX 环 + Poll (与真实 ISR/主循环一致). */
static int proto_send(uint8_t cmd, uint8_t seq, const uint8_t *pl, size_t pn)
{
    uint8_t wire[BTDBG_MAX_FRAME];
    size_t  n = BtDbg_BuildFrame(cmd, seq, pl, pn, wire, sizeof wire);
    size_t  i;

    if (n == 0u) { return -1; }
    for (i = 0u; i < n; i++) { BtDbg_RxByte(wire[i]); }
    BtDbg_Poll();
    return 0;
}

/* 在 [from, g_stub_tx_count) 中找请求 cmd 的应答帧, 返回 L2 长度 (0=未找到). */
static int proto_take_resp(uint8_t cmd, uint8_t seq, uint8_t *raw, size_t cap, int from)
{
    int i;

    for (i = from; i < g_stub_tx_count; i++)
    {
        int n = proto_decode(g_stub_tx_frames[i], g_stub_tx_lens[i], raw, cap);

        if (n >= 3 && raw[0] == (uint8_t)(cmd | 0x80u) && raw[1] == seq)
        {
            return n;
        }
    }
    return 0;
}

/* 在 [from, g_stub_tx_count) 中找 EVT_STATE(st, reason). */
static int proto_has_state(int from, uint8_t st, uint8_t reason)
{
    int i;

    for (i = from; i < g_stub_tx_count; i++)
    {
        uint8_t raw[BTDBG_MAX_FRAME];
        int n = proto_decode(g_stub_tx_frames[i], g_stub_tx_lens[i], raw, sizeof raw);

        if (n == 4 && raw[0] == BTDBG_EVT_STATE &&
            raw[2] == st && raw[3] == reason)
        {
            return 1;
        }
    }
    return 0;
}

/* SET 载荷: [len][id][type][u32 BE]. */
static size_t proto_set_payload(uint8_t *pl, const char *id, uint8_t type, uint32_t v)
{
    size_t l = strlen(id);

    pl[0] = (uint8_t)l;
    memcpy(pl + 1u, id, l);
    pl[1u + l] = type;
    pl[2u + l] = (uint8_t)(v >> 24);
    pl[3u + l] = (uint8_t)(v >> 16);
    pl[4u + l] = (uint8_t)(v >> 8);
    pl[5u + l] = (uint8_t)v;
    return 6u + l;
}

static int run_protocol_test(void)
{
    uint8_t  pl[32], raw[64];
    size_t   pn;
    int      n, mark, from;
    uint8_t  seq = 1u;
    float    f350 = 350.0f;
    uint32_t bits = 0u;

    PortExampleCar_Init();
    /* 真实核心不走核心桩, 桩配置指针保持 NULL (确认链接的是 btdbg_core.c). */
    assert(g_stub_cfg == NULL);
    Stub_ClearTx();
    g_stub_tick = 1000u;

    /* --- 4a. 业务上报 -> BTDBG_ST_FAULT --- */
    PortExampleCar_ReportFault(BTDBG_R_FAULT_NO_FB);
    assert(DC_Motor_IsEmergencyStopped());
    assert(proto_has_state(0, BTDBG_ST_FAULT, BTDBG_R_FAULT_NO_FB));

    /* 用 PING 从协议侧确认状态机确实在 FAULT. */
    mark = g_stub_tx_count;
    assert(proto_send(BTDBG_CMD_PING, seq, NULL, 0u) == 0);
    n = proto_take_resp(BTDBG_CMD_PING, seq, raw, sizeof raw, mark);
    assert(n == 4 && raw[2] == BTDBG_OK && raw[3] == BTDBG_ST_FAULT);

    /* --- 4b. FAULT 态写普通 W_IDLE-only 参数 -> 4(StateNotAllowed) --- */
    memcpy(&bits, &f350, sizeof bits);
    mark = g_stub_tx_count;
    pn = proto_set_payload(pl, "CHASSIS_V_MAX", BTDBG_F32, bits);
    assert(proto_send(BTDBG_CMD_SET, ++seq, pl, pn) == 0);
    n = proto_take_resp(BTDBG_CMD_SET, seq, raw, sizeof raw, mark);
    assert(n >= 3 && raw[2] == BTDBG_E_STATE);
    assert(g_ec_chassis_v_max != 350.0f);

    /* --- 4c. FAULT 态写 ESTOP_RESET=1 -> OK, 清锁存, STATE(IDLE, 0x01) --- */
    mark = g_stub_tx_count;
    pn = proto_set_payload(pl, "ESTOP_RESET", BTDBG_U8, 1u);
    assert(proto_send(BTDBG_CMD_SET, ++seq, pl, pn) == 0);
    n = proto_take_resp(BTDBG_CMD_SET, seq, raw, sizeof raw, mark);
    assert(n >= 3 && raw[2] == BTDBG_OK);            /* 权限放行 */
    assert(g_ec_estop_reset == 0u);                  /* 动作型参数自动清回 0 */
    assert(!DC_Motor_IsEmergencyStopped());          /* 急停锁存已清除 */
    assert(proto_has_state(mark, BTDBG_ST_IDLE, BTDBG_R_IDLE_CONN));

    /* 协议侧再次确认状态已回到 IDLE. */
    mark = g_stub_tx_count;
    assert(proto_send(BTDBG_CMD_PING, ++seq, NULL, 0u) == 0);
    n = proto_take_resp(BTDBG_CMD_PING, seq, raw, sizeof raw, mark);
    assert(n == 4 && raw[2] == BTDBG_OK && raw[3] == BTDBG_ST_IDLE);

    /* --- 4d. 随后经协议帧写普通 W_IDLE 参数成功 --- */
    mark = g_stub_tx_count;
    pn = proto_set_payload(pl, "CHASSIS_V_MAX", BTDBG_F32, bits);
    assert(proto_send(BTDBG_CMD_SET, ++seq, pl, pn) == 0);
    n = proto_take_resp(BTDBG_CMD_SET, seq, raw, sizeof raw, mark);
    assert(n >= 3 && raw[2] == BTDBG_OK);
    assert(g_ec_chassis_v_max == 350.0f);

    /* --- 4e. 0x34 timeout_ms=0 到位后解除看门狗, 不再产生 0x07 --- */
    Stub_ClearTx();
    g_stub_tick = 2000u;
    g_stub_motion_state = CMOTION_RUN;
    pl[0] = 1u;
    btdbg_put_f32(pl + 1u, 100.0f);
    btdbg_put_f32(pl + 5u, 50.0f);
    btdbg_put_u16(pl + 9u, 0u);
    assert(proto_send(BTDBG_CMD_CHASSIS_MOVE, ++seq, pl, 11u) == 0);
    n = proto_take_resp(BTDBG_CMD_CHASSIS_MOVE, seq, raw, sizeof raw, 0);
    assert(n >= 3 && raw[2] == BTDBG_OK);
    assert(BtDbg_IsWatchdogArmed() == true);
    mark = g_stub_tx_count;

    g_stub_motion_state = CMOTION_DONE;
    PortExampleCar_Run(g_stub_tick);
    assert(BtDbg_IsWatchdogArmed() == false);
    assert(proto_has_state(mark, BTDBG_ST_IDLE, 0u));
    g_stub_tick += 1600u;
    PortExampleCar_Run(g_stub_tick);
    assert(!proto_has_state(mark, BTDBG_ST_IDLE, BTDBG_R_WDG_TIMEOUT));
    assert(!DC_Motor_IsEmergencyStopped());
    g_stub_motion_state = CMOTION_IDLE;

    /* Wire-level admission: stale feedback -> 04, UART_BUSY -> 09, PID SET ACK
     * only accepts RAM desired values and immediately blocks movement with 09. */
    g_stub_motion_state = CMOTION_IDLE;
    pl[0] = 0u; pl[1] = 1u;
    pl[2] = 0x42u; pl[3] = 0x48u; pl[4] = 0u; pl[5] = 0u; /* +50.0 */
    pl[6] = 0u; pl[7] = 0u;
    g_stub_fresh_mode = 0;
    from = g_stub_tx_count;
    assert(proto_send(BTDBG_CMD_MOTOR_CTRL, 7u, pl, 8u) == 0);
    n = proto_take_resp(BTDBG_CMD_MOTOR_CTRL, 7u, raw, sizeof raw, from);
    assert(n >= 3 && raw[2] == BTDBG_E_STATE && !PortExampleCar_SingleWheelActive());
    g_stub_fresh_mode = 1;
    g_stub_motor_result = 3u;
    from = g_stub_tx_count;
    assert(proto_send(BTDBG_CMD_MOTOR_CTRL, 8u, pl, 8u) == 0);
    n = proto_take_resp(BTDBG_CMD_MOTOR_CTRL, 8u, raw, sizeof raw, from);
    assert(n >= 3 && raw[2] == BTDBG_E_BUSY && !PortExampleCar_SingleWheelActive());
    g_stub_motor_result = 0u;
    pn = proto_set_payload(pl, "CHASSIS_SPD_KP", BTDBG_F32, 0x3f800000u);
    from = g_stub_tx_count;
    assert(proto_send(BTDBG_CMD_SET, 9u, pl, pn) == 0);
    n = proto_take_resp(BTDBG_CMD_SET, 9u, raw, sizeof raw, from);
    assert(n >= 3 && raw[2] == BTDBG_OK && g_ec_pid_pending && !g_ec_bd_ready);
    assert(g_ec_chassis_spd_kp == 1.0f);
    pl[0] = 1u; pl[1] = 0x43u; pl[2] = 0x48u; pl[3] = 0u; pl[4] = 0u;
    pl[5] = 0x42u; pl[6] = 0x48u; pl[7] = 0u; pl[8] = 0u; pl[9] = 0u; pl[10] = 0u;
    from = g_stub_tx_count;
    assert(proto_send(BTDBG_CMD_CHASSIS_MOVE, 10u, pl, 11u) == 0);
    n = proto_take_resp(BTDBG_CMD_CHASSIS_MOVE, 10u, raw, sizeof raw, from);
    assert(n >= 3 && raw[2] == BTDBG_E_BUSY);

    printf("ALL PASS: port_protocol (COBS+CRC: FAULT/ESTOP_RESET/W_IDLE/zero-timeout/STATE04/BUSY09/PID RAM ACK)\n");
    return 0;
}
#endif /* BTDBG_HOST_REAL_CORE */

int main(void)
{
#if defined(BTDBG_HOST_REAL_CORE)
    return run_protocol_test();
#else
    const BtDbg_Config_t   *cfg;
    const BtDbg_AppHooks_t *app;
    float clamped = -1.0f;

    /* --- 1. 初始化与配置组装 --- */
    PortExampleCar_Init();
    cfg = g_stub_cfg;
    assert(cfg != 0);
    assert(cfg->hal != 0 && cfg->hal->write_frame_async != 0 && cfg->hal->get_tick_ms != 0);
    assert(cfg->app != 0);
    assert(cfg->params != 0 && cfg->param_count >= 15u);
    /* 1500ms 与契约附录 A §2 一致, 不得单方面放宽 */
    assert(cfg->watchdog_ms == 1500u);
    assert(uart1_port.on_rx != 0);   /* USART1 RX 已挂 */

    /* 参数表的环增益必须在 Init 时就下发到控制器, 否则整定改的是没人读的变量 */
    assert(g_stub_lift_pos_kp == g_ec_lift_pos_kp);
    assert(g_stub_lift_spd_kp == g_ec_lift_spd_kp);

    /* 写参数应触发 on_param_changed 并再次下发 */
    assert(cfg->on_param_changed != 0);

    app = cfg->app;
    assert(app->device_model != 0);
    assert(strcmp(app->device_model, "example_car_warman39") == 0);
    /* ESTOP | MOTOR_CTRL | SERVO_CTRL | CHASSIS_DIFF | LIFT_AXIS:
       上位机按 caps 做失败关闭, 少报一位对应指令就会被拒发. */
    assert(app->caps_mask == 0x4Fu);
    assert(app->on_estop && app->on_motor_ctrl && app->on_servo_ctrl && app->on_chassis_move);

    /* --- 2a. 0x32 轮: 开环越界 -> 1 --- */
    assert(app->on_motor_ctrl(0u, 3u, 150.0f, 0u) == BTDBG_E_RANGE);
    /* 开环范围内 -> OK, 且经物理通道(逻辑轮0 -> 通道3)下发 */
    g_stub_motor_speed_pct_last = -1.0f;
    assert(app->on_motor_ctrl(0u, 3u, 50.0f, 0u) == BTDBG_OK);
    assert(g_stub_motor_speed_pct_last == 500.0f);   /* 50% * 10 */
    /* 速度模式越界 -> 1 */
    assert(app->on_motor_ctrl(0u, 1u, 99999.0f, 0u) == BTDBG_E_RANGE);
    /* 位置模式 (mode=2) 差速轮不支持 -> 1 */
    assert(app->on_motor_ctrl(0u, 2u, 0.0f, 0u) == BTDBG_E_RANGE);
    /* motor_id 越界 -> 1 */
    assert(app->on_motor_ctrl(9u, 1u, 0.0f, 0u) == BTDBG_E_RANGE);

    /* 单轮 mode=0 也排入 Hold, 不能因一次直接 Stop BUSY 丢停车。 */
    {
        int hold_calls = g_stub_hold_calls;
        assert(app->on_motor_ctrl(0u, 0u, 0.0f, 0u) == BTDBG_OK);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(g_stub_at8236_stop_calls == 0);
        assert(!PortExampleCar_SingleWheelActive());
    }

    /* --- 2b. 0x32 升降 --- */
    assert(app->on_motor_ctrl(4u, 1u, 6.5f, 0u) == BTDBG_OK);             /* 速度环(台架整定) */
    assert(g_stub_lift_speed == 6.5f);
    assert(app->on_motor_ctrl(4u, 3u, 0.0f, 0u) == BTDBG_E_UNSUPPORTED);  /* 开环仍未实现 */
    assert(app->on_motor_ctrl(4u, 2u, 20.0f, 0u) == BTDBG_OK);            /* 位置 OK */

    /* --- 2c. 0x33 舵机钳位(相对零位: 物理 135° = 0, 范围 ±135) --- */
    g_stub_bucket_armed = 1;
    assert(app->on_servo_ctrl(0u, 999.0f, 0u, &clamped) == BTDBG_OK);
    assert(clamped == g_ec_servo_max_deg);                       /* 钳到上限 */
    assert(g_stub_bucket_angle == (int)(g_ec_servo_max_deg + BUCKET_ANG_ZERO + 0.5f));
    assert(app->on_servo_ctrl(0u, -999.0f, 0u, &clamped) == BTDBG_OK);
    assert(clamped == g_ec_servo_min_deg);                       /* 钳到下限 */
    assert(g_stub_bucket_angle == (int)(g_ec_servo_min_deg + BUCKET_ANG_ZERO + 0.5f));
    assert(app->on_servo_ctrl(0u, 0.0f, 0u, &clamped) == BTDBG_OK);
    assert(clamped == 0.0f);                                     /* 0 = 物理零位 135° */
    assert(g_stub_bucket_angle == BUCKET_ANG_ZERO);
    assert(app->on_servo_ctrl(7u, 100.0f, 0u, &clamped) == BTDBG_E_RANGE);  /* 非 0 号舵机 */

    /* --- 2d. 0x34 底盘 --- */
    assert(app->on_chassis_move(3u, 0.0f, 0.0f, 0u) == BTDBG_E_RANGE);    /* 差速无横移 */
    assert(app->on_chassis_move(0u, 0.0f, 0.0f, 0u) == BTDBG_OK);         /* 停 */
    g_stub_straight_calls = 0;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 500u) == BTDBG_OK);    /* 前进 */
    assert(g_stub_straight_calls == 1);
    g_stub_turn_calls = 0;
    assert(app->on_chassis_move(2u, 90.0f, 60.0f, 500u) == BTDBG_OK);     /* 转 */
    assert(g_stub_turn_calls == 1);

    /* --- 2e. on_estop --- */
    g_stub_hold_calls = 0;
    assert(app->on_estop() == BTDBG_OK);
    assert(g_stub_hold_calls > 0);
    reset_estop(cfg);
    assert(!DC_Motor_IsEmergencyStopped());

    /* --- 2f. 运动中急停: 立即停, 且解除锁存前拒绝一切新动作 --- */
    g_stub_tick = 9000u;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 500u) == BTDBG_OK);
    g_stub_hold_calls = 0;
    assert(app->on_estop() == BTDBG_OK);              /* 0x31 在运动中触发 */
    assert(g_stub_hold_calls > 0);                    /* 必须真的下发停车 */
    assert(DC_Motor_IsEmergencyStopped());
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 500u) == BTDBG_E_STATE);
    assert(app->on_motor_ctrl(0u, 1u, 50.0f, 100u) == BTDBG_E_STATE);
    /* 停车指令本身任何时候都必须允许尝试 */
    assert(app->on_chassis_move(0u, 0.0f, 0.0f, 0u) == BTDBG_OK);
    assert(app->on_motor_ctrl(0u, 0u, 0.0f, 0u) == BTDBG_OK);
    /* 只有显式 ESTOP_RESET 才恢复 */
    reset_estop(cfg);
    assert(!DC_Motor_IsEmergencyStopped());
    g_stub_motion_state = CMOTION_IDLE;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 500u) == BTDBG_OK);

    /* --- 3a. 底盘正常 DONE 后静止超过 800ms 不应触发 NO_FB --- */
    g_stub_tick = 1000u;
    g_stub_encoder_total = 0;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 800u) == BTDBG_OK);
    g_stub_notify_calls = 0;
    PortExampleCar_Run(1000u);             /* 编码器反馈基线 */
    g_stub_motion_state = CMOTION_DONE;
    PortExampleCar_Run(1800u);             /* DONE 与 deadline 同时到达, 正常到位优先 */
    assert(g_stub_state == BTDBG_ST_IDLE);
    assert(g_stub_reason == 0u);
    assert(g_stub_notify_calls == 1);
    PortExampleCar_Run(2601u);             /* 到位后保持不动超过 800ms */
    assert(g_stub_state != BTDBG_ST_FAULT);
    assert(g_stub_notify_calls == 1);
    assert(!DC_Motor_IsEmergencyStopped());

    /* --- 3b. ChassisMotion 内部 timeout 软停并只通知一次 --- */
    g_stub_tick = 2000u;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 1000u) == BTDBG_OK);
    g_stub_notify_calls = 0;
    {
        int stop_calls = g_stub_chassis_stop_calls;
        int hold_calls = g_stub_hold_calls;
        int emergency_calls = g_stub_emergency_stop_calls;

        g_stub_motion_state = CMOTION_TIMEOUT;
        PortExampleCar_Run(3000u);         /* 同时命中运动层 timeout 与端口 deadline */
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);
        assert(g_stub_chassis_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_emergency_stop_calls == emergency_calls);
        assert(!DC_Motor_IsEmergencyStopped());
        PortExampleCar_Run(3000u);
        assert(g_stub_notify_calls == 1);
    }

    /* --- 3c. 端口 deadline 软停并只通知一次 --- */
    g_stub_tick = 4000u;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 50u) == BTDBG_OK);
    g_stub_notify_calls = 0;
    {
        int stop_calls = g_stub_chassis_stop_calls;
        int hold_calls = g_stub_hold_calls;
        int emergency_calls = g_stub_emergency_stop_calls;

        PortExampleCar_Run(4049u);
        assert(g_stub_motion_state == CMOTION_RUN);
        PortExampleCar_Run(4050u);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);
        assert(g_stub_chassis_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_emergency_stop_calls == emergency_calls);
        assert(!DC_Motor_IsEmergencyStopped());
        PortExampleCar_Run(4100u);
        assert(g_stub_notify_calls == 1);
    }

    /* --- 3d. 单轮动作不因 ChassisMotion 终态被提前清除, deadline 只软停 --- */
    g_stub_tick = 5000u;
    g_stub_motion_state = CMOTION_DONE;
    assert(app->on_motor_ctrl(0u, 3u, 50.0f, 50u) == BTDBG_OK);
    assert(PortExampleCar_SingleWheelActive());
    g_stub_notify_calls = 0;
    {
        int stop_calls = g_stub_at8236_stop_calls;
        int hold_calls = g_stub_hold_calls;
        int emergency_calls = g_stub_emergency_stop_calls;

        PortExampleCar_Run(5001u);
        assert(PortExampleCar_SingleWheelActive());
        assert(g_stub_notify_calls == 0);
        PortExampleCar_Run(5050u);
        assert(!PortExampleCar_SingleWheelActive());
        assert(g_stub_at8236_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_emergency_stop_calls == emergency_calls);
        assert(!DC_Motor_IsEmergencyStopped());
    }

    /* --- 3e. 升降动作 deadline 调 Lift_Stop, 不锁存急停 --- */
    g_stub_tick = 6000u;
    assert(app->on_motor_ctrl(4u, 1u, 6.5f, 40u) == BTDBG_OK);
    g_stub_notify_calls = 0;
    {
        int lift_stop_calls = g_stub_lift_stop_calls;
        int emergency_calls = g_stub_emergency_stop_calls;

        PortExampleCar_Run(6040u);
        assert(g_stub_lift_stop_calls == lift_stop_calls + 1);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_emergency_stop_calls == emergency_calls);
        assert(!DC_Motor_IsEmergencyStopped());
    }

    /* --- 3f. RUN 期间 800ms 无编码器反馈仍锁存 fault; FAULT 态可显式复位 --- */
    g_stub_tick = 7000u;
    g_stub_encoder_total = 0;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 2000u) == BTDBG_OK);
    PortExampleCar_Run(7000u);
    PortExampleCar_Run(7799u);
    assert(g_stub_state != BTDBG_ST_FAULT);
    PortExampleCar_Run(7800u);
    assert(g_stub_state == BTDBG_ST_FAULT);
    assert(g_stub_reason == BTDBG_R_FAULT_NO_FB);
    assert(DC_Motor_IsEmergencyStopped());
    {
        int straight_calls = g_stub_straight_calls;
        int enable_calls = g_stub_chassis_enable_calls;
        const btdbg_param_t *reset_param = find_param("ESTOP_RESET");
        const btdbg_param_t *idle_param = find_param("CHASSIS_V_MAX");

        assert(app->on_chassis_move(1u, 100.0f, 50.0f, 100u) == BTDBG_E_STATE);
        assert(g_stub_straight_calls == straight_calls);
        assert(reset_param != NULL);
        assert((reset_param->wmask & BTDBG_W(BTDBG_ST_IDLE)) != 0u);
        assert((reset_param->wmask & BTDBG_W(BTDBG_ST_FAULT)) != 0u);
        assert(idle_param != NULL);
        assert((idle_param->wmask & BTDBG_W_IDLE) != 0u);
        g_stub_state_calls = 0;
        reset_estop(cfg);
        assert(g_stub_state_calls == 1);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_IDLE_CONN);
        assert(!DC_Motor_IsEmergencyStopped());
        assert(g_stub_chassis_enable_calls == enable_calls);
        assert(g_stub_straight_calls == straight_calls);
        assert((idle_param->wmask & BTDBG_W_IDLE) != 0u);
    }

    /* --- 3g. 连续两次 0x34 都可启动 --- */
    g_stub_tick = 8000u;
    g_stub_motion_state = CMOTION_RUN;
    {
        int straight_calls = g_stub_straight_calls;

        assert(app->on_chassis_move(1u, 100.0f, 50.0f, 1000u) == BTDBG_OK);
        assert(g_stub_straight_calls == straight_calls + 1);
        g_stub_motion_state = CMOTION_DONE;
        PortExampleCar_Run(8001u);
        g_stub_motion_state = CMOTION_RUN;
        assert(app->on_chassis_move(1u, 100.0f, 50.0f, 1000u) == BTDBG_OK);
        assert(g_stub_straight_calls == straight_calls + 2);
        assert(app->on_chassis_move(0u, 0.0f, 0.0f, 0u) == BTDBG_OK);
    }

    /* --- 3h. 单轮期间底盘状态机为 CMOTION_IDLE: 轮询不得误清 s_motion_active ---
     * 单轮是绕过 ChassisMotion 直发驱动板的, 它的 active 状态只由端口 deadline 收尾;
     * 若轮询看到 CMOTION_IDLE 就清标志, 单轮会变成"永不超时/永不停车". */
    g_stub_tick = 9000u;
    g_stub_motion_state = CMOTION_IDLE;
    assert(app->on_motor_ctrl(0u, 3u, 50.0f, 100u) == BTDBG_OK);
    assert(PortExampleCar_SingleWheelActive());
    g_stub_notify_calls = 0;
    {
        int stop_calls = g_stub_at8236_stop_calls;
        int hold_calls = g_stub_hold_calls;
        int emergency_calls = g_stub_emergency_stop_calls;

        PortExampleCar_Run(9001u);                 /* IDLE 不得清除运动状态 */
        assert(PortExampleCar_SingleWheelActive());
        assert(g_stub_notify_calls == 0);
        PortExampleCar_Run(9100u);                 /* 端口 deadline 到达 -> 软停 */
        assert(!PortExampleCar_SingleWheelActive());
        assert(g_stub_at8236_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_emergency_stop_calls == emergency_calls);
        assert(!DC_Motor_IsEmergencyStopped());
    }

    /* --- 3i. 超时竞争 A: CMOTION_TIMEOUT 先到, 端口 deadline 后到 --- */
    g_stub_tick = 10000u;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 1000u) == BTDBG_OK);  /* 端口 deadline=11000 */
    g_stub_notify_calls = 0;
    {
        int stop_calls = g_stub_chassis_stop_calls;
        int hold_calls = g_stub_hold_calls;
        int emergency_calls = g_stub_emergency_stop_calls;

        PortExampleCar_Run(10000u);                /* 反馈守卫基线 */
        g_stub_motion_state = CMOTION_TIMEOUT;
        PortExampleCar_Run(10500u);                /* 运动层先到: 软停 + 通知一次 */
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);   /* 可区分: 0x09 非 0x10 */
        assert(g_stub_reason != BTDBG_R_FAULT_NO_FB);
        assert(g_stub_chassis_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_emergency_stop_calls == emergency_calls);
        assert(!DC_Motor_IsEmergencyStopped());

        PortExampleCar_Run(11001u);                /* 端口 deadline 后到: 幂等 */
        assert(g_stub_chassis_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);
        assert(g_stub_emergency_stop_calls == emergency_calls);
        assert(!DC_Motor_IsEmergencyStopped());
    }

    /* --- 3j. 超时竞争 B: 端口 deadline 先到, CMOTION_TIMEOUT 后到 --- */
    g_stub_tick = 12000u;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 500u) == BTDBG_OK);   /* 端口 deadline=12500 */
    g_stub_notify_calls = 0;
    {
        int stop_calls = g_stub_chassis_stop_calls;
        int hold_calls = g_stub_hold_calls;
        int emergency_calls = g_stub_emergency_stop_calls;

        PortExampleCar_Run(12500u);                /* 端口先到: 软停 + 通知一次 */
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);
        assert(g_stub_chassis_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_emergency_stop_calls == emergency_calls);
        assert(!DC_Motor_IsEmergencyStopped());

        g_stub_motion_state = CMOTION_TIMEOUT;
        PortExampleCar_Run(12600u);                /* 运动层后到: 幂等, 不重复通知 */
        assert(g_stub_chassis_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);
        assert(g_stub_emergency_stop_calls == emergency_calls);
        assert(!DC_Motor_IsEmergencyStopped());
    }

    /* --- 3k. 两次 0x34 间隔 >800ms 且编码器不变: 不误报 NO_FB, 第二次仍可启动 --- */
    g_stub_tick = 13000u;
    g_stub_encoder_total = 0;
    g_stub_motion_state = CMOTION_RUN;
    {
        int straight_calls = g_stub_straight_calls;

        assert(app->on_chassis_move(1u, 100.0f, 50.0f, 1500u) == BTDBG_OK);
        g_stub_notify_calls = 0;
        PortExampleCar_Run(13000u);                /* 反馈守卫基线 */
        g_stub_motion_state = CMOTION_DONE;
        PortExampleCar_Run(13100u);                /* 到位, 退出 CMOTION_RUN */
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == 0u);
        assert(g_stub_notify_calls == 1);

        PortExampleCar_Run(13950u);                /* 静止 >800ms, 编码器不变 */
        assert(g_stub_state != BTDBG_ST_FAULT);
        assert(g_stub_reason == 0u);
        assert(g_stub_notify_calls == 1);
        assert(!DC_Motor_IsEmergencyStopped());

        g_stub_motion_state = CMOTION_RUN;
        assert(app->on_chassis_move(1u, 100.0f, 50.0f, 1500u) == BTDBG_OK);
        assert(g_stub_straight_calls == straight_calls + 2);   /* 第二次正常启动 */
        assert(!DC_Motor_IsEmergencyStopped());
        (void)app->on_chassis_move(0u, 0.0f, 0.0f, 0u);        /* 收尾: 停车 */
    }

    /* --- 3l. 0x34 timeout_ms=0 仍跟踪 DONE, 但不沿用旧端口 deadline --- */
    g_stub_tick = 14000u;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 100u) == BTDBG_OK);
    assert(app->on_chassis_move(0u, 0.0f, 0.0f, 0u) == BTDBG_OK); /* 旧 deadline=14100 */
    g_stub_tick = 14050u;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 0u) == BTDBG_OK);
    g_stub_notify_calls = 0;
    {
        int i;
        int stop_calls = g_stub_chassis_stop_calls;
        int hold_calls = g_stub_hold_calls;
        int emergency_calls = g_stub_emergency_stop_calls;

        for (i = 0; i < 6; i++)
        {
            g_stub_encoder_total++;              /* 每拍有反馈, 只验证端口 deadline */
            PortExampleCar_Run(g_stub_tick);
            assert(g_stub_motion_state == CMOTION_RUN);
            assert(g_stub_chassis_stop_calls == stop_calls);
            assert(g_stub_notify_calls == 0);
            assert(g_stub_state != BTDBG_ST_FAULT);
            assert(g_stub_reason != BTDBG_R_MOTION_TIMEOUT);
            assert(g_stub_emergency_stop_calls == emergency_calls);
            g_stub_tick += 400u;
        }

        g_stub_motion_state = CMOTION_DONE;
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == 0u);
        assert(g_stub_notify_calls == 1);
        PortExampleCar_Run(++g_stub_tick);
        assert(g_stub_notify_calls == 1);
        g_stub_tick += 800u;                       /* DONE 后静止不误报 NO_FB */
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == 0u);
        assert(g_stub_chassis_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls);
        assert(g_stub_emergency_stop_calls == emergency_calls);
        assert(!DC_Motor_IsEmergencyStopped());
    }
    g_stub_motion_state = CMOTION_IDLE;

    /* --- 3m. 0x34 timeout_ms=0 仍启用 800ms 无反馈守护, fail-closed --- */
    g_stub_tick = 18000u;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 0u) == BTDBG_OK);
    {
        int emergency_calls = g_stub_emergency_stop_calls;
        int stop_calls = g_stub_at8236_stop_calls;
        int hold_calls = g_stub_hold_calls;

        PortExampleCar_Run(g_stub_tick);           /* 静止反馈基线 */
        g_stub_tick += 799u;
        PortExampleCar_Run(g_stub_tick);
        assert(!DC_Motor_IsEmergencyStopped());
        g_stub_tick++;
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_state == BTDBG_ST_FAULT);
        assert(g_stub_reason == BTDBG_R_FAULT_NO_FB);
        assert(DC_Motor_IsEmergencyStopped());
        assert(g_stub_emergency_stop_calls == emergency_calls + 1);
        assert(g_stub_at8236_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(app->on_chassis_move(1u, 100.0f, 50.0f, 0u) == BTDBG_E_STATE);
    }
    reset_estop(cfg);
    g_stub_motion_state = CMOTION_IDLE;
    assert(!DC_Motor_IsEmergencyStopped());

    /* --- 3n. timeout_ms=0 时仍跟踪运动层超时并正常停车 --- */
    g_stub_tick = 18500u;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 0u) == BTDBG_OK);
    g_stub_notify_calls = 0;
    {
        int stop_calls = g_stub_chassis_stop_calls;
        int hold_calls = g_stub_hold_calls;
        int emergency_calls = g_stub_emergency_stop_calls;

        g_stub_motion_state = CMOTION_TIMEOUT;
        PortExampleCar_Run(++g_stub_tick);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);
        assert(g_stub_chassis_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_emergency_stop_calls == emergency_calls);
        assert(!DC_Motor_IsEmergencyStopped());
    }
    g_stub_motion_state = CMOTION_IDLE;

    /* --- 3o. 对向轮计数互相抵消时, 逐轮反馈守卫仍识别到底盘在运动 --- */
    g_stub_tick = 19000u;
    g_stub_encoder_wheel_mode = 1;
    g_stub_encoder_wheel_totals[0] = 100;
    g_stub_encoder_wheel_totals[1] = -100;
    g_stub_encoder_wheel_totals[2] = 100;
    g_stub_encoder_wheel_totals[3] = -100;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 0u) == BTDBG_OK);
    PortExampleCar_Run(g_stub_tick);             /* 四轮反馈基线 */
    {
        int step;
        int emergency_calls = g_stub_emergency_stop_calls;

        for (step = 0; step < 5; step++)
        {
            g_stub_encoder_wheel_totals[0]++;
            g_stub_encoder_wheel_totals[1]--;
            g_stub_encoder_wheel_totals[2]++;
            g_stub_encoder_wheel_totals[3]--;
            g_stub_tick += 200u;                 /* 每次总和仍为零 */
            PortExampleCar_Run(g_stub_tick);
            assert(g_stub_state != BTDBG_ST_FAULT);
            assert(!DC_Motor_IsEmergencyStopped());
            assert(g_stub_emergency_stop_calls == emergency_calls);
        }

        g_stub_motion_state = CMOTION_DONE;
        PortExampleCar_Run(++g_stub_tick);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == 0u);
        assert(!DC_Motor_IsEmergencyStopped());
    }
    g_stub_encoder_wheel_mode = 0;
    g_stub_motion_state = CMOTION_IDLE;

    /* --- 3p. 纯桩注入 CMOTION_FAULT: 同拍 deadline 不得覆盖 FAULT/0x10 --- */
    g_stub_tick = 20000u;
    g_stub_motion_state = CMOTION_RUN;
    assert(app->on_chassis_move(1u, 100.0f, 50.0f, 100u) == BTDBG_OK);
    g_stub_notify_calls = 0;
    g_stub_encoder_total++;
    PortExampleCar_Run(g_stub_tick);
    {
        int state_calls = g_stub_state_calls;
        int emergency_calls = g_stub_emergency_stop_calls;
        int stop_calls = g_stub_at8236_stop_calls;
        int hold_calls = g_stub_hold_calls;
        int soft_stop_calls = g_stub_chassis_stop_calls;
        int straight_calls = g_stub_straight_calls;

        g_stub_motion_state = CMOTION_FAULT;
        g_stub_tick += 100u;                       /* 与端口 deadline 同拍 */
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_state == BTDBG_ST_FAULT);
        assert(g_stub_reason == BTDBG_R_FAULT_NO_FB);
        assert(g_stub_state_calls == state_calls + 1);
        assert(g_stub_notify_calls == 1);
        assert(DC_Motor_IsEmergencyStopped());
        assert(g_stub_emergency_stop_calls == emergency_calls + 1);
        assert(g_stub_at8236_stop_calls == stop_calls);
        assert(g_stub_hold_calls == hold_calls + 1);
        assert(g_stub_chassis_stop_calls == soft_stop_calls);

        g_stub_tick += 900u;
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_state == BTDBG_ST_FAULT);
        assert(g_stub_reason == BTDBG_R_FAULT_NO_FB);
        assert(g_stub_state_calls == state_calls + 1);
        assert(g_stub_notify_calls == 1);
        assert(g_stub_chassis_stop_calls == soft_stop_calls);
        assert(app->on_chassis_move(1u, 100.0f, 50.0f, 100u) == BTDBG_E_STATE);
        assert(g_stub_straight_calls == straight_calls);
        assert(DC_Motor_IsEmergencyStopped());
    }
    reset_estop(cfg);
    g_stub_motion_state = CMOTION_IDLE;
    assert(!DC_Motor_IsEmergencyStopped());

    /* --- Fresh MAll admission: an arbitrary recent ACK is not board readiness. --- */
    {
        int calls = g_stub_upload_calls;
        g_stub_tick = 30000u;
        g_stub_fresh_mode = 2;
        App_GetBoard()->last_total_rx_ms = g_stub_tick - 301u;
        g_stub_board_online = 1u;
        g_stub_board_last_rx_ms = g_stub_tick;
        PortExampleCar_Init();
        assert(!g_ec_bd_ready && !g_ec_pid_pending);
        assert(app->on_motor_ctrl(0u, 1u, 50.0f, 100u) == BTDBG_E_STATE);
        assert(app->on_chassis_move(1u, 200.0f, 50.0f, 5000u) == BTDBG_E_STATE);
        assert(app->on_motor_ctrl(0u, 0u, 0.0f, 0u) == BTDBG_OK);
        assert(app->on_chassis_move(0u, 0.0f, 0.0f, 0u) == BTDBG_OK);
        g_stub_chassis.hold_pending = 1u;
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_upload_calls == calls);
        g_stub_chassis.hold_pending = 0u;
        g_stub_uart_busy = 1u;
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_upload_calls == calls);
        g_stub_uart_busy = 0u;
        g_stub_upload_result = 3u;
        g_stub_primask = 1u;
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_primask == 1u && g_stub_upload_calls == ++calls);
        g_stub_upload_result = 0u;
        PortExampleCar_Run(++g_stub_tick);
        assert(g_stub_upload_calls == ++calls && !g_ec_bd_ready);
        g_stub_primask = 0u;
        PortExampleCar_Run(g_stub_tick + 1999u);
        assert(g_stub_upload_calls == calls);
        g_stub_tick += 2000u;
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_upload_calls == ++calls);
        App_GetBoard()->last_total_rx_ms = g_stub_tick;
        PortExampleCar_Run(g_stub_tick);
        assert(g_ec_bd_ready);
        assert(find_param("BD_READY")->type == BTDBG_U8);
        assert(find_param("PID_PENDING")->type == BTDBG_U8);
    }

    /* --- Single wheel: no false success on BUSY, no interruption of CMotion. --- */
    {
        uint8_t id, mode;
        float target;
        int sends = g_stub_motor_send_calls;
        int enables = g_stub_chassis_enable_calls;
        PortExampleCar_GetLastMotorCmd(&id, &mode, &target);
        g_stub_motor_result = 3u;
        assert(app->on_motor_ctrl(0u, 1u, 50.0f, 0u) == BTDBG_E_BUSY);
        assert(!PortExampleCar_SingleWheelActive() && !g_stub_chassis.external_control);
        assert(g_stub_chassis_enable_calls == enables);
        {
            uint8_t old_id, old_mode;
            float old_target;
            PortExampleCar_GetLastMotorCmd(&old_id, &old_mode, &old_target);
            assert(old_id == id && old_mode == mode && old_target == target);
        }
        g_stub_motor_result = 2u;
        assert(app->on_motor_ctrl(0u, 1u, 50.0f, 0u) == BTDBG_E_STATE);
        assert(g_stub_motor_send_calls == sends + 2);
        g_stub_motor_result = 0u;
        g_stub_motion_state = CMOTION_RUN;
        assert(app->on_motor_ctrl(0u, 1u, 50.0f, 0u) == BTDBG_E_BUSY);
        assert(g_stub_motion_state == CMOTION_RUN && g_stub_motor_send_calls == sends + 2);
        g_stub_motion_state = CMOTION_IDLE;
        assert(app->on_motor_ctrl(0u, 1u, 50.0f, 0u) == BTDBG_OK);
        assert(PortExampleCar_SingleWheelActive() && g_stub_chassis.external_control);
        assert(g_stub_motor_targets[3] == -50);
        sends = g_stub_motor_send_calls;
        g_stub_tick += 49u;
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_motor_send_calls == sends);
        g_stub_tick++;
        g_stub_motor_result = 3u;
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_motor_send_calls == ++sends);
        assert(app->on_motor_ctrl(1u, 1u, 80.0f, 0u) == BTDBG_E_BUSY);
        sends++;
        g_stub_motor_result = 0u;
        PortExampleCar_Run(++g_stub_tick);
        assert(g_stub_motor_send_calls == ++sends && g_stub_motor_targets[3] == -50);
        assert(g_stub_motor_targets[2] == 0);
        PortExampleCar_GetLastMotorCmd(&id, &mode, &target);
        assert(id == 0u && mode == 1u && target == 50.0f);
        assert(app->on_chassis_move(1u, 200.0f, 50.0f, 5000u) == BTDBG_E_BUSY);
        assert(!PortExampleCar_SingleWheelActive() && !g_stub_chassis.external_control);
        PortExampleCar_Run(g_stub_tick + 50u);
        assert(g_stub_motor_send_calls == sends);
        assert(app->on_motor_ctrl(0u, 3u, 10.0f, 0u) == BTDBG_OK);
        PortExampleCar_LocalEstop();
        g_stub_tick += 100u;
        PortExampleCar_Run(g_stub_tick);
        assert(!PortExampleCar_SingleWheelActive() && !g_stub_chassis.external_control);
        assert(app->on_motor_ctrl(0u, 3u, 10.0f, 0u) == BTDBG_E_STATE);
        reset_estop(cfg);
    }

    /* --- PID coalescing, full group, BUSY/error retry, boot, upload, fresh feedback. --- */
    {
        int pid_calls = g_stub_pid_calls;
        int upload_calls = g_stub_upload_calls;
        uint32_t sent;
        g_stub_tick = 40000u;
        App_GetBoard()->last_total_rx_ms = g_stub_tick;
        PortExampleCar_Init();
        g_ec_chassis_spd_kp = 1.1f;
        cfg->on_param_changed(find_param("CHASSIS_SPD_KP"));
        g_stub_tick += 20u;
        g_ec_chassis_spd_ki = 0.2f;
        cfg->on_param_changed(find_param("CHASSIS_SPD_KI"));
        g_stub_tick += 20u;
        g_ec_chassis_spd_kd = 0.7f;
        cfg->on_param_changed(find_param("CHASSIS_SPD_KD"));
        assert(g_ec_pid_pending && !g_ec_bd_ready);
        assert(app->on_chassis_move(1u, 200.0f, 50.0f, 5000u) == BTDBG_E_BUSY);
        assert(app->on_motor_ctrl(0u, 1u, 50.0f, 5000u) == BTDBG_E_BUSY);
        PortExampleCar_Run(g_stub_tick + 99u);
        assert(g_stub_pid_calls == pid_calls);
        g_stub_tick += 100u;
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_pid_calls == pid_calls);
        g_stub_chassis.hold_pending = 1u;
        PortExampleCar_Run(++g_stub_tick);
        assert(g_stub_pid_calls == pid_calls);
        g_stub_chassis.hold_pending = 0u;
        g_stub_pid_result = 3u;
        PortExampleCar_Run(++g_stub_tick);
        assert(g_stub_pid_calls == ++pid_calls && g_ec_pid_pending);
        g_stub_pid_result = 2u;
        PortExampleCar_Run(++g_stub_tick);
        assert(g_stub_pid_calls == ++pid_calls && g_ec_pid_pending);
        g_stub_pid_result = 0u;
        sent = ++g_stub_tick;
        PortExampleCar_Run(sent);
        assert(g_stub_pid_calls == ++pid_calls);
        assert(g_stub_chassis_kp == 1.1f && g_stub_chassis_ki == 0.2f && g_stub_chassis_kd == 0.7f);
        assert(g_ec_pid_pending && !g_ec_bd_ready && g_stub_upload_calls == upload_calls);
        App_GetBoard()->last_total_rx_ms = sent - 1u;
        g_stub_fresh_mode = 1;
        PortExampleCar_LocalEstop();
        PortExampleCar_Run(sent + 599u);
        assert(g_stub_upload_calls == upload_calls && g_stub_pid_calls == pid_calls);
        assert(DC_Motor_IsEmergencyStopped());
        g_stub_upload_result = 3u;
        PortExampleCar_Run(sent + 600u);
        assert(g_stub_upload_calls == ++upload_calls);
        g_stub_upload_result = 0u;
        PortExampleCar_Run(sent + 601u);
        assert(g_stub_upload_calls == ++upload_calls && g_ec_pid_pending && !g_ec_bd_ready);
        assert(app->on_motor_ctrl(0u, 0u, 0.0f, 0u) == BTDBG_OK);
        App_GetBoard()->last_total_rx_ms = sent + 602u;
        g_stub_tick = sent + 602u;
        g_stub_fresh_mode = 2;
        PortExampleCar_Run(g_stub_tick);
        assert(!g_ec_pid_pending && g_ec_bd_ready && g_stub_pid_calls == pid_calls);
        assert(DC_Motor_IsEmergencyStopped());
        assert(app->on_chassis_move(1u, 200.0f, 50.0f, 5000u) == BTDBG_E_STATE);
        reset_estop(cfg);
        assert(app->on_chassis_move(1u, 200.0f, 50.0f, 5000u) == BTDBG_OK);
        assert(app->on_chassis_move(0u, 0.0f, 0.0f, 0u) == BTDBG_OK);
        PortExampleCar_Run(++g_stub_tick);
        assert(g_stub_pid_calls == pid_calls);
    }

    /* --- PID boot and timestamp freshness survive uint32 tick rollover. --- */
    {
        int calls = g_stub_upload_calls;
        g_stub_tick = UINT32_MAX - 699u;
        App_GetBoard()->last_total_rx_ms = g_stub_tick;
        PortExampleCar_Init();
        cfg->on_param_changed(find_param("CHASSIS_SPD_KP"));
        g_stub_tick += 100u;
        PortExampleCar_Run(g_stub_tick);
        g_stub_tick++;
        PortExampleCar_Run(g_stub_tick);
        PortExampleCar_Run(g_stub_tick + 599u);
        assert(g_stub_upload_calls == calls);
        g_stub_tick += 600u;
        PortExampleCar_Run(g_stub_tick);
        assert(g_stub_upload_calls == ++calls);
        App_GetBoard()->last_total_rx_ms = ++g_stub_tick;
        PortExampleCar_Run(g_stub_tick);
        assert(!g_ec_pid_pending && g_ec_bd_ready);
        g_stub_tick += 301u;
        assert(app->on_motor_ctrl(0u, 1u, 50.0f, 0u) == BTDBG_E_STATE);
        g_stub_fresh_mode = 1;
    }

    /* --- 4. 本地物理急停 -> STATE(IDLE, 0x08) --- */
    g_stub_state_calls = 0;
    g_stub_state = (btdbg_state_t)0;
    g_stub_reason = 0;
    PortExampleCar_LocalEstop();
    assert(g_stub_state_calls == 1);
    assert(g_stub_state == BTDBG_ST_IDLE);
    assert(g_stub_reason == BTDBG_R_ESTOP_LOCAL);   /* 0x08 */

    /* --- 4. 故障上报 -> STATE(FAULT, reason) --- */
    PortExampleCar_ReportFault(BTDBG_R_FAULT_NO_FB);
    assert(g_stub_state == BTDBG_ST_FAULT && g_stub_reason == 0x10u);
    PortExampleCar_ReportFault(BTDBG_R_FAULT_STALL);
    assert(g_stub_state == BTDBG_ST_FAULT && g_stub_reason == 0x11u);
    PortExampleCar_ReportFault(BTDBG_R_FAULT_LIMIT);
    assert(g_stub_state == BTDBG_ST_FAULT && g_stub_reason == 0x12u);

    /* --- 5. NotifyMotionDone 与主循环 Run --- */
    g_stub_notify_calls = 0;
    PortExampleCar_NotifyMotionDone();
    assert(g_stub_notify_calls == 1);
    PortExampleCar_Run(1234u);   /* 不应崩溃 */

    assert(g_stub_at8236_stop_calls == 0);  /* soft/hard/单轮停机均由 Hold 请求, 不主循环直发 */
    printf("ALL PASS: port_example_car (hooks/range/motion timeout/feedback/estop reset)\n");
    return 0;
#endif /* BTDBG_HOST_REAL_CORE */
}

#endif /* PORT_CHASSIS_EXTERNAL_TEST */
