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
extern int           g_stub_motion_state;
extern int           g_stub_at8236_stop_calls;
extern int           g_stub_chassis_stop_calls;
extern int           g_stub_emergency_stop_calls;
extern int           g_stub_lift_stop_calls;
extern int           g_stub_chassis_enable_calls;
extern bool          DC_Motor_IsEmergencyStopped(void);
extern uint8_t       g_ec_estop_reset;
extern uint8_t       g_ec_fb_guard_en;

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

/* 舵机行程来自参数默认值 (params_example_car.c)。不要写死数字: 换车/重新标定
 * 时这两个值会变(曾为 0/270, 现车实测 90/180), 写死会让测试与实车脱节。 */
extern float         g_ec_servo_min_deg;
extern float         g_ec_servo_max_deg;

int main(void)
{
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
    assert(app->caps_mask == 0x48u);        /* CAP_CHASSIS_DIFF | CAP_LIFT_AXIS */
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

    /* --- 2b. 0x32 升降 --- */
    assert(app->on_motor_ctrl(4u, 1u, 6.5f, 0u) == BTDBG_OK);             /* 速度环(台架整定) */
    assert(g_stub_lift_speed == 6.5f);
    assert(app->on_motor_ctrl(4u, 3u, 0.0f, 0u) == BTDBG_E_UNSUPPORTED);  /* 开环仍未实现 */
    assert(app->on_motor_ctrl(4u, 2u, 20.0f, 0u) == BTDBG_OK);            /* 位置 OK */

    /* --- 2c. 0x33 舵机钳位 --- */
    g_stub_bucket_armed = 1;
    assert(app->on_servo_ctrl(0u, 999.0f, 0u, &clamped) == BTDBG_OK);
    assert(clamped == g_ec_servo_max_deg);                       /* 钳到上限 */
    assert(g_stub_bucket_angle == (int)(g_ec_servo_max_deg + 0.5f));
    assert(app->on_servo_ctrl(0u, -10.0f, 0u, &clamped) == BTDBG_OK);
    assert(clamped == g_ec_servo_min_deg);                       /* 钳到下限 */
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
        int emergency_calls = g_stub_emergency_stop_calls;

        g_stub_motion_state = CMOTION_TIMEOUT;
        PortExampleCar_Run(3000u);         /* 同时命中运动层 timeout 与端口 deadline */
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);
        assert(g_stub_chassis_stop_calls == stop_calls + 1);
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
        int emergency_calls = g_stub_emergency_stop_calls;

        PortExampleCar_Run(4049u);
        assert(g_stub_motion_state == CMOTION_RUN);
        PortExampleCar_Run(4050u);
        assert(g_stub_state == BTDBG_ST_IDLE);
        assert(g_stub_reason == BTDBG_R_MOTION_TIMEOUT);
        assert(g_stub_chassis_stop_calls == stop_calls + 1);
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
        int emergency_calls = g_stub_emergency_stop_calls;

        PortExampleCar_Run(5001u);
        assert(PortExampleCar_SingleWheelActive());
        assert(g_stub_notify_calls == 0);
        PortExampleCar_Run(5050u);
        assert(!PortExampleCar_SingleWheelActive());
        assert(g_stub_at8236_stop_calls == stop_calls + 1);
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

    printf("ALL PASS: port_example_car (hooks/range/motion timeout/feedback/estop reset)\n");
    return 0;
}
