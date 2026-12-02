/*
 * test_port_example_car.c - 宿主桩测试: 验证 Example_Car 移植层
 *
 * 覆盖:
 *   1. PortExampleCar_Init 把 HalOps/AppHooks/参数表 正确填入 BtDbg_Config_t;
 *   2. 动作回调的越界码 (0x32/0x33/0x34) 与钳位行为;
 *   3. 本地急停 LocalEstop 推 STATE(IDLE, 0x08);
 *   4. 故障上报 ReportFault 推 STATE(FAULT, 0x10/0x11/0x12).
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

    /* --- 3. 本地物理急停 -> STATE(IDLE, 0x08) --- */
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

    printf("ALL PASS: port_example_car (hooks/range/estop/fault)\n");
    return 0;
}
