/**
 * @file    debug.c
 * @brief   分层自检实现(台架调试)
 *
 * @note    每层只验证一件事, 打印 [PASS] / [FAIL 原因]。
 *          打开方式: 改 debug_config.h 里对应的宏为 1, 一次只开一个。
 *          RUN_MODE == RUN_MATCH 时本文件整段不参与编译(见 task_it.c 的 #if)。
 *
 * @note    所有层共用同一套硬件初始化(App_InitDrivers), 与比赛固件完全一致,
 *          避免"调试时能跑、比赛时配置不同"这类问题。
 */

/* Includes ------------------------------------------------------------------*/
#include "debug.h"
#if (chassis_20cm_debug == 1)
#include "debug_chassis_20cm.h"
#endif
#if (encoder_dir_debug == 1)
#include "debug_encoder_dir.h"
#endif
#if (wheel_probe_debug == 1)
#include "debug_wheel_probe.h"
#endif
#if (chassis_dist_debug == 1)
#include "debug_chassis_20cm.h"
#include "debug_serial_gate.h"
#endif
#if (bench_debug == 1)
#include "bench_cmd.h"
#endif
#if (speed_dir_debug == 1)
#include "debug_stop_guard.h"
#endif
#if (single_motor_safe_probe == 1)
#include "debug_speed_probe.h"
#endif

#if (RUN_MODE != RUN_MATCH)

#include "app.h"
#include "app_config.h"
#include "app_script.h"
#include "app_log.h"
#include "chassis.h"
#include "chassis_motion.h"
#include "lift.h"
#include "bucket.h"
#include "dc_motor.h"
#include "drv_encoder.h"
#include "drv_uart.h"
#include "port_example_car.h"   /* PortExampleCar_SingleWheelActive */
#include "drv_tim.h"
#include "at8236.h"
#include "usart.h"
#include "uart_config.h"
#include "main.h"
#include <math.h>

#if (DEBUG_VISION_ENABLE == 1)
#include "debug_vision.h"
#endif

/*==============================================================================
 * 公共
 *============================================================================*/
/* 用极简整数打印: 本机 64K Flash, UART_Port_Printf 会把 vsnprintf 拉进来 */
#define DBG(fmt, ...)  AppLog_Printf(fmt, ##__VA_ARGS__)

/* 把毫米小数量化成 "整数.两位小数" 打印(newlib-nano 无浮点 printf)
   注意: 小数部分取绝对值, 否则 5.4 会打成 "5.-40" */
#define MM_INT(v)     ((long)(v))
#define MM_FRAC(v)    ((long)(((v) - (float)(long)(v)) * 100.0f * \
                              ((((v) - (float)(long)(v)) < 0.0f) ? -1.0f : 1.0f)))

/* 各调试层共用的节流打印时间戳(打开蓝牙可视化时本文件的文本自检不编译)
   并非每一层都用它, 故标记 unused 以免切换调试层时出现 -Wunused-variable */
#if (DEBUG_VISION_ENABLE == 0)
static uint32_t s_last_print_ms __attribute__((unused));
#endif

/*==============================================================================
 * 存活心跳: PC13 每秒翻转一次 + 终端每秒一行.
 *
 * 主循环卡死(阻塞等 UART/Flash、长临界区、HardFault)时灯停、终端停,
 * 台架上据此判断固件是否还活着; 只翻一个 GPIO, 不影响任何测试时序.
 * 可视化构建(app_log 为空实现)只闪灯不打印, 避免污染二进制通道.
 *============================================================================*/
#define DBG_ALIVE_PERIOD_MS 1000U

static void debug_alive_tick(uint32_t now_ms)
{
    static uint32_t s_next_ms = 0U;
    static uint32_t s_beats   = 0U;

    if ((int32_t)(now_ms - s_next_ms) < 0)
    {
        return;
    }
    s_next_ms = now_ms + DBG_ALIVE_PERIOD_MS;
    s_beats++;

    HAL_GPIO_TogglePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin);
    DBG("[alive] beat=%lu tick=%lu\r\n",
        (unsigned long)s_beats, (unsigned long)now_ms);
}

/* 控制节拍实现标记: 某些层需要自己跑 Chassis_Task, 用一个宏统一开关 */
#if (motor_open_debug == 1) || (motor_pid_debug == 1) || \
    (chassis_debug == 1)    || (chassis_20cm_debug == 1) || \
    (chassis_dist_debug == 1) || (bench_debug == 1) || \
    (script_debug == 1)    || \
    (test_4_debug == 1)     || (seq_debug == 1) || \
    (DEBUG_VISION_ENABLE == 1)
/* 可视化通道(0x32 轮速 / 0x34 底盘动作)同样要靠 Chassis_Task + ChassisMotion_Tick
 * 推进, 否则指令被接受、状态机也建好了, 但轮子不会动. */
#define DBG_NEED_CHASSIS_TICK  1
#else
#define DBG_NEED_CHASSIS_TICK  0
#endif

/*==============================================================================
 * 第 1 层: uart_debug —— USART1 打印与回显
 *============================================================================*/
#if (DEBUG_VISION_ENABLE == 1)
/* 蓝牙可视化独占 USART1: 本文件的文本自检一律不编译, 避免"定义了没人用"。
   Debug_Init/Debug_Run 也只在 DEBUG_VISION_ENABLE==0 时被调用(见文件末尾)。 */
#elif (uart_debug == 1)

static void UartRxEcho(UART_PortObject *port, uint8_t *data, uint16_t size)
{
    (void)UART_Port_Send(port, data, size);   /* 原样回显 */
}

static void Debug_Init(void)
{
    uart1_port.on_rx = UartRxEcho;
    DBG("[uart] [PASS] 用串口助手 %u 发任意字节, 应原样回显\r\n",
        (unsigned)UART_DEBUG_BAUD);
}

static void Debug_Run(uint32_t now)
{
    if ((now - s_last_print_ms) >= 1000U)
    {
        s_last_print_ms = now;
        DBG("[uart] [PASS] tx=%lu rx=%lu err=%lu\r\n",
            (unsigned long)uart1_port.stats.tx_count,
            (unsigned long)uart1_port.stats.rx_count,
            (unsigned long)(uart1_port.stats.rx_error + uart1_port.stats.err_count));
    }
}

/*==============================================================================
 * 第 2 层: encoder_debug —— 升降编码器(TIM2), 不动作
 *============================================================================*/
#elif (encoder_debug == 1)

static int32_t s_enc_last;

static void Debug_Init(void)
{
    DBG("[enc] [PASS] TIM2 编码器已接入 | 手转丝杆, 观察计数与方向\r\n");
}

static void Debug_Run(uint32_t now)
{
    if ((now - s_last_print_ms) >= 200U)
    {
        int32_t cnt;
        float   mm;

        s_last_print_ms = now;
        cnt = ENCODER_GetCount(&Lift_GetObject()->motor.encoder);
        mm  = Lift_GetHeight();

        DBG("[enc] cnt=%ld d=%ld h=%ld.%.2ld mm\r\n",
            (long)cnt, (long)(cnt - s_enc_last), MM_INT(mm), MM_FRAC(mm));
        s_enc_last = cnt;
    }
}

/*==============================================================================
 * 第 3 层: motor_open_debug —— AT8236 驱动板速度指令(电机会转!)
 *============================================================================*/
#elif (motor_open_debug == 1)

static uint32_t s_phase_ms;
static uint8_t  s_phase;
static float    s_cmd;

static void Debug_Init(void)
{
    DC_Motor_Enable(DC_MOTOR_FL, true);
    s_phase_ms = HAL_GetTick();
    s_phase    = 0U;
    s_cmd      = 0.0f;
    DBG("[motor] [PASS] 四轮 +200 -> -200 -> 0 mm/s 循环(请架空车轮!)\r\n");
}

static void Debug_Run(uint32_t now)
{
    Chassis_Feedback_t fb;
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();

    if (ch == NULL)
    {
        DBG("[motor] [FAIL] 驱动板/底盘初始化失败\r\n");
        return;
    }

    if ((now - s_phase_ms) >= 1500U)
    {
        s_phase_ms = now;
        s_phase    = (uint8_t)((s_phase + 1U) % 3U);
        s_cmd      = (s_phase == 0U) ? 200.0f :
                     (s_phase == 1U) ? -200.0f : 0.0f;

        (void)Chassis_SetWheelSpeeds(ch, s_cmd, s_cmd);
    }

    Chassis_GetFeedback(ch, &fb);

    if ((now - s_last_print_ms) >= 500U)
    {
        s_last_print_ms = now;
        DBG("[motor] cmd=%ld | LF=%ld LR=%ld RF=%ld RR=%ld\r\n",
            (long)s_cmd,
            (long)fb.wheel_speed_mmps[0], (long)fb.wheel_speed_mmps[1],
            (long)fb.wheel_speed_mmps[2], (long)fb.wheel_speed_mmps[3]);
    }
}

/*==============================================================================
 * 第 4 层: motor_pid_debug —— AT8236 速度阶跃(电机会转!)
 *============================================================================*/
#elif (motor_pid_debug == 1)

static const float s_steps[] = { 100.0f, 200.0f, 300.0f, 0.0f };
static uint8_t  s_step_idx;
static uint32_t s_step_ms;

static void Debug_Init(void)
{
    DC_Motor_Enable(DC_MOTOR_FL, true);
    s_step_idx = 0U;
    s_step_ms  = HAL_GetTick();
    DBG("[pid] [PASS] 速度阶跃 100/200/300/0 mm/s, 每档 3s(请架空车轮!)\r\n");
}

static void Debug_Run(uint32_t now)
{
    Chassis_Feedback_t fb;
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();

    if (ch == NULL)
    {
        DBG("[pid] [FAIL] 底盘未就绪\r\n");
        return;
    }

    if ((now - s_step_ms) >= 3000U)
    {
        s_step_ms = now;
        s_step_idx = (uint8_t)((s_step_idx + 1U) %
                      (uint8_t)(sizeof(s_steps) / sizeof(s_steps[0])));
        (void)Chassis_SetWheelSpeeds(ch, s_steps[s_step_idx], s_steps[s_step_idx]);
    }

    Chassis_GetFeedback(ch, &fb);
    if ((now - s_last_print_ms) >= 100U)
    {
        s_last_print_ms = now;
        DBG("[pid] tgt=%ld | LF=%ld LR=%ld RF=%ld RR=%ld\r\n",
            (long)s_steps[s_step_idx],
            (long)fb.wheel_speed_mmps[0], (long)fb.wheel_speed_mmps[1],
            (long)fb.wheel_speed_mmps[2], (long)fb.wheel_speed_mmps[3]);
    }
}

/*==============================================================================
 * 第 9 层: single_motor_debug —— 单通道正反转(电机会转!)
 *   绕开底盘左右分组, 直接对驱动板某一个通道发速度, 用于逐个排查
 *   电机/接线/方向。编译条件: single_motor_debug==1 且 motor1..4 恰好一个为 1
 *   (debug_config.h 已用 #error 保证)。
 *============================================================================*/
/*==============================================================================
 * bench_debug —— 台架统一控制台(串口命令, 会真的开动!)
 *
 *   把"单电机转向 / 编码器方向 / 整车定距 / 停车"收敛到同一层,
 *   解析在 bench_cmd.c(纯逻辑, 有宿主用例), 这里只负责执行与打印。
 *      S 状态   E 编码器观察   X 立即停车   R 复位
 *      M<ch> [ms] [mmps]  单通道短脉冲(默认 200ms / 50mm/s)
 *      D [mm] [mmps]      整车定距(默认 100mm / 50mm/s)
 *   运动期间收到任何串口字节 = 立即零 PWM 停车; 所有动作都有硬性上限。
 *============================================================================*/
#elif (bench_debug == 1)

#define BENCH_LINE_MAX        24U
#define BENCH_WATCH_MS       250U
#define BENCH_FEEDBACK_MAX_MS 1500U
#define BENCH_DIST_TIMEOUT_MS 8000U

typedef enum
{
    BENCH_IDLE = 0,
    BENCH_ENCODER,
    BENCH_MOTOR,
    BENCH_DIST
} BenchState;

static struct
{
    volatile char    line[BENCH_LINE_MAX];
    volatile uint8_t len;
    volatile uint8_t line_ready;
    volatile uint8_t overflow;
    volatile uint8_t busy;       /* 有动作在跑: 收到任何字节就停车 */
    volatile uint8_t stop_req;
    char             cmd[BENCH_LINE_MAX];
    uint8_t          cmd_len;
} s_bc;

static BenchState s_bc_state;
static uint32_t   s_bc_next_ms;
static uint32_t   s_bc_deadline_ms;
static uint8_t    s_bc_channel;
static int16_t    s_bc_speed;
static int32_t    s_bc_base[AT8236_MOTOR_NUM];
static int32_t    s_bc_target_mm;

static void bench_uart_rx(UART_PortObject *port, uint8_t *data, uint16_t size)
{
    (void)port;
    if ((data == 0) || (size == 0U))
    {
        s_bc.stop_req = 1U;
        return;
    }
    /* 运动中任何输入都当作急停, 不再解析内容 */
    if (s_bc.busy != 0U)
    {
        s_bc.stop_req = 1U;
        return;
    }

    for (uint16_t i = 0U; i < size; ++i)
    {
        char c = (char)data[i];
        if ((c == '\r') || (c == '\n'))
        {
            if ((s_bc.len > 0U) && (s_bc.line_ready == 0U))
            {
                uint8_t n = s_bc.len;
                for (uint8_t k = 0U; k < n; ++k) { s_bc.cmd[k] = s_bc.line[k]; }
                s_bc.cmd[n] = '\0';
                s_bc.cmd_len = n;
                s_bc.line_ready = 1U;
            }
            s_bc.len = 0U;
        }
        else if (s_bc.len < (BENCH_LINE_MAX - 1U))
        {
            s_bc.line[s_bc.len] = c;
            s_bc.len = (uint8_t)(s_bc.len + 1U);
        }
        else
        {
            s_bc.overflow = 1U;
            s_bc.len = 0U;
        }
    }
}

static void bench_uart_error(UART_PortObject *port)
{
    (void)port;
    s_bc.stop_req = 1U;
}

static void bench_snapshot(int32_t out[AT8236_MOTOR_NUM])
{
    AT8236_Object *bd = App_GetBoard();
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    for (uint8_t i = 0U; i < AT8236_MOTOR_NUM; ++i)
    {
        out[i] = (bd != NULL) ? bd->encoder_total[i] : 0;
    }
    __set_PRIMASK(primask);
}

static uint8_t bench_fresh(uint32_t now)
{
    AT8236_Object *bd = App_GetBoard();
    return (uint8_t)((bd != NULL) &&
                     AT8236_HasFreshTotals(bd, now, BENCH_FEEDBACK_MAX_MS));
}

/* 统一停车出口: 先撤底盘动作请求, 再让驱动板滑行(本层 hold 已被覆盖成 $pwm:0) */
static void bench_stop(void)
{
    AT8236_Object *bd = App_GetBoard();
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();

    if (ch != NULL) { ChassisMotion_Hold(); }
    if (bd != NULL) { (void)AT8236_Coast(bd); }
    s_bc.busy = 0U;
    s_bc_state = BENCH_IDLE;
}

static void bench_print_status(uint32_t now)
{
    AT8236_Object *bd = App_GetBoard();
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();
    int32_t counts[AT8236_MOTOR_NUM];
    uint32_t age_ms = 0U;
    Chassis_Odometry_t odom = {0};

    if (bd == NULL || ch == NULL)
    {
        DBG("[bench] chassis/AT8236 未就绪\r\n");
        return;
    }
    bench_snapshot(counts);
    if (bd->totals_valid != 0U)
    {
        int32_t diff = (int32_t)(now - bd->last_total_rx_ms);
        age_ms = (diff > 0) ? (uint32_t)diff : 0U;
    }
    else
    {
        age_ms = 9999U;
    }
    Chassis_GetOdometry(ch, &odom);
    DBG("[bench] fresh=%u age=%lums M1=%ld M2=%ld M3=%ld M4=%ld\r\n",
        (unsigned)bench_fresh(now), (unsigned long)age_ms,
        (long)counts[0], (long)counts[1], (long)counts[2], (long)counts[3]);
    DBG("[bench] odom x=%ld y=%ld rx=%lu MAll=%lu MSpd=%lu tx=%lu busy=%lu\r\n",
        (long)odom.x_mm, (long)odom.y_mm,
        (unsigned long)bd->stats.rx_frames,
        (unsigned long)bd->stats.total_frames,
        (unsigned long)bd->stats.speed_frames,
        (unsigned long)bd->stats.tx_ok,
        (unsigned long)bd->stats.tx_busy);
}

static void bench_motor_start(const BenchCmd *cmd, uint32_t now)
{
    AT8236_Object *bd = App_GetBoard();
    int16_t speed[AT8236_MOTOR_NUM] = { 0, 0, 0, 0 };

    if ((bd == NULL) || (bench_fresh(now) == 0U))
    {
        DBG("[bench] [FAIL] 反馈不新鲜, 拒绝动作\r\n");
        return;
    }
    bench_snapshot(s_bc_base);
    speed[cmd->channel] = cmd->speed_mmps;
    if (AT8236_SetSpeedArray(bd, speed) != 0U)
    {
        DBG("[bench] [FAIL] 指令忙, 未下发\r\n");
        return;
    }
    s_bc_channel = cmd->channel;
    s_bc_speed = cmd->speed_mmps;
    s_bc_deadline_ms = now + cmd->duration_ms;
    s_bc_state = BENCH_MOTOR;
    s_bc.busy = 1U;
    DBG("[bench] M%u %dmm/s for %ums\r\n",
        (unsigned)(cmd->channel + 1U), (int)cmd->speed_mmps,
        (unsigned)cmd->duration_ms);
}

static void bench_dist_start(const BenchCmd *cmd, uint32_t now)
{
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();

    if ((ch == NULL) || (bench_fresh(now) == 0U))
    {
        DBG("[bench] [FAIL] 反馈不新鲜, 拒绝动作\r\n");
        return;
    }
    bench_snapshot(s_bc_base);
    DC_Motor_Enable(DC_MOTOR_FL, true);
    if (ChassisMotion_MoveStraight((float)cmd->distance_mm,
                                   (float)((cmd->speed_mmps < 0) ?
                                           -cmd->speed_mmps : cmd->speed_mmps),
                                   BENCH_DIST_TIMEOUT_MS) != 0U)
    {
        DBG("[bench] [FAIL] 定距启动失败\r\n");
        bench_stop();
        return;
    }
    s_bc_target_mm = cmd->distance_mm;
    s_bc_deadline_ms = now + BENCH_DIST_TIMEOUT_MS;
    s_bc_state = BENCH_DIST;
    s_bc.busy = 1U;
    DBG("[bench] D %ldmm at %ldmm/s\r\n",
        (long)cmd->distance_mm,
        (long)((cmd->speed_mmps < 0) ? -cmd->speed_mmps : cmd->speed_mmps));
}

static void bench_report_delta(const char *tag)
{
    int32_t now_count[AT8236_MOTOR_NUM];

    bench_snapshot(now_count);
    DBG("[bench] %s delta M1=%ld M2=%ld M3=%ld M4=%ld\r\n", tag,
        (long)(now_count[0] - s_bc_base[0]),
        (long)(now_count[1] - s_bc_base[1]),
        (long)(now_count[2] - s_bc_base[2]),
        (long)(now_count[3] - s_bc_base[3]));
}

static void bench_dispatch(const BenchCmd *cmd, uint32_t now)
{
    switch (cmd->type)
    {
        case BC_CMD_NONE:
            break;

        case BC_CMD_STATUS:
            bench_print_status(now);
            break;

        case BC_CMD_ENCODER:
            s_bc_state = BENCH_ENCODER;
            s_bc_next_ms = now;
            s_bc.busy = 0U;
            DBG("[bench] 编码器观察: 手转轮子看计数, X 退出\r\n");
            break;

        case BC_CMD_STOP:
            bench_stop();
            DBG("[bench] 已停车(零 PWM)\r\n");
            break;

        case BC_CMD_RESET:
            bench_stop();
            s_bc.overflow = 0U;
            s_bc.stop_req = 0U;
            DBG("[bench] 已复位到待命\r\n");
            break;

        case BC_CMD_MOTOR:
            bench_motor_start(cmd, now);
            break;

        case BC_CMD_DISTANCE:
            bench_dist_start(cmd, now);
            break;

        case BC_CMD_INVALID:
        default:
            DBG("[bench] 未知或越界命令; 用法 S E X R M<1-4> [ms] [mmps] D [mm] [mmps]\r\n");
            break;
    }
}

static void Debug_Init(void)
{
    AT8236_Object *bd = App_GetBoard();
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();

    s_bc.len = 0U;
    s_bc.line_ready = 0U;
    s_bc.overflow = 0U;
    s_bc.busy = 0U;
    s_bc.stop_req = 0U;
    s_bc_state = BENCH_IDLE;
    s_bc_next_ms = HAL_GetTick();

    uart1_port.on_rx = bench_uart_rx;
    uart1_port.on_error = bench_uart_error;

    if (bd == NULL || ch == NULL)
    {
        DBG("[bench] [FAIL] chassis/AT8236 未就绪; 只打印, 不动作\r\n");
        return;
    }
    (void)AT8236_Coast(bd);
    DBG("[bench] LAYER OK. S=status E=encoder X=stop R=reset\r\n");
    DBG("[bench] M<1-4> [ms] [mmps] 单通道; D [mm] [mmps] 整车定距\r\n");
    DBG("[bench] 运动期间任何串口输入 = 立即零 PWM; 反馈过期自动拒绝\r\n");
}

static void Debug_Run(uint32_t now)
{
    AT8236_Object *bd = App_GetBoard();

    if (bd != NULL) { AT8236_Task(bd, now); }

    /* 急停优先: 输入中止 / 缓冲区溢出 / 反馈过期 */
    if ((s_bc.stop_req != 0U) || (s_bc.overflow != 0U))
    {
        if ((s_bc.busy != 0U) || (s_bc_state != BENCH_IDLE))
        {
            bench_stop();
            bench_report_delta("STOP");
            DBG("[bench] 被输入中止; 零 PWM 持续\r\n");
        }
        if (s_bc_state == BENCH_ENCODER) { s_bc_state = BENCH_IDLE; }
        s_bc.stop_req = 0U;
        s_bc.overflow = 0U;
        s_bc.line_ready = 0U;
        s_bc.cmd_len = 0U;
    }

    if (s_bc.line_ready != 0U)
    {
        BenchCmd cmd;
        s_bc.line_ready = 0U;
        if (BenchCmd_Parse(s_bc.cmd, s_bc.cmd_len, &cmd) != 0U)
        {
            bench_dispatch(&cmd, now);
        }
        s_bc.cmd_len = 0U;
    }

    switch (s_bc_state)
    {
        case BENCH_MOTOR:
            if ((int32_t)(now - s_bc_deadline_ms) >= 0)
            {
                bench_stop();
                bench_report_delta("PULSE-END");
            }
            break;

        case BENCH_DIST:
        {
            ChassisMotionState_e st = ChassisMotion_GetState();
            if (bench_fresh(now) == 0U)
            {
                bench_stop();
                bench_report_delta("FEEDBACK-LOST");
                DBG("[bench] [FAIL] 反馈过期, 已停车\r\n");
            }
            else if (st == CMOTION_DONE)
            {
                bench_stop();
                bench_report_delta("DONE");
            }
            else if ((st == CMOTION_TIMEOUT) || (st == CMOTION_FAULT) ||
                     ((int32_t)(now - s_bc_deadline_ms) >= 0))
            {
                bench_stop();
                bench_report_delta("ABORT");
                DBG("[bench] [FAIL] 定距超时或故障\r\n");
            }
            break;
        }

        case BENCH_ENCODER:
            if ((int32_t)(now - s_bc_next_ms) >= 0)
            {
                int32_t counts[AT8236_MOTOR_NUM];
                s_bc_next_ms = now + BENCH_WATCH_MS;
                bench_snapshot(counts);
                DBG("[bench] M1=%ld M2=%ld M3=%ld M4=%ld\r\n",
                    (long)counts[0], (long)counts[1],
                    (long)counts[2], (long)counts[3]);
            }
            break;

        case BENCH_IDLE:
        default:
            break;
    }
}

/*==============================================================================
 * chassis_dist_debug —— 整车定距自检(会真的开动!)
 *
 *   流程: 等新鲜 MAll -> 稳定窗 -> ARMED(等串口 'G')
 *         -> ChassisMotion_MoveStraight(默认 100mm / 50mm/s) -> 零 PWM 停车
 *   护栏: 无进展 800ms / 总时限 8s / 反馈过期 / 任何其它串口字节立即停车
 *   停车: Chassis 的 hold 在本层被 app.c 覆盖成 $pwm:0 滑行, 不发 $spd:0
 *============================================================================*/
#elif (chassis_dist_debug == 1)

#ifndef CHASSIS_DIST_TARGET_MM
#define CHASSIS_DIST_TARGET_MM   100.0f
#endif
#ifndef CHASSIS_DIST_SPEED_MMPS
#define CHASSIS_DIST_SPEED_MMPS   50.0f
#endif

typedef struct
{
    AT8236_Object  *board;
    Chassis_Object *chassis;
    int32_t base_count[AT8236_MOTOR_NUM];
    float   start_x;
    float   start_y;
    float   start_yaw;
} DistCtx;

static DistCtx      s_dist;
static Debug20      s_dist20;
static SerialGate   s_dist_gate;
static uint8_t      s_dist_start_req;
static uint8_t      s_dist_state_seen;
static uint32_t     s_dist_diag_ms;

static void dist_uart_rx(UART_PortObject *port, uint8_t *data, uint16_t size)
{
    (void)port;
    SerialGate_Push(&s_dist_gate, data, size);
}

static void dist_uart_error(UART_PortObject *port)
{
    (void)port;
    SerialGate_SetAbort(&s_dist_gate);
}

static uint8_t dist_feedback(void *ctx, uint32_t now_ms)
{
    DistCtx *c = (DistCtx *)ctx;
    return (uint8_t)(c != NULL && c->board != NULL &&
                     AT8236_HasFreshTotals(c->board, now_ms, 1500U));
}

static void dist_counters(void *ctx, int32_t out[D20_ENCODER_COUNT])
{
    DistCtx *c = (DistCtx *)ctx;
    uint32_t primask;

    if (c == NULL || c->board == NULL || out == NULL) { return; }
    primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0U; i < D20_ENCODER_COUNT; ++i)
    {
        out[i] = c->board->encoder_total[i];
    }
    __set_PRIMASK(primask);
}

static uint8_t dist_estop(void *ctx)
{
    (void)ctx;
    /* 串口中止是唯一的软件急停; PB12 未装配, 不能用它当护栏 */
    return SerialGate_Aborted(&s_dist_gate);
}

static uint8_t dist_motion(void *ctx)
{
    ChassisMotionState_e state;
    (void)ctx;
    state = ChassisMotion_GetState();
    if (state == CMOTION_RUN)  { return 0U; }
    if (state == CMOTION_DONE) { return 2U; }
    return 1U;
}

static int32_t dist_distance(void *ctx)
{
    DistCtx *c = (DistCtx *)ctx;
    float x, y, yaw;
    float rad;

    if (c == NULL || c->chassis == NULL) { return 0; }
    ChassisMotion_GetPose(&x, &y, &yaw);
    (void)yaw;
    rad = c->start_yaw * 0.017453292519943295f;
    return (int32_t)(((x - c->start_x) * cosf(rad)) +
                     ((y - c->start_y) * sinf(rad)));
}

static uint8_t dist_start(void *ctx, float mm, float speed, uint32_t timeout)
{
    DistCtx *c = (DistCtx *)ctx;

    if (c == NULL || c->chassis == NULL) { return 0U; }
    ChassisMotion_GetPose(&c->start_x, &c->start_y, &c->start_yaw);
    DC_Motor_Enable(DC_MOTOR_FL, true);
    return (uint8_t)(ChassisMotion_MoveStraight(mm, speed, timeout) == 0U);
}

static void dist_hold(void *ctx)
{
    DistCtx *c = (DistCtx *)ctx;

    if (c != NULL && c->chassis != NULL)
    {
        /* 停止请求走 Chassis 的 pending 路径, 失败会逐拍重试;
           本层 hold 已被覆盖成滑行, 所以这里不会发 $spd:0 */
        ChassisMotion_Hold();
        (void)Chassis_Hold(c->chassis);
        DC_Motor_Enable(DC_MOTOR_FL, false);
    }
}

static uint8_t dist_start_requested(void *ctx)
{
    (void)ctx;
    if (s_dist_start_req == 0U) { return 0U; }
    s_dist_start_req = 0U;
    return 1U;
}

static void dist_snapshot_base(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    for (uint8_t i = 0U; i < AT8236_MOTOR_NUM; ++i)
    {
        s_dist.base_count[i] = (s_dist.board != NULL) ?
            s_dist.board->encoder_total[i] : 0;
    }
    __set_PRIMASK(primask);
}

static void dist_report(const char *tag)
{
    int32_t now_count[AT8236_MOTOR_NUM];
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    for (uint8_t i = 0U; i < AT8236_MOTOR_NUM; ++i)
    {
        now_count[i] = (s_dist.board != NULL) ?
            s_dist.board->encoder_total[i] : 0;
    }
    __set_PRIMASK(primask);

    DBG("[dist] %s achieved=%ldmm target=%ldmm\r\n",
        tag, (long)dist_distance(&s_dist), (long)s_dist20.target_mm);
    DBG("[dist] count delta M1=%ld M2=%ld M3=%ld M4=%ld\r\n",
        (long)(now_count[0] - s_dist.base_count[0]),
        (long)(now_count[1] - s_dist.base_count[1]),
        (long)(now_count[2] - s_dist.base_count[2]),
        (long)(now_count[3] - s_dist.base_count[3]));
}

static const char *dist_fail_name(Debug20_Failure f)
{
    switch (f)
    {
        case D20_FAIL_FEEDBACK_TIMEOUT: return "feedback-wait-timeout";
        case D20_FAIL_FEEDBACK_STALE:   return "feedback-stale";
        case D20_FAIL_NO_PROGRESS:      return "no-forward-progress-800ms";
        case D20_FAIL_MOTION_TIMEOUT:   return "motion-timeout-or-fault";
        case D20_FAIL_ESTOP:            return "serial-abort";
        case D20_FAIL_START:            return "motion-start-failed";
        case D20_FAIL_HARDWARE_KEY_NOT_CONFIGURED: return "key-not-configured";
        default:                        return "unknown";
    }
}

static void Debug_Init(void)
{
    DistCtx *c = &s_dist;

    c->board   = App_GetBoard();
    c->chassis = (Chassis_Object *)App_GetChassis();
    c->start_x = 0.0f;
    c->start_y = 0.0f;
    c->start_yaw = 0.0f;

    SerialGate_Reset(&s_dist_gate);
    s_dist_start_req = 0U;
    s_dist_state_seen = 255U;
    s_dist_diag_ms = HAL_GetTick();
    dist_snapshot_base();

    uart1_port.on_rx = dist_uart_rx;
    uart1_port.on_error = dist_uart_error;

    Debug20_Init(&s_dist20, HAL_GetTick());
    s_dist20.target_mm = CHASSIS_DIST_TARGET_MM;
    s_dist20.speed_mmps = CHASSIS_DIST_SPEED_MMPS;

    if (c->board == NULL || c->chassis == NULL)
    {
        DBG("[dist] [FAIL] chassis/AT8236 未就绪, HOLD\r\n");
        SerialGate_SetAbort(&s_dist_gate);
        return;
    }

    (void)Chassis_Hold(c->chassis);   /* 本层 hold = $pwm:0 */
    DBG("[dist] target=%ldmm speed=%ldmm/s; stop = PWM zero (coast)\r\n",
        (long)s_dist20.target_mm, (long)s_dist20.speed_mmps);
    DBG("[dist] wait fresh MAll -> ARMED; then send 'GO' (two bytes). other bytes = stop\r\n");
    DBG("[dist] 'R' re-arms after DONE/ABORTED; token is not authentication\r\n");
}

static void Debug_Run(uint32_t now)
{
    Debug20_IO io = { dist_feedback, dist_counters, dist_estop, dist_motion,
                      dist_distance, dist_start, dist_hold,
                      dist_start_requested, &s_dist };
    uint8_t events;
    uint8_t terminal = (uint8_t)((s_dist20.state == D20_DONE) ||
                                 (s_dist20.state == D20_ABORTED));

    events = SerialGate_Poll(&s_dist_gate,
                             (uint8_t)(s_dist20.state == D20_ARMED),
                             terminal);
    if ((events & SG_EVENT_START) != 0U)
    {
        s_dist_start_req = 1U;
        dist_snapshot_base();
    }
    if ((events & SG_EVENT_REARM) != 0U)
    {
        SerialGate_Reset(&s_dist_gate);
        Debug20_Init(&s_dist20, now);
        s_dist20.target_mm = CHASSIS_DIST_TARGET_MM;
        s_dist20.speed_mmps = CHASSIS_DIST_SPEED_MMPS;
        s_dist_state_seen = 255U;
        s_dist_start_req = 0U;
        dist_snapshot_base();
        DBG("[dist] re-armed; waiting for fresh MAll again\r\n");
    }

    Debug20_Tick(&s_dist20, now, &io);

    if ((uint8_t)s_dist20.state != s_dist_state_seen)
    {
        s_dist_state_seen = (uint8_t)s_dist20.state;
        if (s_dist20.state == D20_ARMED)
        {
            DBG("[dist] ARMED: send 'GO' to run %ldmm at %ldmm/s\r\n",
                (long)s_dist20.target_mm, (long)s_dist20.speed_mmps);
        }
        else if (s_dist20.state == D20_RUNNING)
        {
            DBG("[dist] RUNNING; zero PWM on target/timeout/abort\r\n");
        }
        else if (s_dist20.state == D20_DONE)
        {
            dist_report("DONE");
        }
        else if (s_dist20.state == D20_ABORTED)
        {
            DBG("[dist] ABORTED: %s\r\n", dist_fail_name(s_dist20.failure));
            dist_report("ABORTED");
            DBG("[dist] zero PWM keeps repeating; cut motor power if it keeps moving\r\n");
        }
    }

    if ((s_dist20.state == D20_RUNNING) && ((uint32_t)(now - s_dist_diag_ms) >= 250U))
    {
        int32_t counts[AT8236_MOTOR_NUM] = {0, 0, 0, 0};
        s_dist_diag_ms = now;
        dist_counters(&s_dist, counts);
        DBG("[dist] run d=%ldmm M1=%ld M2=%ld M3=%ld M4=%ld cmd=%ld,%ld\r\n",
            (long)dist_distance(&s_dist),
            (long)counts[0], (long)counts[1], (long)counts[2], (long)counts[3],
            (long)Chassis_GetWheelCommand(s_dist.chassis, 0U),
            (long)Chassis_GetWheelCommand(s_dist.chassis, 2U));
    }
}

#elif (single_motor_debug == 1) && (single_motor_safe_probe == 1)

#define SAFE_PROBE_RX_CAPACITY 16U
#define SAFE_PROBE_RX_MASK     (SAFE_PROBE_RX_CAPACITY - 1U)

static SpeedProbe s_safe_probe;
static volatile uint8_t s_safe_rx_data[SAFE_PROBE_RX_CAPACITY];
static volatile uint8_t s_safe_rx_head;
static volatile uint8_t s_safe_rx_tail;
static volatile uint8_t s_safe_rx_overflow;
static volatile uint8_t s_safe_rx_abort;
static uint8_t s_safe_rearmed;
static uint8_t s_safe_start_pending;
static uint8_t s_safe_command_active;

static void safe_probe_uart_rx(UART_PortObject *port, uint8_t *data, uint16_t size)
{
    if (port == NULL || data == NULL || size == 0U)
    {
        s_safe_rx_abort = 1U;
        return;
    }

    for (uint16_t i = 0U; i < size; ++i)
    {
        uint8_t head = s_safe_rx_head;
        uint8_t next = (uint8_t)((head + 1U) & SAFE_PROBE_RX_MASK);
        if (next == s_safe_rx_tail)
        {
            s_safe_rx_overflow = 1U;
            break;
        }
        s_safe_rx_data[head] = data[i];
        s_safe_rx_head = next;
    }
}

static void safe_probe_uart_error(UART_PortObject *port)
{
    (void)port;
    s_safe_rx_abort = 1U;
}

/* 收到 'G' 就请求启动。行结束符和空白不算命令: 串口助手常会自动追加
   CR/LF, 之前把它当"其它字节"导致合法的一次启动被立刻中止。
   重复的 'G' 视为重复请求而忽略, 只有真正的内容字节才触发中止。
   注意不能拿 rx_count 与本地影子比较来判中止: 中断里 rx_count 先自增、
   随后才回调 on_rx 入队, 主循环在两步之间看到差异就会误判成意外输入。 */
static void safe_probe_process_rx(void)
{
    if (s_safe_rx_overflow != 0U)
    {
        s_safe_rx_abort = 1U;
    }

    while (s_safe_rx_tail != s_safe_rx_head)
    {
        uint8_t tail = s_safe_rx_tail;
        uint8_t byte = s_safe_rx_data[tail];
        s_safe_rx_tail = (uint8_t)((tail + 1U) & SAFE_PROBE_RX_MASK);

        if (byte == (uint8_t)'G')
        {
            if (s_safe_probe.state == SPEED_PROBE_ARMED &&
                s_safe_command_active == 0U && s_safe_start_pending == 0U)
            {
                s_safe_start_pending = 1U;
            }
        }
        else if (byte == (uint8_t)'R')
        {
            /* 重新武装: 只允许在终态, 且必须重新等到静止反馈才会放行 */
            if (s_safe_probe.state == SPEED_PROBE_TERMINAL)
            {
                SpeedProbe_Init(&s_safe_probe, HAL_GetTick());
                s_safe_rx_abort = 0U;
                s_safe_rx_overflow = 0U;
                s_safe_start_pending = 0U;
                s_safe_command_active = 0U;
                s_safe_rearmed = 1U;
            }
        }
        else if ((byte == (uint8_t)'\r') || (byte == (uint8_t)'\n') ||
                 (byte == (uint8_t)' ')  || (byte == 0U))
        {
            /* 行结束符/空白: 忽略 */
        }
        else
        {
            s_safe_rx_abort = 1U;
        }
    }
}


static uint8_t safe_probe_sample(void *ctx, uint32_t now_ms, SpeedProbe_Sample *sample)
{
    AT8236_Object *board = (AT8236_Object *)ctx;
    uint32_t primask;
    (void)now_ms;
    if (board == NULL || sample == NULL) { return 0U; }

    primask = __get_PRIMASK();
    __disable_irq();
    sample->sequence = board->stats.total_frames;
    sample->received_ms = board->last_total_rx_ms;
    sample->valid = (uint8_t)(board->totals_valid != 0U);
    for (uint8_t i = 0U; i < SPEED_PROBE_CHANNELS; ++i)
    {
        sample->count[i] = board->encoder_total[i];
    }
    __set_PRIMASK(primask);
    return sample->valid;
}

static uint8_t safe_probe_start_requested(void *ctx)
{
    (void)ctx;
    if (s_safe_start_pending == 0U) { return 0U; }
    s_safe_start_pending = 0U;
    return 1U;
}

static uint8_t safe_probe_abort_requested(void *ctx)
{
    (void)ctx;
    return s_safe_rx_abort;
}

static uint8_t safe_probe_set_speed(void *ctx, uint8_t channel, int16_t speed_mmps)
{
    AT8236_Object *board = (AT8236_Object *)ctx;
    int16_t speed[SPEED_PROBE_CHANNELS] = { 0, 0, 0, 0 };
    uint8_t ret;
    if (board == NULL || channel != SPEED_PROBE_CHANNEL) { return 1U; }
    speed[channel] = speed_mmps;
    ret = AT8236_SetSpeedArray(board, speed);
    if (ret == 0U) { s_safe_command_active = 1U; }
    return ret;
}

static uint8_t safe_probe_coast(void *ctx)
{
    AT8236_Object *board = (AT8236_Object *)ctx;
    uint8_t ret;
    if (board == NULL) { return 1U; }
    ret = AT8236_Coast(board);
    if (ret == 0U) { s_safe_command_active = 0U; }
    return ret;
}

static const char *safe_probe_failure_name(uint8_t failure)
{
    switch (failure)
    {
        case SPEED_PROBE_FAIL_ABORT: return "abort";
        case SPEED_PROBE_FAIL_FEEDBACK: return "feedback";
        case SPEED_PROBE_FAIL_COMMAND: return "command-busy";
        case SPEED_PROBE_FAIL_OTHER_CHANNEL: return "other-channel-moved";
        case SPEED_PROBE_FAIL_WRONG_DIRECTION: return "unexpected-count-sign";
        case SPEED_PROBE_FAIL_TRAVEL_LIMIT: return "count-limit";
        default: return "unknown";
    }
}

static void Debug_Init(void)
{
    AT8236_Object *board = App_GetBoard();
    uint32_t now = HAL_GetTick();

    SpeedProbe_Init(&s_safe_probe, now);
    s_safe_rx_head = 0U;
    s_safe_rx_tail = 0U;
    s_safe_rx_overflow = 0U;
    s_safe_rx_abort = 0U;
    s_safe_rearmed = 0U;
    s_safe_start_pending = 0U;
    s_safe_command_active = 0U;
    uart1_port.on_error = safe_probe_uart_error;
    uart1_port.on_rx = safe_probe_uart_rx;

    if (board != NULL) { (void)AT8236_Coast(board); }
    if (board == NULL)
    {
        DBG("[spd-probe] FAIL: AT8236 unavailable; no motion\r\n");
        return;
    }

    DBG("[spd-probe] one $spd frame: M1=-50mm/s, M2-M4=0; max 120ms\r\n");
    DBG("[spd-probe] wait for fresh still MAll; send uppercase G (CR/LF after it is ignored)\r\n");
    DBG("[spd-probe] any other USART1 byte before/during the pulse aborts\r\n");
    DBG("[spd-probe] stop is repeated $pwm:0; submission is not board acknowledgement\r\n");
}

static void Debug_Run(uint32_t now)
{
    AT8236_Object *board = App_GetBoard();
    SpeedProbe_IO io = {
        safe_probe_sample,
        safe_probe_start_requested,
        safe_probe_abort_requested,
        safe_probe_set_speed,
        safe_probe_coast,
        board
    };
    uint8_t events;

    safe_probe_process_rx();
    if (board != NULL) { AT8236_Task(board, now); }
    SpeedProbe_Tick(&s_safe_probe, now, &io);
    events = SpeedProbe_TakeEvents(&s_safe_probe);

    if (s_safe_rearmed != 0U)
    {
        s_safe_rearmed = 0U;
        DBG("[spd-probe] re-armed; waiting for fresh still MAll again\r\n");
    }
    if ((events & SPEED_PROBE_EVENT_ARMED) != 0U)
    {
        DBG("[spd-probe] READY: send uppercase G to fire; R re-arms after a stop\r\n");
    }
    if ((events & SPEED_PROBE_EVENT_STARTED) != 0U)
    {
        DBG("[spd-probe] command submitted; automatic coast in <=120ms\r\n");
    }
    if ((events & SPEED_PROBE_EVENT_STOPPED) != 0U)
    {
        DBG("[spd-probe] $pwm:0 submitted; waiting for next fresh MAll\r\n");
    }
    if ((events & SPEED_PROBE_EVENT_RESULT) != 0U)
    {
        const char *result = "no-motion";
        if (s_safe_probe.result == SPEED_PROBE_RESULT_FORWARD) { result = "forward-count-negative"; }
        else if (s_safe_probe.result == SPEED_PROBE_RESULT_REVERSE) { result = "reverse-count-positive"; }
        DBG("[spd-probe] result=%s raw-M1-delta=%ld\r\n",
            result, (long)s_safe_probe.result_delta);
    }
    if ((events & SPEED_PROBE_EVENT_FAILED) != 0U)
    {
        DBG("[spd-probe] stopped: %s; coast continues, cut motor power if motion persists\r\n",
            safe_probe_failure_name(s_safe_probe.failure));
        if (s_safe_probe.command_started == 0U)
        {
            DBG("[spd-probe] no speed command was sent\r\n");
        }
        if (board != NULL)
        {
            uint32_t total_age_ms = 9999U;
            if (board->totals_valid != 0U)
            {
                /* 帧时间可能比本拍 now 大 1ms(中断后取 tick), 有符号差才不会回绕 */
                int32_t age_diff = (int32_t)(now - board->last_total_rx_ms);
                total_age_ms = (age_diff > 0) ? (uint32_t)age_diff : 0U;
            }
            DBG("[spd-probe] link rx=%lu MAll=%lu MSpd=%lu ack=%lu tx=%lu busy=%lu parse=%lu\r\n",
                (unsigned long)board->stats.rx_frames,
                (unsigned long)board->stats.total_frames,
                (unsigned long)board->stats.speed_frames,
                (unsigned long)board->stats.ack_frames,
                (unsigned long)board->stats.tx_ok,
                (unsigned long)board->stats.tx_busy,
                (unsigned long)board->stats.parse_errors);
            DBG("[spd-probe] USART2 rx=%lu rxerr=%lu tx=%lu txerr=%lu halerr=%lu age=%lu ms\r\n",
                (unsigned long)board->uart.stats.rx_count,
                (unsigned long)board->uart.stats.rx_error,
                (unsigned long)board->uart.stats.tx_count,
                (unsigned long)board->uart.stats.tx_error,
                (unsigned long)board->uart.stats.err_count,
                (unsigned long)total_age_ms);
        }
    }
}

#elif (single_motor_debug == 1)

#if   (motor1_test == 1)
#define DBG_CH          0U      /* M1 */
#elif (motor2_test == 1)
#define DBG_CH          1U      /* M2 */
#elif (motor3_test == 1)
#define DBG_CH          2U      /* M3 */
#elif (motor4_test == 1)
#define DBG_CH          3U      /* M4 */
#endif

#define DBG_MOTOR_NO    (DBG_CH + 1U)

/* 两种驱动方式同一套相位/时间轴, 只换下发函数与命令量纲 */
#if (single_motor_loop == 1)
#define DBG_CMD_HI      1500    /* 开环 PWM ‰, 约 42% 占空比 */
#define DBG_CMD_UNIT    "pwm"
#else
#define DBG_CMD_HI      200     /* 闭环速度 mm/s */
#define DBG_CMD_UNIT    "mm/s"
#endif

/* 只跑这么久就停, 停后滑行(coast)松开轮子, 方便手转核对编码器 */
#ifndef DBG_RUN_MS
#define DBG_RUN_MS      3000U
#endif

static uint32_t s_phase_ms;
static uint32_t s_tx_ms;
static uint32_t s_diag_ms;
static uint8_t  s_phase;
static int16_t  s_cmd;
static int32_t  s_enc_last;
static uint8_t  s_enc_seeded;
static int32_t  s_enc_all_last[AT8236_MOTOR_NUM];
static uint8_t  s_diag_seeded;

/**
  * @brief  通道 -> 本车物理轮位(从底盘映射反查, 换接线后自动跟着变)
  */
static const char *Debug_ChannelPos(void)
{
    static const char *const names[CHASSIS_MOTOR_NUM] = { "LF", "LR", "RF", "RR" };
    const Chassis_Object *ch = App_GetChassis();

    if (ch != NULL)
    {
        for (uint8_t i = 0U; i < CHASSIS_MOTOR_NUM; i++)
        {
            if (ch->cfg.wheel_map[i] == DBG_CH)
            {
                return names[i];
            }
        }
    }
    return "?";
}

/**
  * @brief  由编码器增量推算轮速(mm/s), 与驱动板 $MSPD 互为校验
  * @note   全部用整数打印, 这里只做一次浮点换算, 不依赖 printf 浮点
  */
static float Debug_EncSpeedMmps(int32_t denc, uint32_t dt_ms)
{
    const Chassis_Object *ch = App_GetChassis();
    float counts_per_rev = 4532.0f;   /* 11 线 x4 x103, 与 app_config.h 一致 */
    float wheel_mm       = 80.0f;

    if (ch != NULL)
    {
        counts_per_rev = (float)ch->cfg.counts_per_rev;
        wheel_mm       = ch->cfg.wheel_diameter_mm;
    }
    if ((dt_ms == 0U) || (counts_per_rev <= 0.0f))
    {
        return 0.0f;
    }

    /* mm/s = 计数 x (pi*D / CPR) x (1000 / 毫秒数) */
    return ((float)denc * (3.14159265f * wheel_mm / counts_per_rev)) *
           (1000.0f / (float)dt_ms);
}

/**
  * @brief  只给目标通道下指令, 其余三路为 0
  * @note   闭环用 $spd(0=PID 锁轮), 开环用 $pwm(0=滑行)
  */
static void Debug_Send(int16_t cmd)
{
    AT8236_Object *board = App_GetBoard();
    int16_t arr[AT8236_MOTOR_NUM] = { 0, 0, 0, 0 };

    if (board == NULL)
    {
        return;
    }

    arr[DBG_CH] = cmd;
#if (single_motor_loop == 1)
    (void)AT8236_SetPwmArray(board, arr);
#else
    (void)AT8236_SetSpeedArray(board, arr);
#endif
}

static void Debug_Init(void)
{
    if (App_GetBoard() == NULL)
    {
        return;
    }

    /* 其余三路指令为 0, 只让目标通道动 */
    s_phase      = 0U;
    s_cmd        = (int16_t)DBG_CMD_HI;
    s_phase_ms   = HAL_GetTick();
    s_tx_ms      = s_phase_ms;
    s_diag_ms    = s_phase_ms;
    s_enc_seeded = 0U;
    s_diag_seeded = 0U;
    Debug_Send(s_cmd);

    DBG("[m%u] [PASS] 单电机 M%u (%s) %s: %d 只跑 %lu ms, 然后滑行停住(请架空!)\r\n",
        (unsigned)DBG_MOTOR_NO, (unsigned)DBG_MOTOR_NO, Debug_ChannelPos(),
        (single_motor_loop == 1) ? "开环PWM" : "闭环速度",
        (int)DBG_CMD_HI, (unsigned long)DBG_RUN_MS);
}

static void Debug_Run(uint32_t now)
{
    AT8236_Object *board = App_GetBoard();

    if (board == NULL)
    {
        DBG("[m%u] [FAIL] 驱动板未就绪\r\n", (unsigned)DBG_MOTOR_NO);
        return;
    }

    /* 指令看门狗(默认关闭), 顺手维持在线判断 */
    AT8236_Task(board, now);

    /* 只跑 DBG_RUN_MS, 然后滑行松开轮子并永久停住, 方便手转验证编码器 */
    if ((s_phase == 0U) && ((now - s_phase_ms) >= DBG_RUN_MS))
    {
        s_phase    = 1U;
        s_cmd      = 0;
        s_phase_ms = now;
        (void)AT8236_Coast(board);   /* $pwm:0, 断开输出, 轮子可自由手转 */
        DBG("[m%u] 已停止(coast): 现在手转 %s 轮, 看 enc/2s 里 M%u 的计数\r\n",
            (unsigned)DBG_MOTOR_NO, Debug_ChannelPos(), (unsigned)DBG_MOTOR_NO);
    }

    /* 保持型指令仍每 200ms 重发一次(只在运行段), 防止单帧被 UART 忙丢掉 */
    if ((s_phase == 0U) && ((now - s_tx_ms) >= 200U))
    {
        s_tx_ms = now;
        Debug_Send(s_cmd);
    }

    if ((now - s_last_print_ms) >= 500U)
    {
        int32_t enc  = AT8236_GetEncoderTotal(board, DBG_CH);
        int32_t denc;
        uint32_t dt_ms = now - s_last_print_ms;

        if (s_enc_seeded == 0U)
        {
            /* 第一帧只建立基准, 不打印假的增量 */
            s_last_print_ms = now;
            s_enc_seeded    = 1U;
            s_enc_last      = enc;
            return;
        }

        denc       = enc - s_enc_last;
        s_enc_last = enc;
        s_last_print_ms = now;

        /* 设定速度 vs 驱动板回报速度 vs 编码器实测速度, 三者对照 */
        {
            /* 打印成 "整数.两位", 避免依赖浮点 printf */
            float enc_spd = Debug_EncSpeedMmps(denc, dt_ms);
            float board_spd = AT8236_GetSpeedMmps(board, DBG_CH);
            long enc_i = (long)enc_spd;
            long enc_f = (long)((enc_spd - (float)enc_i) * 100.0f);
            long brd_i = (long)board_spd;
            long brd_f = (long)((board_spd - (float)brd_i) * 100.0f);

            if (enc_f < 0) { enc_f = -enc_f; }
            if (brd_f < 0) { brd_f = -brd_f; }

#if (single_motor_loop == 1)
            DBG("[m%u] set=%ld pwm | board=%ld.%02ld | enc=%ld.%02ld mm/s "
                "(denc=%ld/%lums)\r\n",
                (unsigned)DBG_MOTOR_NO, (long)s_cmd, brd_i, brd_f,
                enc_i, enc_f, (long)denc, (unsigned long)dt_ms);
#else
            DBG("[m%u] set=%ld mm/s | board=%ld.%02ld | enc=%ld.%02ld mm/s "
                "(denc=%ld/%lums)\r\n",
                (unsigned)DBG_MOTOR_NO, (long)s_cmd, brd_i, brd_f,
                enc_i, enc_f, (long)denc, (unsigned long)dt_ms);
#endif
        }
    }

    /* ---- 每 2s 打一行链路诊断: 区分"电机不动"和"反馈收不到" ----
       rx=收到完整帧数  spd=$MSPD帧数  all=$MAll帧数  ack=配置回显帧数
       tx_ok=成功发出的指令数  tx_busy=DMA忙丢掉的指令数
       若 rx 一直不涨 -> 驱动板没回话(串口/供电/波特率), 跟电机无关
       若 rx 涨但 spd 不涨 -> 没开速度上报($upload) */
    if ((now - s_diag_ms) >= 2000U)
    {
        int32_t enc_all[AT8236_MOTOR_NUM];
        long d[AT8236_MOTOR_NUM];
        float batt = AT8236_GetBatteryVoltage(board);
        long batt_i = (long)batt;
        long batt_f = (long)((batt - (float)batt_i) * 10.0f);
        uint8_t i;

        s_diag_ms = now;

        if (batt_f < 0) { batt_f = -batt_f; }

        for (i = 0U; i < AT8236_MOTOR_NUM; i++)
        {
            enc_all[i] = AT8236_GetEncoderTotal(board, i);
            d[i] = s_diag_seeded ? (long)(enc_all[i] - s_enc_all_last[i]) : 0L;
            s_enc_all_last[i] = enc_all[i];
        }
        s_diag_seeded = 1U;

        DBG("[m%u] link: online=%u rx=%lu spd=%lu all=%lu ack=%lu "
            "tx_ok=%lu tx_busy=%lu batt=%ld.%ldV\r\n",
            (unsigned)DBG_MOTOR_NO,
            (unsigned)AT8236_IsOnline(board, now, 1000U),
            (unsigned long)board->stats.rx_frames,
            (unsigned long)board->stats.speed_frames,
            (unsigned long)board->stats.total_frames,
            (unsigned long)board->stats.ack_frames,
            (unsigned long)board->stats.tx_ok,
            (unsigned long)board->stats.tx_busy,
            batt_i, batt_f);

        DBG("[m%u] enc/2s: M1=%ld M2=%ld M3=%ld M4=%ld\r\n",
            (unsigned)DBG_MOTOR_NO, d[0], d[1], d[2], d[3]);

        /* 探针: 主动问一次电压。收到 $Battery 就说明 RX 链路是通的。
           同时打印 UART 驱动自己的计数, 判断是"没字节进来"还是
           "字节进来了但组帧失败"。 */
        (void)AT8236_QueryBattery(board);

        DBG("[m%u] uart: rx_ev=%lu rx_err=%lu tx_err=%lu err=%lu "
            "gState=%u RxState=%u\r\n",
            (unsigned)DBG_MOTOR_NO,
            (unsigned long)board->uart.stats.rx_count,
            (unsigned long)board->uart.stats.rx_error,
            (unsigned long)board->uart.stats.tx_error,
            (unsigned long)board->uart.stats.err_count,
            (unsigned)board->uart.huart->gState,
            (unsigned)board->uart.huart->RxState);
    }
}

/*==============================================================================
 * 第 5 层: servo_debug —— 铲斗 135° 调零并保持(舵机会动!)
 *   一次性输出 BUCKET_ANG_ZERO(135°, 1500us), 之后不再动作;
 *   用于安装摇臂/确认舵机行程中点。
 *============================================================================*/
#elif (servo_debug == 1)

#define DEBUG_BUCKET_ZERO_ANG   ((uint16_t)BUCKET_ANG_ZERO)  /* 调零角度, 见 app_config.h */

static uint8_t s_zero_reported;

static void Debug_Init(void)
{
    uint8_t ret;

    Bucket_Arm();                 /* 台架调试允许输出 */
    s_zero_reported = 0U;

    /* 一次性输出调零角度, 之后保持不动(Debug_Run 不再重复下发) */
    ret = Bucket_SetAngle((uint16_t)DEBUG_BUCKET_ZERO_ANG);
    if (ret == 0U)
    {
        DBG("[servo] [ZERO] -> %u deg (%lu us), 保持不动\r\n",
            (unsigned)DEBUG_BUCKET_ZERO_ANG,
            (unsigned long)(500U + 2000UL * DEBUG_BUCKET_ZERO_ANG / 270U));
    }
    else
    {
        DBG("[servo] [FAIL] SetAngle ret=%u\r\n", (unsigned)ret);
    }
}

static void Debug_Run(uint32_t now)
{
    (void)now;

    if ((s_zero_reported == 0U) && Bucket_IsDone())
    {
        s_zero_reported = 1U;
        DBG("[servo] [PASS] 到位 angle=%u deg\r\n", (unsigned)Bucket_GetAngle());
    }
}

/*==============================================================================
 * 第 6 层: lift_debug —— 回零 + 高度闭环(丝杆会动!)
 *============================================================================*/
#elif (lift_debug == 1)

/* 本层动作: 回零后先上升到 30 mm(3 cm), 再下降 3 mm 到 27 mm。
   下降段用于观察丝杆反向间隙与重复定位误差。 */
#define LIFT_DBG_UP_MM      30.0f
#define LIFT_DBG_BACK_MM     3.0f
#define LIFT_DBG_DOWN_MM    (LIFT_DBG_UP_MM - LIFT_DBG_BACK_MM)

typedef enum { LD_HOME, LD_UP, LD_DOWN, LD_IDLE } LiftDbgStep_e;

static LiftDbgStep_e s_lstep;
static uint32_t      s_lstep_ms;
static float         s_err_max;
static uint8_t       s_home_started;

static void Debug_Init(void)
{
    DC_Motor_Enable(DC_MOTOR_LIFT, true);
    s_lstep        = LD_HOME;
    s_lstep_ms     = HAL_GetTick();
    s_err_max      = 0.0f;
    s_home_started = 0U;
    DBG("[lift] [PASS] 开始回零(低速下行找下限), 之后 0 -> %ldmm -> %ldmm\r\n",
        MM_INT(LIFT_DBG_UP_MM), MM_INT(LIFT_DBG_DOWN_MM));
}

static void Debug_Run(uint32_t now)
{
    float h, err;

    switch (s_lstep)
    {
        case LD_HOME:
            if (s_home_started == 0U)
            {
                s_home_started = 1U;
#if (LIFT_ZERO_AT_POWERUP == 1)
                /* P1-3: 上电即零点, 不做堵转回零; 直接进入高度闭环验证 */
                DBG("[lift] [PASS] LIFT_ZERO_AT_POWERUP=1, 上电位置即零点\r\n");
                s_lstep = LD_UP;
                (void)Lift_SetHeight(LIFT_DBG_UP_MM);
                return;
#else
                if (Lift_StartHoming() != 0U)
                {
                    DBG("[lift] [FAIL] 回零无法启动\r\n");
                    s_lstep = LD_IDLE;
                    return;
                }
#endif
            }
            if (Lift_GetHomingState() == LIFT_HOMING_DONE)
            {
                DBG("[lift] [PASS] 回零完成, 零点已建立\r\n");
                s_lstep = LD_UP;
                (void)Lift_SetHeight(LIFT_DBG_UP_MM);
            }
            else if (Lift_GetHomingState() == LIFT_HOMING_FAILED)
            {
                DBG("[lift] [FAIL] 回零失败 fault=0x%02X\r\n", Lift_GetFault());
                s_lstep = LD_IDLE;
            }
            break;

        case LD_UP:
            if (Lift_HasReached(LIFT_DBG_UP_MM, LIFT_ARRIVE_TOL_MM))
            {
                h   = Lift_GetHeight();
                err = h - LIFT_DBG_UP_MM;
                if (err < 0.0f) { err = -err; }
                if (err > s_err_max) { s_err_max = err; }

                DBG("[lift] [PASS] 上升 %ld mm 到位 h=%ld.%.2ld err=%ld.%.2ld\r\n",
                    MM_INT(LIFT_DBG_UP_MM), MM_INT(h), MM_FRAC(h),
                    MM_INT(err), MM_FRAC(err));

                (void)Lift_SetHeight(LIFT_DBG_DOWN_MM);
                s_lstep    = LD_DOWN;
                s_lstep_ms = now;
            }
            break;

        case LD_DOWN:
            if (Lift_HasReached(LIFT_DBG_DOWN_MM, LIFT_ARRIVE_TOL_MM))
            {
                h   = Lift_GetHeight();
                err = h - LIFT_DBG_DOWN_MM;
                if (err < 0.0f) { err = -err; }
                if (err > s_err_max) { s_err_max = err; }

                DBG("[lift] [PASS] 下降 %ld mm 到位 h=%ld.%.2ld err=%ld.%.2ld"
                    " | 最大到位误差=%ld.%.2ld mm\r\n",
                    MM_INT(LIFT_DBG_BACK_MM), MM_INT(h), MM_FRAC(h),
                    MM_INT(err), MM_FRAC(err),
                    MM_INT(s_err_max), MM_FRAC(s_err_max));
                s_lstep = LD_IDLE;
            }
            break;

        case LD_IDLE:
        default:
            if ((now - s_last_print_ms) >= 1000U)
            {
                s_last_print_ms = now;
                h = Lift_GetHeight();
                DBG("[lift] idle h=%ld.%.2ld state=%d fault=0x%02X\r\n",
                    MM_INT(h), MM_FRAC(h),
                    (int)Elevating_GetState(Lift_GetObject()), Lift_GetFault());
            }
            break;
    }
}

/*==============================================================================
 * 第 6b 层: lift_probe_debug —— 升降机构交互诊断(丝杆会动!)
 *
 *   目的: 不依赖 AT8236/蓝牙, 只验证 TIM2 编码器 + TIM1 PWM + PB0/PB1 H 桥。
 *   串口: USART1 115200 ASCII, 每条命令以 CR/LF 结束。
 *
 *     S / ?        状态(高度/目标/速度/计数/占空比/状态/故障)
 *     O <‰> [ms]   开环占空比脉冲, 默认 +100‰(10%) 800ms, 上限 ±300‰ / 2000ms
 *     U [mm/s]     速度向上, 默认 3mm/s, 上限 10mm/s, 持续 2000ms
 *     D [mm/s]     速度向下, 默认 3mm/s, 上限 10mm/s, 持续 2000ms
 *     P <mm>       绝对位置, 0..253mm, 最长 15000ms
 *     X            立即停车
 *     Z            当前位置设为零点
 *     H            帮助
 *
 *   上电不自动动作。运动期间收到任何串口字节 = 立即停车并丢弃该行。
 *   开环 O 用来区分"电机/H 桥没出力"和"编码器没脉冲"; 闭环 U/D/P 用来验证方向。
 *============================================================================*/
#elif (lift_probe_debug == 1)

#define LP_LINE_MAX        24U
#define LP_DUTY_MAX        300       /* ±30% */
#define LP_PULSE_MS_MAX    2000U
#define LP_SPEED_MAX_MMPS  10.0f
#define LP_VEL_MS          2000U
#define LP_POS_MS          15000U
#define LP_NO_PULSE_MS     600U
#define LP_STATUS_MS       500U

typedef enum { LP_IDLE = 0, LP_OPEN, LP_VEL, LP_POS } LpMode_e;

static struct
{
    volatile char    line[LP_LINE_MAX];
    volatile uint8_t len;
    volatile uint8_t ready;
    volatile uint8_t stop_req;
    char             cmd[LP_LINE_MAX];
} s_lp;

static volatile LpMode_e s_lp_mode;
static uint32_t s_lp_deadline_ms;
static uint32_t s_lp_status_ms;
static uint32_t s_lp_change_ms;
static int32_t  s_lp_count0;
static int32_t  s_lp_last_count;

static char lp_upper(char c)
{
    return ((c >= 'a') && (c <= 'z')) ? (char)(c - 'a' + 'A') : c;
}

static const char *lp_skip(const char *s)
{
    while ((*s == ' ') || (*s == '\t')) { s++; }
    return s;
}

static uint8_t lp_take_int(const char **ps, int32_t *out)
{
    const char *s = lp_skip(*ps);
    int32_t v = 0;
    int8_t sign = 1;
    uint8_t any = 0U;

    if ((*s == '-') || (*s == '+'))
    {
        if (*s == '-') { sign = -1; }
        s++;
    }
    while ((*s >= '0') && (*s <= '9'))
    {
        if (v < 1000000) { v = (v * 10) + (int32_t)(*s - '0'); }
        s++;
        any = 1U;
    }
    if (any == 0U) { return 0U; }
    *out = v * (int32_t)sign;
    *ps = s;
    return 1U;
}

static void lp_status(void)
{
    Elevating_Object *lift = Lift_GetObject();
    float h = Lift_GetHeight();
    float t = Lift_GetTarget();
    float v = Lift_GetSpeedMmS();

    DBG("[lprobe] h=%ld.%.2ld tgt=%ld.%.2ld v=%ld.%.2ld cnt=%ld duty=%d st=%d flt=0x%02X hom=%d\r\n",
        MM_INT(h), MM_FRAC(h), MM_INT(t), MM_FRAC(t), MM_INT(v), MM_FRAC(v),
        (long)Lift_GetCount(), (int)Lift_GetDuty(),
        (int)Elevating_GetState(lift), Lift_GetFault(),
        (int)Lift_GetHomingState());
}

static void lp_help(void)
{
    DBG("[lprobe] S status | O <permille> [ms] open-loop | U/D [mm/s] | P <mm> | X stop | Z zero\r\n");
}

static void lp_stop(const char *why)
{
    Elevating_Stop(Lift_GetObject());
    s_lp_mode = LP_IDLE;
    DBG("[lprobe] STOP(%s) cnt=%ld h=%ld.%.2ld duty=%d\r\n",
        why, (long)Lift_GetCount(),
        MM_INT(Lift_GetHeight()), MM_FRAC(Lift_GetHeight()),
        (int)Lift_GetDuty());
}

static void lp_track(uint32_t now)
{
    s_lp_last_count = Lift_GetCount();
    s_lp_count0     = s_lp_last_count;
    s_lp_change_ms  = now;
    s_lp_status_ms  = now;
}

static void lp_begin_open(int32_t permille, uint32_t ms, uint32_t now)
{
    Elevating_Object *lift = Lift_GetObject();

    Elevating_Stop(lift);                         /* 退出闭环/速度模式 */
    EncoderMotor_SetDuty(&lift->motor, (int16_t)permille);
    s_lp_mode        = LP_OPEN;
    s_lp_deadline_ms = now + ms;
    lp_track(now);
    DBG("[lprobe] OPEN duty=%d permille for %lums\r\n",
        (int)permille, (unsigned long)ms);
}

static void lp_begin_vel(float mm_s, uint32_t now)
{
    uint8_t rc = Lift_SetSpeedMmS(mm_s);

    if (rc != 0U)
    {
        DBG("[lprobe] [FAIL] SetSpeedMmS(%ld.%.2ld) rc=%u\r\n",
            MM_INT(mm_s), MM_FRAC(mm_s), (unsigned)rc);
        return;
    }
    s_lp_mode        = LP_VEL;
    s_lp_deadline_ms = now + LP_VEL_MS;
    lp_track(now);
    DBG("[lprobe] VEL %ld.%.2ld mm/s for %lums\r\n",
        MM_INT(mm_s), MM_FRAC(mm_s), (unsigned long)LP_VEL_MS);
}

static void lp_begin_pos(float mm, uint32_t now)
{
    uint8_t rc = Lift_SetHeight(mm);

    if (rc != 0U)
    {
        DBG("[lprobe] [FAIL] SetHeight(%ld.%.2ld) rc=%u\r\n",
            MM_INT(mm), MM_FRAC(mm), (unsigned)rc);
        return;
    }
    s_lp_mode        = LP_POS;
    s_lp_deadline_ms = now + LP_POS_MS;
    lp_track(now);
    DBG("[lprobe] POS target=%ld.%.2ld mm (max %lums)\r\n",
        MM_INT(mm), MM_FRAC(mm), (unsigned long)LP_POS_MS);
}

static void lp_uart_rx(UART_PortObject *port, uint8_t *data, uint16_t size)
{
    uint16_t i;

    (void)port;
    for (i = 0U; i < size; i++)
    {
        char c = (char)data[i];

        /* 运动期间任何字节都只当停车请求, 不解析命令. */
        if (s_lp_mode != LP_IDLE)
        {
            s_lp.stop_req = 1U;
            s_lp.len = 0U;
            continue;
        }

        if ((c == '\r') || (c == '\n'))
        {
            if ((s_lp.len != 0U) && (s_lp.ready == 0U))
            {
                uint8_t n = s_lp.len;
                uint8_t k;

                if (n >= LP_LINE_MAX) { n = (uint8_t)(LP_LINE_MAX - 1U); }
                for (k = 0U; k < n; k++) { s_lp.cmd[k] = s_lp.line[k]; }
                s_lp.cmd[n] = '\0';
                s_lp.ready = 1U;
            }
            s_lp.len = 0U;
        }
        else if (s_lp.len < (uint8_t)(LP_LINE_MAX - 1U))
        {
            s_lp.line[s_lp.len] = c;
            s_lp.len++;
        }
    }
}

static void Debug_Init(void)
{
    s_lp.len = 0U;
    s_lp.ready = 0U;
    s_lp.stop_req = 0U;
    s_lp.cmd[0] = '\0';
    s_lp_mode = LP_IDLE;
    s_lp_status_ms = HAL_GetTick();

    /* 使能升降组: 同时打开 DC_Motor 的升降堵转统计. 不产生任何动作. */
    DC_Motor_Enable(DC_MOTOR_LIFT, true);
    Elevating_Stop(Lift_GetObject());
    uart1_port.on_rx = lp_uart_rx;

    DBG("[lprobe] USART1 115200 ready; H=help; no auto motion\r\n");
    lp_status();
}

static void Debug_Run(uint32_t now)
{
    Elevating_Object *lift = Lift_GetObject();

    if (s_lp.stop_req != 0U)
    {
        s_lp.stop_req = 0U;
        if (s_lp_mode != LP_IDLE) { lp_stop("serial"); }
    }

    if (s_lp.ready != 0U)
    {
        const char *p;
        char op;

        s_lp.ready = 0U;
        p = lp_skip(s_lp.cmd);
        op = (char)lp_upper(*p);
        if (*p != '\0') { p++; }

        switch (op)
        {
        case 'S':
        case '?':
            lp_status();
            break;

        case 'H':
            lp_help();
            break;

        case 'X':
            if (s_lp_mode != LP_IDLE) { lp_stop("cmd"); }
            else { DBG("[lprobe] already idle\r\n"); }
            break;

        case 'Z':
            lp_stop("zero");
            Lift_SetZero();
            DBG("[lprobe] zero set, cnt=%ld\r\n", (long)Lift_GetCount());
            break;

        case 'O':
        {
            int32_t duty = 100;
            int32_t ms = 800;

            (void)lp_take_int(&p, &duty);
            if (lp_take_int(&p, &ms) == 0U) { ms = 800; }
            if (duty > LP_DUTY_MAX) { duty = LP_DUTY_MAX; }
            if (duty < -LP_DUTY_MAX) { duty = -LP_DUTY_MAX; }
            if (ms < 100) { ms = 100; }
            if (ms > (int32_t)LP_PULSE_MS_MAX) { ms = (int32_t)LP_PULSE_MS_MAX; }
            lp_begin_open(duty, (uint32_t)ms, now);
            break;
        }

        case 'U':
        case 'D':
        {
            int32_t spd = 3;
            float mm_s;

            (void)lp_take_int(&p, &spd);
            if (spd < 1) { spd = 1; }
            if (spd > (int32_t)LP_SPEED_MAX_MMPS) { spd = (int32_t)LP_SPEED_MAX_MMPS; }
            mm_s = (float)spd;
            if (op == 'D') { mm_s = -mm_s; }
            lp_begin_vel(mm_s, now);
            break;
        }

        case 'P':
        {
            int32_t mm = 0;

            if (lp_take_int(&p, &mm) == 0U)
            {
                DBG("[lprobe] [FAIL] P needs target mm\r\n");
                break;
            }
            if (mm < 0) { mm = 0; }
            if (mm > (int32_t)LIFT_TRAVEL_MAX_MM) { mm = (int32_t)LIFT_TRAVEL_MAX_MM; }
            lp_begin_pos((float)mm, now);
            break;
        }

        default:
            if (op != '\0') { DBG("[lprobe] [FAIL] unknown '%c'\r\n", op); }
            lp_help();
            break;
        }
    }

    if (s_lp_mode != LP_IDLE)
    {
        int32_t cnt = Lift_GetCount();
        uint8_t fault = Lift_GetFault();
        Elevating_State_e st = Elevating_GetState(lift);

        if (cnt != s_lp_last_count)
        {
            s_lp_last_count = cnt;
            s_lp_change_ms = now;
        }

        if ((fault & (uint8_t)(LIFT_FAULT_TIMEOUT | LIFT_FAULT_RANGE | LIFT_FAULT_MOTOR)) != 0U)
        {
            DBG("[lprobe] [FAIL] lift fault=0x%02X\r\n", fault);
            lp_stop("fault");
        }
        else if (st == ELEVATING_STATE_ERROR)
        {
            DBG("[lprobe] [FAIL] elevator state=ERROR\r\n");
            lp_stop("state");
        }
        else if ((s_lp_mode == LP_POS) && Elevating_IsArrived(lift))
        {
            DBG("[lprobe] [PASS] arrived h=%ld.%.2ld cnt=%ld\r\n",
                MM_INT(Lift_GetHeight()), MM_FRAC(Lift_GetHeight()),
                (long)cnt);
            lp_stop("arrived");
        }
        else if ((uint32_t)(now - s_lp_change_ms) >= LP_NO_PULSE_MS)
        {
            DBG("[lprobe] [FAIL] no encoder pulse for %lums (cnt=%ld duty=%d st=%d)\r\n",
                (unsigned long)LP_NO_PULSE_MS, (long)cnt,
                (int)Lift_GetDuty(), (int)st);
            lp_stop("no-pulse");
        }
        else if ((int32_t)(now - s_lp_deadline_ms) >= 0)
        {
            DBG("[lprobe] [PASS] done: dcount=%ld h=%ld.%.2ld v=%ld.%.2ld duty=%d st=%d\r\n",
                (long)(cnt - s_lp_count0),
                MM_INT(Lift_GetHeight()), MM_FRAC(Lift_GetHeight()),
                MM_INT(Lift_GetSpeedMmS()), MM_FRAC(Lift_GetSpeedMmS()),
                (int)Lift_GetDuty(), (int)st);
            lp_stop("timeout");
        }
        else if ((uint32_t)(now - s_lp_status_ms) >= LP_STATUS_MS)
        {
            s_lp_status_ms = now;
            lp_status();
        }
    }
    else if ((uint32_t)(now - s_lp_status_ms) >= 1000U)
    {
        s_lp_status_ms = now;
        lp_status();
    }
}

/*==============================================================================
 * 第 7 层: chassis_debug —— 直行/转角标定(车会跑!)
 *============================================================================*/
#elif (chassis_20cm_debug == 1)

typedef struct {
    AT8236_Object *board;
    Chassis_Object *chassis;
    float start_x_mm;
    float start_y_mm;
    float start_yaw_deg;
} Debug20_Context;

static Debug20 s_d20;
static Debug20_State s_d20_logged;
static Debug20_Context s_d20_context;

static uint8_t d20_key_is_configured(void)
{
#if (APP_START_KEY_FALLBACK == 1)
    return 0U; /* A serial fallback is not a physical switch. */
#else
    uint32_t mode;
    if ((RCC->APB2ENR & RCC_APB2ENR_IOPBEN) == 0U) { return 0U; }
    mode = (GPIOB->CRH >> 16) & 0x0FU;
    /* STM32F1 input pull-up/down is MODE=00,CNF=10; ODR=1 selects pull-up. */
    return (uint8_t)((mode == 0x08U && (GPIOB->ODR & START_KEY_PIN) != 0U) ? 1U : 0U);
#endif
}

static uint8_t d20_feedback(void *ctx, uint32_t now)
{
    Debug20_Context *c = (Debug20_Context *)ctx;
    return (uint8_t)(c != NULL && c->board != NULL &&
                     AT8236_HasFreshTotals(c->board, now, 300U));
}

static void d20_feedback_counters(void *ctx, int32_t counters[D20_ENCODER_COUNT])
{
    Debug20_Context *c = (Debug20_Context *)ctx;
    uint32_t primask;
    if (c == NULL || c->board == NULL || counters == NULL) { return; }
    primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0U; i < D20_ENCODER_COUNT; ++i) {
        counters[i] = c->board->encoder_total[i];
    }
    __set_PRIMASK(primask);
}

static uint8_t d20_estop(void *ctx)
{
    (void)ctx;
    return (uint8_t)(DC_Motor_IsEmergencyStopped() ||
        HAL_GPIO_ReadPin(START_KEY_PORT, START_KEY_PIN) == START_KEY_ACTIVE_STATE);
}

static uint8_t d20_motion(void *ctx)
{
    ChassisMotionState_e state;
    (void)ctx;
    state = ChassisMotion_GetState();
    if (state == CMOTION_RUN) { return 0U; }   /* Debug20 contract: 0=RUN */
    if (state == CMOTION_DONE) { return 2U; }  /* Debug20 contract: 2=DONE */
    return 1U;                                 /* IDLE/TIMEOUT/FAULT are failures here */
}

static int32_t d20_distance(void *ctx)
{
    Debug20_Context *c = (Debug20_Context *)ctx;
    float x, y, yaw;
    float rad;
    if (c == NULL || c->chassis == NULL) { return 0; }
    ChassisMotion_GetPose(&x, &y, &yaw);
    rad = c->start_yaw_deg * 0.017453292519943295f;
    return (int32_t)(((x - c->start_x_mm) * cosf(rad)) +
                     ((y - c->start_y_mm) * sinf(rad)));
}

static uint8_t d20_start(void *ctx, float mm, float speed, uint32_t timeout)
{
    Debug20_Context *c = (Debug20_Context *)ctx;
    if (c == NULL || DC_Motor_IsEmergencyStopped() ||
        HAL_GPIO_ReadPin(START_KEY_PORT, START_KEY_PIN) == START_KEY_ACTIVE_STATE) { return 0U; }
    ChassisMotion_GetPose(&c->start_x_mm, &c->start_y_mm, &c->start_yaw_deg);
    DC_Motor_Enable(DC_MOTOR_FL, true);
    return (uint8_t)(ChassisMotion_MoveStraight(mm, speed, timeout) == 0U);
}

static void d20_hold(void *ctx)
{
    Debug20_Context *c = (Debug20_Context *)ctx;
    if (c != NULL && c->chassis != NULL) {
        /* Queue HOLD first, then disable. Both paths preserve the pending stop
         * and keep Chassis_Task retrying it; a failed test cannot leave motion enabled. */
        ChassisMotion_Hold();
        (void)Chassis_Hold(c->chassis);
        DC_Motor_Enable(DC_MOTOR_FL, false);
    }
}

static void Debug_Init(void)
{
    Debug20_Init(&s_d20, HAL_GetTick());
    s_d20_logged=(Debug20_State)255;
    DBG("[20cm] revision=D20-stop-v2 build=%s %s\r\n", __DATE__, __TIME__);
    s_d20_context.board = App_GetBoard();
    s_d20_context.chassis = (Chassis_Object *)App_GetChassis();
    if (s_d20_context.chassis == NULL || s_d20_context.board == NULL) {
        d20_hold(&s_d20_context);
        s_d20.state = D20_ABORTED;
        s_d20.failure = D20_FAIL_START;
        DBG("[20cm] [FAIL] chassis/AT8236 init failed; HOLD\r\n");
        return;
    }
    d20_hold(&s_d20_context);
    /* MCU software timeout only: AT8236_Task must keep running to send a stop.
     * This does not configure a watchdog in the board; 50ms speed refreshes feed it. */
    s_d20_context.board->cfg.command_timeout_ms = 300U;
    if (!d20_key_is_configured()) {
        s_d20.state = D20_ABORTED;
        s_d20.failure = D20_FAIL_HARDWARE_KEY_NOT_CONFIGURED;
        DBG("[20cm] [FAIL] PB12 pull-up input not configured; HOLD; no motion\r\n");
        return;
    }
    DBG("[20cm] HOLD; await fresh MAll feedback (<=300ms), max 5s; USART1 ASCII 115200\r\n");
}

static const char *d20_fail_name(Debug20_Failure f)
{
    switch (f) {
        case D20_FAIL_FEEDBACK_TIMEOUT: return "feedback-wait-timeout";
        case D20_FAIL_FEEDBACK_STALE: return "feedback-stale";
        case D20_FAIL_NO_PROGRESS: return "encoder-or-forward-no-progress-800ms";
        case D20_FAIL_MOTION_TIMEOUT: return "motion-timeout-or-fault";
        case D20_FAIL_ESTOP: return "estop";
        case D20_FAIL_START: return "motion-start-failed";
        case D20_FAIL_HARDWARE_KEY_NOT_CONFIGURED: return "PB12-not-configured";
        default: return "unknown";
    }
}

static void Debug_Run(uint32_t now)
{
    static uint32_t s_diag_ms;
    Debug20_IO io = { d20_feedback, d20_feedback_counters, d20_estop, d20_motion,
                      d20_distance, d20_start, d20_hold, NULL, &s_d20_context };
    if (s_d20_context.board != NULL) {
        /* Run the driver command watchdog independently of the motion state machine. */
        AT8236_Task(s_d20_context.board, now);
    }
    Debug20_Tick(&s_d20, now, &io);
    if ((s_d20.state == D20_RUNNING || s_d20.state == D20_DONE ||
         s_d20.state == D20_ABORTED) && (uint32_t)(now - s_diag_ms) >= 250U) {
        int32_t c[AT8236_MOTOR_NUM] = {0, 0, 0, 0};
        Chassis_Odometry_t odom = {0};
        if (s_d20_context.board != NULL && s_d20_context.chassis != NULL) {
            d20_feedback_counters(&s_d20_context, c);
            Chassis_GetOdometry(s_d20_context.chassis, &odom);
            DBG("[20cm] %s diag fresh=%u MAll=%ld,%ld,%ld,%ld odom=%ld,%ld cmd=%ld,%ld mode=%u tx=%lu busy=%lu wdg=%lu uarterr=%lu\r\n",
                s_d20.state == D20_RUNNING ? "RUN" : "STOP-REQUESTED",
                (unsigned)d20_feedback(&s_d20_context, now),
                (long)c[0], (long)c[1], (long)c[2], (long)c[3],
                (long)odom.x_mm, (long)odom.y_mm,
                (long)Chassis_GetWheelCommand(s_d20_context.chassis, 0U),
                (long)Chassis_GetWheelCommand(s_d20_context.chassis, 2U),
                (unsigned)Chassis_GetMode(s_d20_context.chassis),
                (unsigned long)s_d20_context.board->stats.tx_ok,
                (unsigned long)s_d20_context.board->stats.tx_busy,
                (unsigned long)s_d20_context.board->stats.timeout_stops,
                (unsigned long)s_d20_context.board->uart.stats.err_count);
        }
        s_diag_ms = now;
    }
    if (s_d20.state != s_d20_logged) {
        s_d20_logged=s_d20.state;
        switch (s_d20.state) {
            case D20_STABLE: DBG("[20cm] fresh totals; stability window 500ms\r\n"); break;
            case D20_COUNTDOWN: DBG("[20cm] countdown 3s; keep clear; press PB12 to abort\r\n"); break;
            case D20_RUNNING: DBG("[20cm] RUN target=200mm speed=60mm/s timeout=8000ms\r\n"); break;
            case D20_DONE:
                DBG("[20cm] [PASS] encoder distance=%ldmm elapsed=%lums; disabled/HOLD\r\n",
                    (long)d20_distance(&s_d20_context),
                    (unsigned long)(now - s_d20.started_ms));
                break;
            case D20_ABORTED:
                DBG("[20cm] [FAIL] reason=%s encoder_distance=%ldmm elapsed=%lums; disabled/HOLD; no retry\r\n",
                    d20_fail_name(s_d20.failure),
                    (long)d20_distance(&s_d20_context),
                    (unsigned long)(s_d20.started ? (now - s_d20.started_ms) : 0U));
                if (s_d20_context.board != NULL) {
                    DBG("[20cm] STOP diag tx=%lu busy=%lu wdg=%lu uart_err=%lu\r\n",
                        (unsigned long)s_d20_context.board->stats.tx_ok,
                        (unsigned long)s_d20_context.board->stats.tx_busy,
                        (unsigned long)s_d20_context.board->stats.timeout_stops,
                        (unsigned long)s_d20_context.board->uart.stats.err_count);
                }
                break;
            default: break;
        }
    }
}

/*==============================================================================
 * 第 6.5 层: encoder_dir_debug —— 逐轮编码器方向标定(不驱动电机)
 *============================================================================*/
#elif (encoder_dir_debug == 1)

static EncDir_Monitor s_ed;
static uint32_t       s_ed_coast_ms;
static uint8_t        s_ed_coast_ok;
static uint8_t        s_ed_timeout_logged;

static void ed_read_counts(AT8236_Object *board, int32_t out[ENCDIR_WHEELS])
{
    uint32_t primask;

    if ((board == NULL) || (out == NULL)) { return; }
    primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0U; i < ENCDIR_WHEELS; ++i)
    {
        out[i] = board->encoder_total[i];
    }
    __set_PRIMASK(primask);
}

static const char *ed_wheel_name(uint8_t logical)
{
    static const char *const names[ENCDIR_WHEELS] = { "LF", "LR", "RF", "RR" };
    return (logical < ENCDIR_WHEELS) ? names[logical] : "??";
}

static const char *ed_verdict_name(EncDir_Verdict_e v)
{
    switch (v)
    {
        case ENCDIR_WHEEL_PASS:          return "PASS";
        case ENCDIR_WHEEL_NEEDS_INVERT:  return "NEEDS-INVERT";
        case ENCDIR_WHEEL_BOTH_DIR:      return "BOTH-DIR(retest)";
        default:                         return "NOT-MOVED";
    }
}

static void ed_print_result(void)
{
    uint8_t any_moved = 0U;
    uint8_t all_pass  = 1U;
    uint8_t mask      = EncDir_SuggestedMask(&s_ed);

    DBG("[encdir] ---- result (car pushed toward front) ----\r\n");
    for (uint8_t logical = 0U; logical < ENCDIR_WHEELS; ++logical)
    {
        uint8_t ch = s_ed.wheel_map[logical];
        EncDir_Verdict_e v = EncDir_VerdictFor(&s_ed, logical);
        const char *raw = (s_ed.raw_dir[ch] > 0) ? "FWD" :
                          (s_ed.raw_dir[ch] < 0) ? "REV" : "--";

        if (v != ENCDIR_WHEEL_NOT_MOVED) { any_moved = 1U; }
        if (v != ENCDIR_WHEEL_PASS) { all_pass = 0U; }

        DBG("[encdir] %s/M%u delta=%ld raw=%s -> %s\r\n",
            ed_wheel_name(logical), (unsigned)(ch + 1U),
            (long)s_ed.delta[ch], raw, ed_verdict_name(v));
    }
    DBG("[encdir] feedback_invert_mask: current=0x%02X suggested=0x%02X\r\n",
        (unsigned)s_ed.invert_mask, (unsigned)mask);

    if (any_moved == 0U)
    {
        DBG("[encdir] no wheel moved; push again or check 5V/GND/A/B wiring\r\n");
    }
    else if ((all_pass != 0U) && (mask == s_ed.invert_mask))
    {
        DBG("[encdir] [PASS] encoder signs match forward motion\r\n");
    }
    else
    {
        DBG("[encdir] [FAIL] update CHASSIS_FEEDBACK_INVERT_MASK/app_config.h, then rerun\r\n");
        DBG("[encdir] if you rolled the car BACKWARD, ignore this result\r\n");
    }
}

static void Debug_Init(void)
{
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();
    AT8236_Object  *bd = App_GetBoard();

    s_ed_coast_ms = 0U;
    s_ed_coast_ok = 0U;
    s_ed_timeout_logged = 0U;

    if ((ch == NULL) || (bd == NULL))
    {
        DBG("[encdir] [FAIL] chassis/AT8236 not initialized; no measurement\r\n");
        return;
    }

    EncDir_Init(&s_ed, HAL_GetTick(), ch->cfg.wheel_map, ch->cfg.feedback_invert_mask);

    DBG("[encdir] no motor output; sending $pwm:0 so wheels turn freely\r\n");
    DBG("[encdir] push the WHOLE car toward the bucket (front) ~20cm,\r\n");
    DBG("[encdir] or turn each wheel by hand in the forward direction\r\n");
    DBG("[encdir] map LF=M%u LR=M%u RF=M%u RR=M%u current_mask=0x%02X\r\n",
        (unsigned)(ch->cfg.wheel_map[0] + 1U), (unsigned)(ch->cfg.wheel_map[1] + 1U),
        (unsigned)(ch->cfg.wheel_map[2] + 1U), (unsigned)(ch->cfg.wheel_map[3] + 1U),
        (unsigned)ch->cfg.feedback_invert_mask);
}

static void Debug_Run(uint32_t now)
{
    static uint32_t s_last_ms;
    int32_t counts[ENCDIR_WHEELS] = { 0, 0, 0, 0 };
    AT8236_Object *bd = App_GetBoard();

    if (bd == NULL)
    {
        return;
    }

    /* 只发 $pwm:0: 退出驱动板速度闭环、让轮子能用手转动。
       本层刻意不跑 Chassis_Task —— 禁用态下它会周期补发 $spd:0 重新抱闸。
       因此这里必须自己确认零输出已提交, 失败就重试, 不能"发一次就算"。 */
    if (((uint32_t)(now - s_ed_coast_ms) >= (s_ed_coast_ok ? 2000U : 100U)))
    {
        s_ed_coast_ms = now;
        if (AT8236_Coast(bd) == (uint8_t)AT8236_OK)
        {
            if (s_ed_coast_ok == 0U)
            {
                s_ed_coast_ok = 1U;
                DBG("[encdir] $pwm:0 accepted (UART only; board sends no ACK)\r\n");
            }
        }
        else
        {
            s_ed_coast_ok = 0U; /* 重新进入快速重试 */
        }
    }

    ed_read_counts(bd, counts);
    if (EncDir_Tick(&s_ed, now, AT8236_HasFreshTotals(bd, now, 300U), counts) != 0U)
    {
        s_ed.result_ready = 0U;
        ed_print_result();
    }

    if ((s_ed.feedback_timeout != 0U) && (s_ed_timeout_logged == 0U))
    {
        s_ed_timeout_logged = 1U;
        DBG("[encdir] [FAIL] no fresh MAll in 5s; check USART2 + board upload + 5V/GND\r\n");
    }

    if ((uint32_t)(now - s_last_ms) >= 1000U)
    {
        s_last_ms = now;
        DBG("[encdir] state=%u fresh=%u raw=%ld,%ld,%ld,%ld\r\n",
            (unsigned)s_ed.state, (unsigned)AT8236_HasFreshTotals(bd, now, 300U),
            (long)counts[0], (long)counts[1], (long)counts[2], (long)counts[3]);
    }
}

/*==============================================================================
 * 第 6.6 层: wheel_probe_debug —— M1~M4 逐轮转向 + 编码器 A/B 相序(会动!)
 *============================================================================*/
#elif (wheel_probe_debug == 1)

static WProbe s_wp;
static uint32_t s_wp_diag_ms;
static uint32_t s_wp_rx_base;
static uint32_t s_wp_query_ms;
static uint8_t  s_wp_query_state;   /* 0=未发, 1=已发待回复, 2=已判定 */
static uint8_t  s_wp_warned;
static int32_t  s_wp_prev[WPROBE_CHANNELS];

/* 没有实体 PB12: USART1 收到任意字节也当中止.
   rx_count 由 DMA 空闲接收回调累加, 不依赖 on_rx 回调. */
static uint8_t wp_serial_abort(void)
{
    return (uint8_t)(uart1_port.stats.rx_count != s_wp_rx_base);
}

static uint8_t wp_key_configured(void)
{
#if (APP_START_KEY_FALLBACK == 1)
    return 0U; /* 软件兜底不是物理开关, 不能当急停 */
#else
    uint32_t mode;
    if ((RCC->APB2ENR & RCC_APB2ENR_IOPBEN) == 0U) { return 0U; }
    mode = (GPIOB->CRH >> 16) & 0x0FU;
    return (uint8_t)((mode == 0x08U && (GPIOB->ODR & START_KEY_PIN) != 0U) ? 1U : 0U);
#endif
}

static uint8_t wp_fresh(void *ctx, uint32_t now)
{
    /* 这里只用来判断"驱动板还在不在说话"; 运动判据仍看实际计数变化.
       驱动板 MAll 周期可能远慢于 300ms, 用太短的窗口会让倒计时反复重置. */
    return (uint8_t)((ctx != NULL) &&
                     AT8236_HasFreshTotals((const AT8236_Object *)ctx, now, 1500U));
}

static void wp_counts(void *ctx, int32_t out[WPROBE_CHANNELS])
{
    AT8236_Object *bd = (AT8236_Object *)ctx;
    uint32_t primask;

    if ((bd == NULL) || (out == NULL)) { return; }
    primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0U; i < WPROBE_CHANNELS; ++i) { out[i] = bd->encoder_total[i]; }
    __set_PRIMASK(primask);
}

static uint8_t wp_abort_requested(void *ctx)
{
    (void)ctx;
    if ((wp_serial_abort() != 0U) || (wp_key_configured() != 0U &&
        HAL_GPIO_ReadPin(START_KEY_PORT, START_KEY_PIN) == START_KEY_ACTIVE_STATE))
    {
        return 1U;
    }
    return 0U;
}

static uint8_t wp_set_pwm(void *ctx, uint8_t ch, int16_t pwm)
{
    int16_t arr[AT8236_MOTOR_NUM] = { 0, 0, 0, 0 };

    if ((ctx == NULL) || (ch >= AT8236_MOTOR_NUM)) { return 1U; }
    arr[ch] = pwm;
    return (uint8_t)AT8236_SetPwmArray((AT8236_Object *)ctx, arr);
}

static uint8_t wp_coast(void *ctx)
{
    return (ctx != NULL) ? (uint8_t)AT8236_Coast((AT8236_Object *)ctx) : 1U;
}

static const char *wp_wheel_name(const Chassis_Object *ch, uint8_t phys)
{
    static const char *const names[WPROBE_CHANNELS] = { "LF", "LR", "RF", "RR" };

    if (ch == NULL) { return "?"; }
    for (uint8_t logical = 0U; logical < WPROBE_CHANNELS; ++logical)
    {
        if (ch->cfg.wheel_map[logical] == phys) { return names[logical]; }
    }
    return "?";
}

static const char *wp_verdict_name(uint8_t v)
{
    switch (v)
    {
        case 1U:   return "OK";
        case 0U:   return "REVERSED";
        case 2U:   return "INCONSISTENT";
        default:   return "NO-DATA";
    }
}

static void wp_print_summary(const Chassis_Object *ch)
{
    uint8_t all_ok = 1U;

    DBG("[wp] ---- M1..M4 result (open-loop PWM vs MAll) ----\r\n");
    for (uint8_t phys = 0U; phys < WPROBE_CHANNELS; ++phys)
    {
        uint8_t v = WProbe_EncoderMatchesPwm(&s_wp, phys);
        if (v != 1U) { all_ok = 0U; }
        DBG("[wp] M%u(%s) +pwm=%d d=%ld / -pwm=%d d=%ld => %s\r\n",
            (unsigned)(phys + 1U), wp_wheel_name(ch, phys),
            (int)s_wp.pwm_pos[phys], (long)s_wp.delta_pos[phys],
            (int)s_wp.pwm_neg[phys], (long)s_wp.delta_neg[phys],
            wp_verdict_name(v));
    }

    DBG("[wp] A/B phase is inferred from count sign vs PWM sign.\r\n");
    if (all_ok != 0U)
    {
        DBG("[wp] [PASS] all four phases consistent; rerun EncoderDir for mask\r\n");
    }
    else
    {
        DBG("[wp] [FAIL] REVERSED = swap that motor's A/B (or M+/M-), then rerun.\r\n");
        DBG("[wp] feedback_invert_mask only fixes odometry, NOT the board's own PID.\r\n");
        DBG("[wp] NO-DATA: check 5V/GND, A/B, motor power, and that the wheel is free.\r\n");
        DBG("[wp] INCONSISTENT: one direction weak/double-counted; retest raised.\r\n");
    }
}

static void Debug_Init(void)
{
    AT8236_Object  *bd = App_GetBoard();
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();

    WProbe_Init(&s_wp, HAL_GetTick());
    s_wp_rx_base = uart1_port.stats.rx_count;
    s_wp_query_state = 0U;
    s_wp_warned = 0U;
    for (uint8_t i = 0U; i < WPROBE_CHANNELS; ++i) { s_wp_prev[i] = 0; }

    DBG("[wp] ===== WHEELS WILL SPIN: JACK THE CAR UP, KEEP CLEAR =====\r\n");
    DBG("[wp] open-loop $pwm only (no $spd): A/B reversal cannot run away\r\n");
    DBG("[wp] after fresh MAll: 5s wait, then M1..M4 each + then - direction\r\n");
    DBG("[wp] small PWM 100..2000, stops on first encoder change, 250ms/step\r\n");
    DBG("[wp] ABORT: send ANY character on this USART1 link (no PB12 needed)\r\n");
    DBG("[wp] PB12 pin configured: %s (a real button may still be absent)\r\n",
        wp_key_configured() ? "yes" : "no");
    if ((bd == NULL) || (ch == NULL))
    {
        DBG("[wp] [FAIL] chassis/AT8236 not initialized; no motion\r\n");
        return;
    }

    /* MCU 侧下行物理层快照: CR1 的 TE/RE 必须为 1, PA2/PA3 必须是 AF 推挽(0xB).
       若这里是 0x4(浮空输入)或 TE=0, 后面的"发送成功"只是空中楼阁. */
    DBG("[wp] USART2 cr1=%04X g=%u PA2/PA3=%X/%X (want TE=1, B/B)\r\n",
        (unsigned)USART2->CR1, (unsigned)huart2.gState,
        (unsigned)((GPIOA->CRL >> 8) & 0xFU), (unsigned)((GPIOA->CRL >> 12) & 0xFU));

    /* 速度/PWM 指令没有 ACK; 用电池查询证明 MCU->驱动板 方向真的通.
       没有回复 = PA2/板子 RX2/共地 或板子接收有问题, 之前的运动结论作废. */
    bd->last_response[0] = '\0';
    if (AT8236_QueryBattery(bd) == (uint8_t)AT8236_OK)
    {
        s_wp_query_state = 1U;
        s_wp_query_ms = HAL_GetTick();
        DBG("[wp] TX probe: $read_vol sent; waiting reply\r\n");
    }
}

static void Debug_Run(uint32_t now)
{
    WProbe_IO io = { wp_fresh, wp_counts, wp_abort_requested,
                     wp_set_pwm, wp_coast, App_GetBoard() };
    AT8236_Object *bd = App_GetBoard();
    uint8_t ev;

    if (bd == NULL)
    {
        return;
    }

    /* 下行链路探针: 0=还没发出去, 重试; 1=等回复; 2=已判定 */
    if (s_wp_query_state == 0U)
    {
        if ((uint32_t)(now - s_wp_query_ms) >= 100U)
        {
            s_wp_query_ms = now;
            if (AT8236_QueryBattery(bd) == (uint8_t)AT8236_OK)
            {
                s_wp_query_state = 1U;
                s_wp_query_ms = now;
                DBG("[wp] TX probe: $read_vol sent; waiting reply\r\n");
            }
        }
    }
    else if (s_wp_query_state == 1U)
    {
        if (bd->last_response[0] != '\0')
        {
            s_wp_query_state = 2U;
            DBG("[wp] TX->board OK, reply=%s\r\n", bd->last_response);
        }
        else if ((uint32_t)(now - s_wp_query_ms) >= 1500U)
        {
            s_wp_query_state = 2U;
            DBG("[wp] [FAIL] no reply to $read_vol: MCU->board TX dead\r\n");
            DBG("[wp] check PA2 (USART2_TX) -> board RX2, GND common, board power\r\n");
            DBG("[wp] speed/PWM commands have no ACK; tx_ok does NOT prove receipt\r\n");
        }
    }

    if ((uint32_t)(now - s_wp_diag_ms) >= 1000U)
    {
        int32_t cc[WPROBE_CHANNELS] = { 0, 0, 0, 0 };
        uint32_t age = (bd->stats.total_frames != 0U) ?
                       (uint32_t)(now - bd->last_total_rx_ms) : 9999U;
        wp_counts(bd, cc);
        s_wp_diag_ms = now;
        DBG("[wp] diag st=%u fresh=%u c=%ld,%ld,%ld,%ld d=%ld,%ld,%ld,%ld age=%lums rxerr=%lu tx=%lu/%lu\r\n",
            (unsigned)s_wp.state, (unsigned)wp_fresh(bd, now),
            (long)cc[0], (long)cc[1], (long)cc[2], (long)cc[3],
            (long)(cc[0] - s_wp_prev[0]), (long)(cc[1] - s_wp_prev[1]),
            (long)(cc[2] - s_wp_prev[2]), (long)(cc[3] - s_wp_prev[3]),
            (unsigned long)age,
            (unsigned long)bd->uart.stats.err_count,
            (unsigned long)bd->stats.tx_ok,
            (unsigned long)bd->stats.tx_busy);
        for (uint8_t i = 0U; i < WPROBE_CHANNELS; ++i) { s_wp_prev[i] = cc[i]; }
    }

    WProbe_Tick(&s_wp, now, &io);
    ev = s_wp.event;
    s_wp.event = 0U;

    if ((ev & WPROBE_EV_ARMED) != 0U)
    {
        DBG("[wp] fresh MAll; starting in 5s\r\n");
    }
    if ((ev & WPROBE_EV_MOTION) != 0U)
    {
        int16_t pwm = (s_wp.dir > 0) ? s_wp.pwm_pos[s_wp.ch] : s_wp.pwm_neg[s_wp.ch];
        int32_t d   = (s_wp.dir > 0) ? s_wp.delta_pos[s_wp.ch] : s_wp.delta_neg[s_wp.ch];
        DBG("[wp] M%u dir=%c pwm=%d d=%ld; coast\r\n",
            (unsigned)(s_wp.ch + 1U), (s_wp.dir > 0) ? '+' : '-',
            (int)pwm, (long)d);
    }
    if ((ev & WPROBE_EV_SETTLE_TIMEOUT) != 0U)
    {
        if (s_wp_warned == 0U)
        {
            s_wp_warned = 1U;
            DBG("[wp] WARN: wheel still moving after $pwm:0; results may be biased\r\n");
            DBG("[wp] if TX probe also failed, all motion is NOT from our PWM\r\n");
        }
    }
    if ((ev & WPROBE_EV_NO_MOTION) != 0U)
    {
        DBG("[wp] M%u dir=%c no encoder change up to pwm=%d; coast\r\n",
            (unsigned)(s_wp.ch + 1U), (s_wp.dir > 0) ? '+' : '-',
            (int)((s_wp.dir > 0) ? 2000 : -2000));
    }
    if ((ev & WPROBE_EV_FEEDBACK_TIMEOUT) != 0U)
    {
        DBG("[wp] [FAIL] no fresh MAll in 5s; no motion; check 5V/GND/USART2\r\n");
    }
    if ((ev & WPROBE_EV_ABORTED) != 0U)
    {
        DBG("[wp] [ABORT] stopped; wheel might have been moving; coast repeats\r\n");
    }
    if ((ev & WPROBE_EV_FINISHED) != 0U)
    {
        wp_print_summary((const Chassis_Object *)App_GetChassis());
    }
}

/*==============================================================================
 * speed_dir_debug: STOP-ONLY recovery after failed closed-loop bench test.
 * No automatic motion or $spd commands. Keep wheels raised; cut motor power
 * if they move. Repeating PWM zero is software recovery, NOT a hardware estop.
 *============================================================================*/
#elif (speed_dir_debug == 1)

static StopGuard s_sd_stop;
static uint32_t s_sd_rx_seen;
static uint8_t s_sd_key_seen;
static uint8_t s_sd_reported;
static StopGuard_State s_sd_report_state;

#define SD_REPLY_SLOTS 16U /* Hold a complete read_flash text burst plus framed replies. */
static struct
{
    char reply[SD_REPLY_SLOTS][AT8236_FRAME_MAX];
    volatile uint8_t head;
    volatile uint8_t tail;
    volatile uint32_t dropped;
} s_sd_replies;
static uint8_t s_sd_query_step;
static uint8_t s_sd_queries_cancelled;
static uint32_t s_sd_query_next;

/* Called in RX context for framed replies AND plain text lines. Copy each
   reply in a DMA burst. Main loop prints outside the IRQ mask. */
static void sd_response(void *ctx, const char *frame)
{
    uint8_t head = s_sd_replies.head;
    uint8_t next = (uint8_t)((head + 1U) % SD_REPLY_SLOTS);
    uint16_t i = 0U;
    (void)ctx;
    if (next == s_sd_replies.tail)
    {
        s_sd_replies.dropped++;
        return;
    }
    while (i < AT8236_FRAME_MAX - 1U && frame[i] != '\0')
    {
        s_sd_replies.reply[head][i] = frame[i];
        i++;
    }
    s_sd_replies.reply[head][i] = '\0';
    s_sd_replies.head = next;
}

static void sd_print_reply(void)
{
    char reply[AT8236_FRAME_MAX];
    uint8_t have = 0U;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (s_sd_replies.tail != s_sd_replies.head)
    {
        uint8_t tail = s_sd_replies.tail;
        for (uint16_t i = 0U; i < AT8236_FRAME_MAX; ++i)
        {
            reply[i] = s_sd_replies.reply[tail][i];
        }
        s_sd_replies.tail = (uint8_t)((tail + 1U) % SD_REPLY_SLOTS);
        have = 1U;
    }
    __set_PRIMASK(primask);
    if (have) { DBG("[board] RX: %s\r\n", reply); }
}

static uint8_t sd_key_pressed(void)
{
#if (APP_START_KEY_FALLBACK == 1)
    return 0U;
#else
    uint32_t mode;
    if ((RCC->APB2ENR & RCC_APB2ENR_IOPBEN) == 0U) { return 0U; }
    mode = (GPIOB->CRH >> 16) & 0x0FU;
    if ((mode != 0x08U) || ((GPIOB->ODR & START_KEY_Pin) == 0U)) { return 0U; }
    return (uint8_t)((GPIOB->IDR & START_KEY_Pin) == 0U);
#endif
}

static uint8_t sd_coast(void *ctx)
{
    return AT8236_Coast((AT8236_Object *)ctx);
}

static void Debug_Init(void)
{
    StopGuard_Init(&s_sd_stop);
    s_sd_rx_seen = uart1_port.stats.rx_count;
    s_sd_key_seen = 0U;
    s_sd_reported = 0U;
    /* Do not run AT8236_Task here: its previous command may select $spd:0. */
    StopGuard_Tick(&s_sd_stop, HAL_GetTick(), NULL, sd_coast, App_GetBoard());
    DBG("[stop] STOP-ONLY recovery; NO automatic motion; keep wheels raised\r\n");
    DBG("[stop] repeat $pwm:0,0,0,0#; UART submission is NOT board ACK\r\n");
    DBG("[stop] any USART1 byte (X) or PB12 requests coast again, at ALL times\r\n");
    DBG("[stop] if wheels still turn: CUT MOTOR POWER; do not run $spd/20cm\r\n");
    s_sd_replies.head = 0U;
    s_sd_replies.tail = 0U;
    s_sd_replies.dropped = 0U;
    s_sd_query_step = 0U;
    s_sd_queries_cancelled = 0U;
    s_sd_query_next = HAL_GetTick() + 2000U;
    AT8236_Object *board = App_GetBoard();
    if (board != NULL)
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        board->response_ctx = NULL;
        board->on_text_line = sd_response;
        __set_PRIMASK(primask);
    }
    DBG("[board] READ-ONLY: read_flash/read_vol after encoders still; no config writes\r\n");
    DBG("[board] host expected: mtype=%u mline=%u mphase=%u diameter=%lu deadzone=%u\r\n",
        (unsigned)AT8236_MOTOR_TYPE, (unsigned)AT8236_ENCODER_LINES,
        (unsigned)AT8236_GEAR_RATIO, (unsigned long)WHEEL_DIAMETER_MM,
        (unsigned)AT8236_DEADZONE);
    DBG("[board] these are HOST values, not verified board Flash; X cancels queries\r\n");
}

static void Debug_Run(uint32_t now)
{
    AT8236_Object *board = App_GetBoard();
    StopGuard_Sample sample = {0};
    uint32_t rx = uart1_port.stats.rx_count;
    uint8_t key = sd_key_pressed();
    uint8_t rx_request = (uint8_t)(rx != s_sd_rx_seen);
    uint8_t key_request = (uint8_t)(key && !s_sd_key_seen);

    s_sd_rx_seen = rx;
    s_sd_key_seen = key;
    if (rx_request || key_request)
    {
        StopGuard_Request(&s_sd_stop);
        s_sd_queries_cancelled = 1U; /* Never let a query delay a new stop. */
    }
    if (board != NULL)
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        for (uint8_t i = 0U; i < STOP_GUARD_CHANNELS; ++i)
        {
            sample.count[i] = board->encoder_total[i];
        }
        sample.sequence = board->stats.total_frames;
        sample.received_ms = board->last_total_rx_ms;
        sample.valid = (uint8_t)(board->totals_valid && sample.sequence != 0U);
        /* The caller's now was read before this snapshot. RX may have
           committed a frame on the next millisecond in between, making
           now - received_ms underflow. Sample time in the SAME critical
           section, after the frame timestamp, for checks and age logging. */
        now = HAL_GetTick();
        __set_PRIMASK(primask);
    }
    /* This call never stops retrying, including after a reported STILL. */
    StopGuard_Tick(&s_sd_stop, now, &sample, sd_coast, board);
    sd_print_reply();
    /* Stop submission always has priority. Query at most 3 pairs, 2 seconds
       apart. UART BUSY only retries this read; no config/reset/start commands. */
    if (board != NULL && !s_sd_queries_cancelled && s_sd_query_step < 6U &&
        s_sd_stop.state == STOP_GUARD_STILL && !key &&
        s_sd_stop.last_tx_ok && (int32_t)(now - s_sd_query_next) >= 0 &&
        UART_Port_TxBusy(&board->uart) == 0U)
    {
        uint8_t flash = (uint8_t)((s_sd_query_step % 2U) == 0U);
        uint8_t ret = flash ? AT8236_QueryFlash(board) : AT8236_QueryBattery(board);
        s_sd_query_next = now + ((ret == AT8236_OK) ? 2000U : 20U);
        if (ret == AT8236_OK)
        {
            s_sd_query_step++;
            DBG("[board] query %u/6 %s submitted (not ACK)\r\n",
                (unsigned)s_sd_query_step, flash ? "$read_flash#" : "$read_vol#");
            if (s_sd_query_step == 6U)
            {
                DBG("[board] queries submitted; RX lines are raw replies, not validated settings\r\n");
                DBG("[board] no reply does NOT prove TX dead; firmware/port/framing may differ\r\n");
            }
        }
    }
    if (rx_request || key_request)
    {
        DBG("[stop] [REQUEST] source=%s rx_events=%lu; coast retries active\r\n",
            rx_request ? "USART1" : "PB12", (unsigned long)rx);
    }
    if (!s_sd_reported || s_sd_stop.state != s_sd_report_state ||
        (uint32_t)(now - s_last_print_ms) >= 1000U)
    {
        const char *status = (s_sd_stop.state == STOP_GUARD_STILL) ?
            "ENCODERS-STILL (verify wheels)" :
            (s_sd_stop.state == STOP_GUARD_MOVING) ?
            "MOVING! CUT MOTOR POWER" : "STOP UNCONFIRMED";
        s_last_print_ms = now;
        s_sd_reported = 1U;
        s_sd_report_state = s_sd_stop.state;
        DBG("[stop] %s; c=%ld,%ld,%ld,%ld\r\n", status,
            (long)sample.count[0], (long)sample.count[1],
            (long)sample.count[2], (long)sample.count[3]);
        DBG("[stop] pwm0 submitted=%lu failed=%lu rx_events=%lu age=%lums\r\n",
            (unsigned long)s_sd_stop.tx_submitted,
            (unsigned long)s_sd_stop.tx_failed, (unsigned long)rx,
            (unsigned long)(sample.valid ? (uint32_t)(now - sample.received_ms) : 9999U));
        if (board != NULL)
        {
            DBG("[board] rx=%lu text=%lu parse_err=%lu overflow=%lu/%lu reply_drop=%lu\r\n",
                (unsigned long)board->stats.rx_frames,
                (unsigned long)board->stats.text_lines,
                (unsigned long)board->stats.parse_errors,
                (unsigned long)board->stats.overflow,
                (unsigned long)board->stats.text_overflow,
                (unsigned long)s_sd_replies.dropped);
        }
    }
}

#elif (chassis_debug == 1)

typedef enum
{
    CD_STRAIGHT1 = 0,
    CD_TURN,
    CD_LONG_LEFT,     /* P0-5: +270deg, 超过 180 才暴露折返 bug */
    CD_LONG_RIGHT,    /* P0-5: -270deg */
    CD_STRAIGHT2,
    CD_DONE
} ChassisDbgStep_e;

static ChassisDbgStep_e s_cstep;
static uint8_t          s_turn_cnt;

static void Debug_Init(void)
{
    DC_Motor_Enable(DC_MOTOR_FL, true);
    s_cstep    = CD_STRAIGHT1;
    s_turn_cnt = 0U;
    DBG("[chassis] [PASS] 直行 1000mm -> 原地转 90deg x4 -> 再直行 1000mm\r\n");
    DBG("[chassis] 卷尺量实际距离: 新轮径 = 60 * 1000/实测\r\n");
    (void)ChassisMotion_MoveStraight(1000.0f, CHASSIS_V_SLOW_MMS, 0U);
}

static void Debug_Run(uint32_t now)
{
    ChassisMotionReport_t rep;
    float x, y, th;

    if (!ChassisMotion_IsDone())
    {
        if ((now - s_last_print_ms) >= 500U)
        {
            s_last_print_ms = now;
            ChassisMotion_GetPose(&x, &y, &th);
            DBG("[chassis] running x=%ld y=%ld th=%ld\r\n",
                (long)x, (long)y, (long)th);
        }
        return;
    }

    ChassisMotion_GetReport(&rep);
    ChassisMotion_GetPose(&x, &y, &th);

    switch (s_cstep)
    {
        case CD_STRAIGHT1:
            /* P0-4: err = target - achieved, 正数表示没走够 */
            DBG("[chassis] 直行 target=%ld achieved=%ld err=%ld st=%d\r\n",
                (long)rep.target, (long)rep.achieved, (long)rep.error, (int)rep.state);
            (void)ChassisMotion_Turn(90.0f, CHASSIS_W_MAX_DPS * 0.6f, 0U);
            s_turn_cnt = 1U;
            s_cstep = CD_TURN;
            break;

        case CD_TURN:
            DBG("[chassis] 转 %u/4 achieved=%ld err=%ld st=%d\r\n",
                (unsigned)s_turn_cnt, (long)rep.achieved, (long)rep.error, (int)rep.state);

            if (s_turn_cnt < 4U)
            {
                s_turn_cnt++;
                (void)ChassisMotion_Turn(90.0f, CHASSIS_W_MAX_DPS * 0.6f, 0U);
            }
            else
            {
                DBG("[chassis] 90x4 完成, 测 >180deg 连续转角(P0-5)\r\n");
                (void)ChassisMotion_Turn(270.0f, CHASSIS_W_MAX_DPS * 0.6f, 0U);
                s_cstep = CD_LONG_LEFT;
            }
            break;

        case CD_LONG_LEFT:
            DBG("[chassis] +270 achieved=%ld err=%ld st=%d\r\n",
                (long)rep.achieved, (long)rep.error, (int)rep.state);
            if (rep.state != CMOTION_DONE)
            {
                DBG("[chassis] [FAIL] +270 未完成(checked P0-5)\r\n");
            }
            (void)ChassisMotion_Turn(-270.0f, CHASSIS_W_MAX_DPS * 0.6f, 0U);
            s_cstep = CD_LONG_RIGHT;
            break;

        case CD_LONG_RIGHT:
            DBG("[chassis] -270 achieved=%ld err=%ld st=%d\r\n",
                (long)rep.achieved, (long)rep.error, (int)rep.state);
            if (rep.state != CMOTION_DONE)
            {
                DBG("[chassis] [FAIL] -270 未完成(checked P0-5)\r\n");
            }
            DBG("[chassis] [PASS] 开始第二个 1000mm\r\n");
            (void)ChassisMotion_MoveStraight(1000.0f, CHASSIS_V_SLOW_MMS, 0U);
            s_cstep = CD_STRAIGHT2;
            break;

        case CD_STRAIGHT2:
            DBG("[chassis] [PASS] 全部完成 x=%ld y=%ld th=%ld\r\n",
                (long)x, (long)y, (long)th);
            s_cstep = CD_DONE;
            break;

        case CD_DONE:
        default:
            break;
    }
}

/*==============================================================================
 * 第 8 层: script_debug —— 最小脚本试跑(启动键触发, 车会跑!)
 *============================================================================*/
#elif (script_debug == 1)

static uint8_t s_armed;
static uint8_t s_ran;

static void Debug_Init(void)
{
    DBG("[script] [PASS] 就绪: 按启动键(PB12)后: 铲斗 SCOOP + 前进 300mm\r\n");
}

static void Debug_Run(uint32_t now)
{
    if (s_armed == 0U)
    {
        if (HAL_GPIO_ReadPin(START_KEY_PORT, START_KEY_PIN) == START_KEY_ACTIVE_STATE)
        {
            s_armed = 1U;
            Bucket_Arm();
            DC_Motor_Enable(DC_MOTOR_FL, true);
            DC_Motor_Enable(DC_MOTOR_LIFT, true);
            DBG("[script] 启动\r\n");
        }
        return;
    }

    if (s_ran == 0U)
    {
        s_ran = 1U;
        (void)Bucket_SetPose(BUCKET_SCOOP);
        (void)ChassisMotion_MoveStraight(300.0f, CHASSIS_V_SLOW_MMS, 0U);
        return;
    }

    if (ChassisMotion_IsDone() && ((now - s_last_print_ms) >= 1000U))
    {
        s_last_print_ms = now;
        DBG("[script] [PASS] 前进 300mm 完成(重复打印确认已停)\r\n");
    }
}

/*==============================================================================
 * 第 10 层: test_4_debug —— 第四次检查演示(车会跑, 铲斗会动!)
 *   上电后等待 1s -> 前进 30cm -> 铲斗以 135° 为中位, 向上 30° 再向下 30°
 *   -> 停止。铲斗角度基准固定为 BUCKET_ANG_ZERO(135°), 即:
 *       135° -> 165° -> 105°
 *   全程非阻塞: Debug_Run 只推进状态机, 实际动作由 5ms 中断里的
 *   ChassisMotion_Tick / Bucket_Tick 执行。
 *============================================================================*/
#elif (test_4_debug == 1)

#define T4_WAIT_MS        1000U    /* 上电后等待 1s */
#define T4_FWD_MM         300.0f   /* 前进 30 cm */
#define T4_BUCKET_DEG     30U      /* 相对 135° 的上下摆幅(度) */
#define T4_DIAG_MS        500U     /* 直行期间四轮反馈打印周期 */

/* 直行保护: MoveStraight 是按编码器里程闭环的, 到 300mm 才自己停;
   若驱动板没上报速度/计数, 里程永远是 0, 它只能等超时。
   这里显式给 4s(30cm @150mm/s = 2s, 余量 2s), 再加 6s 硬上限兜底,
   保证不管反馈有没有, 车都不会一直跑。 */
#define T4_FWD_TIMEOUT_MS 4000U
#define T4_FWD_HARD_MS    6000U

/* 铲斗三个目标角: 都以 BUCKET_ANG_ZERO(135°) 为基准 */
#define T4_ANG_CENTER     ((uint16_t)BUCKET_ANG_ZERO)                    /* 135 */
#define T4_ANG_UP         ((uint16_t)(BUCKET_ANG_ZERO + T4_BUCKET_DEG))  /* 165 */
#define T4_ANG_DOWN       ((uint16_t)(BUCKET_ANG_ZERO - T4_BUCKET_DEG))  /* 105 */

typedef enum
{
    T4_WAIT = 0,       /* 等待 1s */
    T4_FWD,            /* 直行 30cm, 同时铲斗回中位 135° */
    T4_BUCKET_UP,      /* 铲斗 135° -> 165° */
    T4_BUCKET_DOWN,    /* 铲斗 165° -> 105°(相对 135° 向下 30°) */
    T4_DONE,           /* 完成 */
    T4_FAIL            /* 失败, 已停机 */
} Test4Step_e;

static Test4Step_e s_t4_step;
static uint32_t    s_t4_ms;
static uint32_t    s_t4_fwd_ms;      /* 进入直行状态的时刻(硬上限用) */
static uint8_t     s_t4_bucket_ok;
static uint8_t     s_t4_fail_reported;

static void Debug_Init(void)
{
    const Chassis_Object *ch = App_GetChassis();
    AT8236_Object        *bd = App_GetBoard();

    s_t4_step          = T4_WAIT;
    s_t4_ms            = HAL_GetTick();
    s_t4_bucket_ok     = 0U;
    s_t4_fail_reported = 0U;

    DBG("[test4] [PASS] 就绪: 1s 后前进 %ldmm, 再以 %u deg 为中位上下各 %ld 度\r\n",
        (long)T4_FWD_MM, (unsigned)T4_ANG_CENTER, (long)T4_BUCKET_DEG);

    /* 启动自检: 底盘是否初始化、驱动板是否真的在上报 */
    DBG("[test4] chassis=%s board=%s frames=%lu/%lu\r\n",
        (ch != NULL) ? "OK" : "NULL",
        (AT8236_IsOnline(bd, HAL_GetTick(), 1000U) != 0U) ? "online" : "OFFLINE",
        (unsigned long)((bd != NULL) ? bd->stats.total_frames : 0UL),
        (unsigned long)((bd != NULL) ? bd->stats.speed_frames : 0UL));

    /* 指针自检: 确认调试打印看到的驱动板对象, 就是底盘 motor_ctx 在用的那一个。
       ch->motor_ctx 与 bd 必须相等, 否则打印的统计和实际下发的是两块内存。 */
    DBG("[test4] ptr ch=%08X ctx=%08X bd=%08X init=%u uret=%u huart=%08X/%08X\r\n",
        (unsigned)(uintptr_t)ch,
        (unsigned)(uintptr_t)((ch != NULL) ? ch->motor_ctx : NULL),
        (unsigned)(uintptr_t)bd,
        (unsigned)((bd != NULL) ? bd->initialized : 0U),
        (unsigned)((bd != NULL) ? bd->uart_init_ret : 0U),
        (unsigned)(uintptr_t)((bd != NULL) ? (void *)bd->uart.huart : NULL),
        (unsigned)(uintptr_t)&huart2);

    /* USART2 物理层: CR1 的 TE/RE/RIE、SR 的 ORE 能直接说明收发是否正常 */
    DBG("[test4] usart2 cr1=%04X cr3=%04X sr=%04X g=%u ec=%08X tx=%lu/%lu\r\n",
        (unsigned)USART2->CR1, (unsigned)USART2->CR3, (unsigned)USART2->SR,
        (unsigned)huart2.gState, (unsigned)huart2.ErrorCode,
        (unsigned long)((bd != NULL) ? bd->uart.stats.tx_count : 0UL),
        (unsigned long)((bd != NULL) ? bd->uart.stats.tx_error : 0UL));

    /* 查询驱动板电池电压: 电机 12V 没上电时这里会明显偏低/为 0 */
    (void)AT8236_QueryBattery(bd);

    /* 一条上报都收不到 -> 指令下发链路(接线/供电/模式)基本就是断的,
       先别怀疑算法; 这条警告就是给现场排查用的 */
    if ((bd != NULL) &&
        ((bd->stats.total_frames + bd->stats.speed_frames) == 0U))
    {
        DBG("[test4] [WARN] 驱动板零上报: 查 12V/5V 供电、GND 共地、"
            "PA2->板RX2、PA3<-板TX2(交叉)、板子是否 UART 模式\r\n");
    }
}

/**
  * @brief  测试层强制停车(不依赖 5ms 中断里的底盘状态机)
  * @note   正常路径是 ChassisMotion 结束后由 Chassis_Task 在中断里发 $spd:0;
  *         但驱动板是"保持型"指令, 只要停车帧没发出去, 车就会一直按旧速度跑。
  *         这里从主循环直接补发停车帧, 运动状态机卡住时也能停。
  */
static void T4_StopNow(void)
{
    AT8236_Object *bd = App_GetBoard();

    ChassisMotion_Stop();
    DC_Motor_Enable(DC_MOTOR_FL, false);

    if (bd != NULL)
    {
        for (uint8_t i = 0U; i < 4U; i++)
        {
            if (AT8236_Stop(bd) == 0U)   /* $spd:0,0,0,0# */
            {
                break;
            }
        }
    }
}

static void Debug_Run(uint32_t now)
{
    switch (s_t4_step)
    {
        case T4_WAIT:
            if ((now - s_t4_ms) >= T4_WAIT_MS)
            {
                Bucket_Arm();                        /* 允许舵机输出 */
                /* 铲斗失败不能挡住底盘测试: 只记状态, 继续起步 */
                s_t4_bucket_ok = (Bucket_SetAngle(T4_ANG_CENTER) == 0U) ? 1U : 0U;
                if (s_t4_bucket_ok == 0U)
                {
                    DBG("[test4] [WARN] 铲斗不可用, 跳过铲斗动作, 继续测试底盘\r\n");
                }

                DC_Motor_Enable(DC_MOTOR_FL, true);  /* 四轮使能 */

                if (ChassisMotion_MoveStraight(T4_FWD_MM,
                                               CHASSIS_V_SLOW_MMS,
                                               T4_FWD_TIMEOUT_MS) != 0U)
                {
                    DBG("[test4] [FAIL] 直行动作无法启动(底盘未初始化?)\r\n");
                    s_t4_step = T4_FAIL;
                    break;
                }
                DBG("[test4] 前进 %ldmm (超时 %lums) ...\r\n",
                    (long)T4_FWD_MM, (unsigned long)T4_FWD_TIMEOUT_MS);
                s_t4_fwd_ms = now;
                s_t4_step   = T4_FWD;
            }
            break;

        case T4_FWD:
        {
            const Chassis_Object *ch = App_GetChassis();

            /* 硬上限: 不管 ChassisMotion 报什么状态, 到点一律停车 */
            if ((now - s_t4_fwd_ms) >= T4_FWD_HARD_MS)
            {
                ChassisMotionReport_t rep;

                ChassisMotion_GetReport(&rep);
                T4_StopNow();
                DBG("[test4] [FAIL] 直行超时(%lums): 完成 %ldmm, 状态 %d, 已强制停车\r\n",
                    (unsigned long)T4_FWD_HARD_MS,
                    (long)rep.achieved, (int)rep.state);
                s_t4_step = T4_FAIL;
                break;
            }

            /* 直行期间打印底盘/驱动板状态, 用于判断是哪一层没动 */
            if ((now - s_last_print_ms) >= T4_DIAG_MS)
            {
                s_last_print_ms = now;
                if (ch != NULL)
                {
                    Chassis_Feedback_t fb;
                    AT8236_Object     *bd    = App_GetBoard();
                    long               bv100 = (bd != NULL) ?
                                               (long)(bd->battery_v * 100.0f) : 0L;

                    Chassis_GetFeedback(ch, &fb);

                    DBG("[test4] cmd mode=%d en=%u tgt=%ld cmd=%ld w=%ld/%ld/%ld/%ld"
                        " sent=%lu busy=%lu\r\n",
                        (int)ch->mode, (unsigned)ch->enabled,
                        (long)ch->target_v_mmps, (long)ch->cmd_v_mmps,
                        (long)ch->wheel_cmd[0], (long)ch->wheel_cmd[1],
                        (long)ch->wheel_cmd[2], (long)ch->wheel_cmd[3],
                        (unsigned long)ch->stats.cmd_sent,
                        (unsigned long)ch->stats.cmd_busy);

                    DBG("[test4] fwd LF=%ld LR=%ld RF=%ld RR=%ld"
                        " cnt=%ld/%ld/%ld/%ld\r\n",
                        (long)fb.wheel_speed_mmps[0], (long)fb.wheel_speed_mmps[1],
                        (long)fb.wheel_speed_mmps[2], (long)fb.wheel_speed_mmps[3],
                        (long)fb.wheel_count[0], (long)fb.wheel_count[1],
                        (long)fb.wheel_count[2], (long)fb.wheel_count[3]);

                    if (bd != NULL)
                    {
                        DBG("[test4] bd txok=%lu txbusy=%lu rx=%lu ack=%lu"
                            " mall=%lu mspd=%lu pe=%lu up=%u/%u/%u"
                            " batt=%ld.%02ldV last='%s'\r\n",
                            (unsigned long)bd->stats.tx_ok,
                            (unsigned long)bd->stats.tx_busy,
                            (unsigned long)bd->stats.rx_frames,
                            (unsigned long)bd->stats.ack_frames,
                            (unsigned long)bd->stats.total_frames,
                            (unsigned long)bd->stats.speed_frames,
                            (unsigned long)bd->stats.parse_errors,
                            (unsigned)bd->upload_total,
                            (unsigned)bd->upload_delta,
                            (unsigned)bd->upload_speed,
                            bv100 / 100L, bv100 % 100L,
                            AT8236_GetLastResponse(bd));

                        /* 交叉校验: tsk 是底盘心跳(应随 5ms 节拍涨),
                           utx 是串口端口自己的"真正启动发送"计数。
                           若 sent 在涨而 txok 恒 0, 看这里是不是也在涨:
                               utx 涨、txok 0  -> 打印读到的与发送用的不是同一块内存
                               utx 也 0        -> 指令根本没进串口驱动 */
                        DBG("[test4] x tsk=%lu utx=%lu/%lu gs=%u ec=%08X\r\n",
                            (unsigned long)ch->stats.task_count,
                            (unsigned long)bd->uart.stats.tx_count,
                            (unsigned long)bd->uart.stats.tx_error,
                            (unsigned)huart2.gState,
                            (unsigned)huart2.ErrorCode);
                    }
                }
            }

            /* 车走完且铲斗已回到 135°, 才开始上下摆 */
            if (ChassisMotion_IsDone() && Bucket_IsDone())
            {
                if (!ChassisMotion_Succeeded())
                {
                    DBG("[test4] [FAIL] 前进未完成(超时/故障)\r\n");
                    s_t4_step = T4_FAIL;
                    break;
                }
                if (s_t4_bucket_ok == 0U)
                {
                    ChassisMotion_Stop();
                    DBG("[test4] [PASS] 前进 30cm 完成; 铲斗不可用, 跳过摆动, 已停止\r\n");
                    s_t4_step = T4_DONE;
                    break;
                }
                if (Bucket_SetAngle(T4_ANG_UP) != 0U)
                {
                    DBG("[test4] [FAIL] 铲斗无法动作(未 Arm?)\r\n");
                    s_t4_step = T4_FAIL;
                    break;
                }
                DBG("[test4] 前进 30cm 完成, 铲斗 %u -> %u deg\r\n",
                    (unsigned)T4_ANG_CENTER, (unsigned)T4_ANG_UP);
                s_t4_step = T4_BUCKET_UP;
            }
            break;
        }

        case T4_BUCKET_UP:
            if (Bucket_IsDone())
            {
                if (Bucket_SetAngle(T4_ANG_DOWN) != 0U)
                {
                    DBG("[test4] [FAIL] 铲斗无法向下摆动\r\n");
                    s_t4_step = T4_FAIL;
                    break;
                }
                DBG("[test4] 铲斗 %u -> %u deg (相对 %u deg 向下 %ld 度)\r\n",
                    (unsigned)T4_ANG_UP, (unsigned)T4_ANG_DOWN,
                    (unsigned)T4_ANG_CENTER, (long)T4_BUCKET_DEG);
                s_t4_step = T4_BUCKET_DOWN;
            }
            break;

        case T4_BUCKET_DOWN:
            if (Bucket_IsDone())
            {
                ChassisMotion_Stop();      /* 保险: 再下发一次停车 */
                DBG("[test4] [PASS] 完成: 前进 30cm + 铲斗 %u/%u/%u deg, 已停止\r\n",
                    (unsigned)T4_ANG_CENTER, (unsigned)T4_ANG_UP,
                    (unsigned)T4_ANG_DOWN);
                s_t4_step = T4_DONE;
            }
            break;

        case T4_FAIL:
            if (s_t4_fail_reported == 0U)
            {
                s_t4_fail_reported = 1U;
                T4_StopNow();
                DBG("[test4] 已停机\r\n");
            }
            break;

        case T4_DONE:
        default:
            break;
    }
}

/*==============================================================================
 * 自动动作序列镜像: 上电自动执行(车会跑, 铲斗会动!)
 *
 *   1) 前进 550 mm
 *   2) 铲斗向下 30°: 中位 -> 中位-30
 *   3) 再向上 60°  : 中位-30 -> 中位+30
 *   4) 原地左转 90°(逆时针, ChassisMotion_Turn 正角)
 *   5) 前进 1400 mm
 *
 * 安全设计:
 *   - 上电先 HOLD; MAll 反馈连续 500ms 新鲜(最多等 5s)后再等 2s 才动;
 *   - 每步都有超时与反馈新鲜度检查, 任一失败立即停车并打印原因, 不重试;
 *   - 运动中 USART1 收到任意字符(如 'X')立即停车;
 *   - 铲斗全程保持输出: 失败停在当前角度, 不 Disarm(避免掉斗).
 *============================================================================*/
#elif (seq_debug == 1)

#define SEQ_FB_WAIT_MS          5000U
#define SEQ_FB_FRESH_MS          500U
#define SEQ_FB_STABLE_MS         500U
#define SEQ_START_DELAY_MS      2000U
#define SEQ_BUCKET_SETTLE_MS     500U
#define SEQ_BUCKET_TMO_MS       2000U

/* 铲斗角度: 中位 BUCKET_ANG_ZERO, 本车 0~270°, 数值越大越"向上" */
#define SEQ_ANG_MID   ((uint16_t)BUCKET_ANG_ZERO)                   /* 中位 */
#define SEQ_ANG_DOWN  ((uint16_t)(BUCKET_ANG_ZERO - 30))            /* 向下 30 */
#define SEQ_ANG_UP    ((uint16_t)(BUCKET_ANG_ZERO + 30))            /* 从下位向上 60 */

#define SEQ_FWD1_MM             550.0f
#define SEQ_FWD2_MM            1400.0f
#define SEQ_SPEED_MMPS           60.0f
#define SEQ_TURN_DEG             90.0f
#define SEQ_TURN_DPS             45.0f

/* 超时 = 2s 启动余量 + 2 倍理论用时(与 bench 的定距护栏同口径) */
#define SEQ_FWD1_TMO_MS  (2000U + (2000U * 550U) / 60U)     /* ~20.3s */
#define SEQ_TURN_TMO_MS  (2000U + (2000U * 90U) / 45U)      /* 6s */
#define SEQ_FWD2_TMO_MS  (2000U + (2000U * 1400U) / 60U)    /* ~48.7s */

typedef enum
{
    SEQ_WAIT_FB = 0,   /* 等 MAll 反馈稳定 */
    SEQ_DELAY,         /* 起跑倒计时 */
    SEQ_MID,           /* 铲斗到中位 */
    SEQ_FWD1,          /* 前进 550mm */
    SEQ_DOWN,          /* 铲斗向下 30° */
    SEQ_UP,            /* 铲斗向上 60° */
    SEQ_TURN,          /* 左转 90° */
    SEQ_FWD2,          /* 前进 1400mm */
    SEQ_DONE,          /* 正常完成 */
    SEQ_FAIL           /* 失败, 已停车 */
} SeqStep_e;

static struct
{
    SeqStep_e step;
    uint32_t  step_ms;          /* 进入当前步骤的时刻 */
    uint32_t  wait_start_ms;    /* 等反馈的起点 */
    uint32_t  stable_since_ms;  /* 反馈连续新鲜的起点; 0 = 尚未稳定 */
    volatile uint8_t stop_req;  /* USART1 收到任意字符 */
} s_seq;

static void seq_stop(void)
{
    AT8236_Object *bd = App_GetBoard();

    ChassisMotion_Stop();
    DC_Motor_Enable(DC_MOTOR_FL, false);
    if (bd != NULL)
    {
        for (uint8_t i = 0U; i < 4U; i++)
        {
            if (AT8236_Stop(bd) == 0U) { break; }
        }
    }
}

static void seq_fail(const char *why)
{
    if ((s_seq.step == SEQ_FAIL) || (s_seq.step == SEQ_DONE)) { return; }
    seq_stop();
    s_seq.step = SEQ_FAIL;
    DBG("[seq] [FAIL] %s | 已停车, 不重试\r\n", why);
}

static void seq_uart_rx(UART_PortObject *port, uint8_t *data, uint16_t size)
{
    (void)port;
    (void)data;
    (void)size;
    s_seq.stop_req = 1U;
}

static uint8_t seq_start_straight(float mm, float speed, uint32_t tmo_ms)
{
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();
    AT8236_Object  *bd = App_GetBoard();

    if ((ch == NULL) || (bd == NULL)) { return 1U; }
    if (AT8236_HasFreshTotals(bd, HAL_GetTick(), SEQ_FB_FRESH_MS) == 0U) { return 2U; }
    DC_Motor_Enable(DC_MOTOR_FL, true);
    return ChassisMotion_MoveStraight(mm, speed, tmo_ms);
}

static uint8_t seq_start_turn(float deg, float dps, uint32_t tmo_ms)
{
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();
    AT8236_Object  *bd = App_GetBoard();

    if ((ch == NULL) || (bd == NULL)) { return 1U; }
    if (AT8236_HasFreshTotals(bd, HAL_GetTick(), SEQ_FB_FRESH_MS) == 0U) { return 2U; }
    DC_Motor_Enable(DC_MOTOR_FL, true);
    return ChassisMotion_Turn(deg, dps, tmo_ms);
}

static void Debug_Init(void)
{
    s_seq.step            = SEQ_WAIT_FB;
    s_seq.step_ms         = HAL_GetTick();
    s_seq.wait_start_ms   = s_seq.step_ms;
    s_seq.stable_since_ms = 0U;
    s_seq.stop_req        = 0U;

    /* 运动途中任意串口输入 = 停车; 本镜像不需要命令. */
    uart1_port.on_rx = seq_uart_rx;

    seq_stop();   /* 上电先 HOLD, 不输出任何轮速 */

    DBG("\r\n[seq] 自动动作序列镜像\r\n");
    DBG("[seq] 前进550mm -> 铲斗下30 -> 上60 -> 左转90 -> 前进1400mm\r\n");
    DBG("[seq] HOLD; 等 MAll 反馈连续 %ums 新鲜(最多 %ums), 再等 %ums 起跑\r\n",
        (unsigned)SEQ_FB_STABLE_MS, (unsigned)SEQ_FB_WAIT_MS,
        (unsigned)SEQ_START_DELAY_MS);
    DBG("[seq] 运动中向 USART1 发任意字符立即停车\r\n");
}

static void Debug_Run(uint32_t now)
{
    AT8236_Object *bd;
    uint8_t        ret;

    if (s_seq.stop_req != 0U)
    {
        seq_fail("USART1 收到停止字符");
        return;
    }

    switch (s_seq.step)
    {
        case SEQ_WAIT_FB:
        {
            bd = App_GetBoard();
            if ((bd != NULL) &&
                (AT8236_HasFreshTotals(bd, now, SEQ_FB_FRESH_MS) != 0U))
            {
                if (s_seq.stable_since_ms == 0U)
                {
                    s_seq.stable_since_ms = now + 1U;   /* +1 避免 0 当哨兵 */
                }
                else if ((now - s_seq.stable_since_ms) >= SEQ_FB_STABLE_MS)
                {
                    DBG("[seq] 反馈稳定, %ums 后起跑(铲斗先到中位)\r\n",
                        (unsigned)SEQ_START_DELAY_MS);
                    s_seq.step    = SEQ_DELAY;
                    s_seq.step_ms = now;
                }
            }
            else
            {
                s_seq.stable_since_ms = 0U;
            }

            if ((now - s_seq.wait_start_ms) >= SEQ_FB_WAIT_MS)
            {
                seq_fail("等 MAll 反馈超时(查 USART2/驱动板供电)");
            }
            break;
        }

        case SEQ_DELAY:
            if ((now - s_seq.step_ms) >= SEQ_START_DELAY_MS)
            {
                Bucket_Arm();   /* 非 Car4 必须先 Arm 才能 SetAngle */
                ret = Bucket_SetAngle(SEQ_ANG_MID);
                if (ret != 0U)
                {
                    DBG("[seq] Bucket_SetAngle ret=%u\r\n", (unsigned)ret);
                    seq_fail("铲斗到中位失败");
                    break;
                }
                DBG("[seq] 铲斗中位 %u deg\r\n", (unsigned)SEQ_ANG_MID);
                s_seq.step    = SEQ_MID;
                s_seq.step_ms = now;
            }
            break;

        case SEQ_MID:
            if (Bucket_IsDone() &&
                ((now - s_seq.step_ms) >= SEQ_BUCKET_SETTLE_MS))
            {
                ret = seq_start_straight(SEQ_FWD1_MM, SEQ_SPEED_MMPS,
                                         SEQ_FWD1_TMO_MS);
                if (ret != 0U)
                {
                    DBG("[seq] MoveStraight ret=%u\r\n", (unsigned)ret);
                    seq_fail("前进550mm启动失败");
                    break;
                }
                DBG("[seq] 前进 %ldmm @ %ldmm/s\r\n",
                    (long)SEQ_FWD1_MM, (long)SEQ_SPEED_MMPS);
                s_seq.step    = SEQ_FWD1;
                s_seq.step_ms = now;
            }
            else if ((now - s_seq.step_ms) >= SEQ_BUCKET_TMO_MS)
            {
                seq_fail("铲斗到中位超时");
            }
            break;

        case SEQ_FWD1:
            if (AT8236_HasFreshTotals(App_GetBoard(), now, SEQ_FB_FRESH_MS) == 0U)
            {
                seq_fail("前进550mm途中反馈过期");
                break;
            }
            if (ChassisMotion_IsDone())
            {
                ChassisMotionReport_t rep;

                ChassisMotion_GetReport(&rep);
                if (ChassisMotion_Succeeded() == false)
                {
                    DBG("[seq] 550mm 未达成: state=%d target=%ld achieved=%ld"
                        " err=%ld t=%lums\r\n",
                        (int)rep.state, (long)rep.target, (long)rep.achieved,
                        (long)rep.error, (unsigned long)rep.elapsed_ms);
                    seq_fail("前进550mm未达成");
                    break;
                }
                DBG("[seq] 前进550mm 完成 (%lums)\r\n",
                    (unsigned long)rep.elapsed_ms);

                ret = Bucket_SetAngle(SEQ_ANG_DOWN);
                if (ret != 0U)
                {
                    seq_fail("铲斗向下失败");
                    break;
                }
                DBG("[seq] 铲斗 %u -> %u deg (向下 30)\r\n",
                    (unsigned)SEQ_ANG_MID, (unsigned)SEQ_ANG_DOWN);
                s_seq.step    = SEQ_DOWN;
                s_seq.step_ms = now;
            }
            else if ((now - s_seq.step_ms) >= SEQ_FWD1_TMO_MS)
            {
                seq_fail("前进550mm超时");
            }
            break;

        case SEQ_DOWN:
            if (Bucket_IsDone() &&
                ((now - s_seq.step_ms) >= SEQ_BUCKET_SETTLE_MS))
            {
                ret = Bucket_SetAngle(SEQ_ANG_UP);
                if (ret != 0U)
                {
                    seq_fail("铲斗向上失败");
                    break;
                }
                DBG("[seq] 铲斗 %u -> %u deg (向上 60)\r\n",
                    (unsigned)SEQ_ANG_DOWN, (unsigned)SEQ_ANG_UP);
                s_seq.step    = SEQ_UP;
                s_seq.step_ms = now;
            }
            else if ((now - s_seq.step_ms) >= SEQ_BUCKET_TMO_MS)
            {
                seq_fail("铲斗向下超时");
            }
            break;

        case SEQ_UP:
            if (Bucket_IsDone() &&
                ((now - s_seq.step_ms) >= SEQ_BUCKET_SETTLE_MS))
            {
                ret = seq_start_turn(SEQ_TURN_DEG, SEQ_TURN_DPS,
                                     SEQ_TURN_TMO_MS);
                if (ret != 0U)
                {
                    DBG("[seq] Turn ret=%u\r\n", (unsigned)ret);
                    seq_fail("左转90°启动失败");
                    break;
                }
                DBG("[seq] 左转 %lddeg @ %lddeg/s\r\n",
                    (long)SEQ_TURN_DEG, (long)SEQ_TURN_DPS);
                s_seq.step    = SEQ_TURN;
                s_seq.step_ms = now;
            }
            else if ((now - s_seq.step_ms) >= SEQ_BUCKET_TMO_MS)
            {
                seq_fail("铲斗向上超时");
            }
            break;

        case SEQ_TURN:
            if (AT8236_HasFreshTotals(App_GetBoard(), now, SEQ_FB_FRESH_MS) == 0U)
            {
                seq_fail("左转90°途中反馈过期");
                break;
            }
            if (ChassisMotion_IsDone())
            {
                ChassisMotionReport_t rep;

                ChassisMotion_GetReport(&rep);
                if (ChassisMotion_Succeeded() == false)
                {
                    DBG("[seq] 左转 未达成: state=%d target=%ld achieved=%ld"
                        " err=%ld t=%lums\r\n",
                        (int)rep.state, (long)rep.target, (long)rep.achieved,
                        (long)rep.error, (unsigned long)rep.elapsed_ms);
                    seq_fail("左转90°未达成");
                    break;
                }
                DBG("[seq] 左转90° 完成 (%lums)\r\n",
                    (unsigned long)rep.elapsed_ms);

                ret = seq_start_straight(SEQ_FWD2_MM, SEQ_SPEED_MMPS,
                                         SEQ_FWD2_TMO_MS);
                if (ret != 0U)
                {
                    DBG("[seq] MoveStraight ret=%u\r\n", (unsigned)ret);
                    seq_fail("前进1400mm启动失败");
                    break;
                }
                DBG("[seq] 前进 %ldmm @ %ldmm/s\r\n",
                    (long)SEQ_FWD2_MM, (long)SEQ_SPEED_MMPS);
                s_seq.step    = SEQ_FWD2;
                s_seq.step_ms = now;
            }
            else if ((now - s_seq.step_ms) >= SEQ_TURN_TMO_MS)
            {
                seq_fail("左转90°超时");
            }
            break;

        case SEQ_FWD2:
            if (AT8236_HasFreshTotals(App_GetBoard(), now, SEQ_FB_FRESH_MS) == 0U)
            {
                seq_fail("前进1400mm途中反馈过期");
                break;
            }
            if (ChassisMotion_IsDone())
            {
                ChassisMotionReport_t rep;

                ChassisMotion_GetReport(&rep);
                if (ChassisMotion_Succeeded() == false)
                {
                    DBG("[seq] 1400mm 未达成: state=%d target=%ld achieved=%ld"
                        " err=%ld t=%lums\r\n",
                        (int)rep.state, (long)rep.target, (long)rep.achieved,
                        (long)rep.error, (unsigned long)rep.elapsed_ms);
                    seq_fail("前进1400mm未达成");
                    break;
                }
                seq_stop();
                s_seq.step = SEQ_DONE;
                DBG("[seq] [PASS] 序列完成: 550mm -> 铲斗%u/%u -> 左转90"
                    " -> 1400mm (%lums), 铲斗保持 %u deg\r\n",
                    (unsigned)SEQ_ANG_DOWN, (unsigned)SEQ_ANG_UP,
                    (unsigned long)rep.elapsed_ms,
                    (unsigned)Bucket_GetAngle());
            }
            else if ((now - s_seq.step_ms) >= SEQ_FWD2_TMO_MS)
            {
                seq_fail("前进1400mm超时");
            }
            break;

        case SEQ_DONE:
        case SEQ_FAIL:
        default:
            break;
    }
}

/*==============================================================================
 * 未选择任何层
 *============================================================================*/
#else

static void Debug_Init(void)
{
    DBG("[debug] 未打开任何分层检测(debug_config.h) | 执行器全部禁用\r\n");
}

static void Debug_Run(uint32_t now)
{
    if ((now - s_last_print_ms) >= 2000U)
    {
        s_last_print_ms = now;
        DBG("[debug] idle | 在 debug_config.h 打开任意一层开始台架调试\r\n");
    }
}

#endif

/*==============================================================================
 * 对外入口(debug.h)
 *============================================================================*/

void debug_init(void)
{
#if (DEBUG_VISION_ENABLE == 0)
    DBG("\r\n=== debug build ===\r\n");
#endif
    App_InitDrivers();      /* 与比赛固件共用同一套硬件初始化, 执行器保持禁用 */

#if (DEBUG_VISION_ENABLE == 1)
    /* 可视化装好后再初始化各层: 本版可视化独占 USART1, 不跑分层文本自检 */
    DebugVision_Init();
#else
    Debug_Init();
#endif
}

#if defined(BTDBG_ENC_PROBE) && (BTDBG_ENC_PROBE == 1)
#ifndef BTDBG_ENC_PROBE_SPEED
#define BTDBG_ENC_PROBE_SPEED   5.0f      /* 恒速转动的线速度 mm/s (上限 13.5) */
#endif

/* 手工十进制输出: AppLog_Printf 的 %u 会把一行拆成两段, VOFA+ 解析不了一行 */
static uint16_t enc_put_u32(char *b, uint32_t v)
{
    char    d[12];
    uint8_t k = 0u;
    uint8_t i;

    if (v == 0u) { b[0] = '0'; return 1u; }
    while (v > 0u) { d[k++] = (char)('0' + (v % 10u)); v /= 10u; }
    for (i = 0u; i < k; i++) { b[i] = d[k - 1u - i]; }
    return k;
}

static uint16_t enc_put_i32(char *b, int32_t v)
{
    if (v < 0) { b[0] = '-'; return (uint16_t)(1u + enc_put_u32(&b[1], (uint32_t)(-v))); }
    return enc_put_u32(b, (uint32_t)v);
}

/* e=累计计数 s=实测速度x100 m=电机rps x1000 r=TIM2原始CNT i=PA0/PA1电平 */
static void enc_probe_tick(uint32_t now_ms)
{
    static uint32_t s_next_ms = 0u;
    static uint8_t  s_started = 0u;
    char     b[72];
    uint16_t n = 0u;

    if (s_started == 0u)
    {
        s_started = 1u;
        (void)Lift_SetSpeedMmS(BTDBG_ENC_PROBE_SPEED);
    }

    if ((int32_t)(now_ms - s_next_ms) < 0) { return; }
    s_next_ms = now_ms + 20u;                      /* 50 Hz */

    b[n++] = 'e'; b[n++] = ':'; n += enc_put_u32(&b[n], (uint32_t)Lift_GetCount());
    b[n++] = ','; b[n++] = 's'; b[n++] = ':'; n += enc_put_i32(&b[n], (int32_t)(Lift_GetSpeedMmS() * 100.0f));
    b[n++] = ','; b[n++] = 'm'; b[n++] = ':'; n += enc_put_i32(&b[n], (int32_t)(Lift_GetObject()->motor.rps * 1000.0f));
    b[n++] = ','; b[n++] = 'r'; b[n++] = ':'; n += enc_put_u32(&b[n], (uint32_t)(TIM2->CNT & 0xFFFFu));
    b[n++] = ','; b[n++] = 'i'; b[n++] = ':'; n += enc_put_u32(&b[n], (uint32_t)(GPIOA->IDR & 0x3u));
    b[n++] = '\n';
    b[n]   = '\0';
    AppLog_Str(b);
}
#endif

void debug_run(void)
{
    /* 最先执行: 哪一层把主循环卡住, 这一行都会跟着消失 */
    debug_alive_tick(HAL_GetTick());

#if defined(BTDBG_PIN_SCAN) && (BTDBG_PIN_SCAN == 1)
    /* 【临时诊断】20 Hz 打印 GPIOA / GPIOB 的整端口输入电平(十六进制)。
     * 用途: 不知道编码器 A/B 到底接在哪两个脚时, 一边慢慢转电机轴,
     *       一边看哪个 bit 在跳 —— 跳的那个就是编码器引脚。
     * 正常固件不定义该宏, 本段不参与编译。 */
    {
        static uint32_t s_next_ms = 0u;
        uint32_t now_ms = HAL_GetTick();

        if ((int32_t)(now_ms - s_next_ms) >= 0)
        {
            static const char hex[] = "0123456789ABCDEF";
            char     b[32];
            uint16_t n = 0u;
            uint32_t idr[2];
            uint8_t  k;

            s_next_ms = now_ms + 50u;          /* 20 Hz */
            idr[0] = (uint32_t)GPIOA->IDR;
            idr[1] = (uint32_t)GPIOB->IDR;

            for (k = 0u; k < 2u; k++)
            {
                int8_t sh;
                b[n++] = (k == 0u) ? 'A' : 'B';
                b[n++] = ':';
                for (sh = 12; sh >= 0; sh -= 4)
                {
                    b[n++] = hex[(idr[k] >> sh) & 0xFu];
                }
                if (k == 0u) { b[n++] = ','; }
            }
            b[n++] = '\n';
            b[n]   = '\0';
            AppLog_Str(b);
        }
    }
#endif

#if defined(BTDBG_ENC_PROBE) && (BTDBG_ENC_PROBE == 1)
    enc_probe_tick(HAL_GetTick());
#endif

#if (DEBUG_VISION_ENABLE == 1)
    DebugVision_Loop();
#else
    Debug_Run(HAL_GetTick());
#endif
}

void Debug_ControlTick(void)
{
#if DBG_NEED_CHASSIS_TICK
    Chassis_Object *ch = (Chassis_Object *)App_GetChassis();

    if (ch != NULL)
    {
        /* 【安全铁律】Chassis_Task 必须无条件运行 —— 它是唯一把 hold / $spd:0
         * 真正落到驱动板的路径。曾经在"单轮测试"期间停掉它, 结果所有停止路径
         * (到位、mode=0、急停、超时)都只置了标志而没人发送, 车按最后速度一直跑.
         * 单轮 0x32 与底盘节拍共用同一条 $spd 指令, 后者会覆盖前者, 这是已知取舍. */
        Chassis_Task(ch, HAL_GetTick());
        ChassisMotion_Tick();
    }
#endif

    /* 升降模块的 PID 按 10ms 配置: 5ms 节拍下调一次 -> 实际 10ms */
    {
        static uint8_t div2;
        div2 ^= 1U;
        if (div2 != 0U)
        {
            Lift_Tick();
        }
    }

    Bucket_Tick();
    DC_Motor_Tick();

#if (DEBUG_VISION_ENABLE == 1)
    /* 控制环里只写快照, 不调用 btdbg(库只允许在主循环调用) */
    DebugVision_Snapshot();
#endif
}

#endif /* RUN_MODE != RUN_MATCH */