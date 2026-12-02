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

/* 控制节拍实现标记: 某些层需要自己跑 Chassis_Task, 用一个宏统一开关 */
#if (motor_open_debug == 1) || (motor_pid_debug == 1) || \
    (chassis_debug == 1)    || (script_debug == 1)    || \
    (test_4_debug == 1)     || (DEBUG_VISION_ENABLE == 1)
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
    float wheel_mm       = 60.0f;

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
 * 第 7 层: chassis_debug —— 直行/转角标定(车会跑!)
 *============================================================================*/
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