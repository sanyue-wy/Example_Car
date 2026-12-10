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
#if (bench_debug == 1)
#include "debug_bench.h"
static uint8_t s_bench_ready;
#endif
#if (DEBUG_VISION_ENABLE == 1)
#include "debug_vision.h"
#endif

/* Standalone driver test firmware uses debug_driver.c; avoid linking the app-level dispatcher. */
#if (RUN_MODE != RUN_MATCH) && !DEBUG_DRIVER_LAYER

#include "app.h"
#include "app_config.h"
#include "app_log.h"
#include "chassis.h"
#include "chassis_motion.h"
#include "lift.h"
#include "bucket.h"
#include "dc_motor.h"
#include "drv_encoder.h"
#include "drv_uart.h"
#include "drv_tim.h"
#include "at8236.h"
#include "usart.h"
#include "uart_config.h"
#include "main.h"

/*
 *==============================================================================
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
#if (bench_debug == 1) || (DEBUG_VISION_ENABLE == 1)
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
/* 蓝牙可视化独占 USART1; 文本调试入口不参与此构建。 */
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
 * 保留的日常点检控制台优先于电机专项测试。
 *============================================================================*/
#elif (bench_debug == 1)

#define Debug_Init DebugBench_Init
#define Debug_Run DebugBench_Run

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
#if (bench_debug == 1)
    App_InitDriversBegin(); /* 在 debug_run 中推进反馈等待, 不阻塞前台 */
#else
    App_InitDrivers();
#endif

#if (bench_debug == 1)
    /* 台架控制台在 App_InitDriversPoll 完成后初始化。 */
#elif (DEBUG_VISION_ENABLE == 1)
    /* 蓝牙服务独占 USART1 文本通道。 */
    DebugVision_Init();
#else
    Debug_Init();
#endif
}


void debug_run(void)
{
    /* 最先执行: 哪一层把主循环卡住, 这一行都会跟着消失 */
    debug_alive_tick(HAL_GetTick());

#if (bench_debug == 1)
    if (!s_bench_ready)
    {
        if (!App_InitDriversPoll()) { return; }
        DebugBench_Init();
        s_bench_ready = 1U;
    }
#endif


#if (DEBUG_VISION_ENABLE == 1)
    DebugVision_Loop();
#else
    Debug_Run(HAL_GetTick());
#endif
}

void Debug_ControlTick(void)
{
#if (bench_debug == 1)
    DebugBench_ControlTick(HAL_GetTick());
#endif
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