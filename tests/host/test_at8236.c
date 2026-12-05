/* Real at8236.c + drv_uart.c + chassis.c; only the HAL / IRQ boundary is stubbed. */
#include "at8236.h"
#include "chassis.h"
#include "chassis_motion.h"

#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);
static AT8236_Object s_board;
static Chassis_Object s_chassis;
static uint32_t s_primask;
static uint32_t s_tick = 1000U;
static int s_tx_calls;
static int s_rx_arm_calls;
static int s_format_calls;
static int s_format_preempt;
static void (*s_before_disable)(void);
static HAL_StatusTypeDef s_tx_status = HAL_OK;

uint32_t __get_PRIMASK(void) { return s_primask; }
void __disable_irq(void)
{
    if (s_primask == 0U && s_before_disable != NULL)
    {
        void (*hook)(void) = s_before_disable;
        s_before_disable = NULL;
        hook();  /* Model a higher-priority sender just before the mask takes effect. */
    }
    s_primask = 1U;
}
void __enable_irq(void) { s_primask = 0U; }
void __set_PRIMASK(uint32_t value) { s_primask = value; }
uint32_t HAL_GetTick(void) { return s_tick; }
void Error_Handler(void) { assert(!"unexpected Error_Handler"); }

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{
    assert(s_primask == 1U);  /* State check + HAL start must be one critical section. */
    s_tx_calls++;
    if (s_tx_status != HAL_OK) { return s_tx_status; }
    assert(uart->gState == HAL_UART_STATE_READY);
    uart->pTxBuffPtr = data;  /* Deliberately retain the pointer, as the real HAL does. */
    uart->TxXferSize = len;
    uart->gState = HAL_UART_STATE_BUSY_TX;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len, uint32_t timeout)
{ (void)uart; (void)data; (void)len; (void)timeout; return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{ (void)uart; (void)data; (void)len; s_rx_arm_calls++; return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{ (void)uart; (void)data; (void)len; s_rx_arm_calls++; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{ (void)uart; return HAL_OK; }
HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *uart)
{ return uart->RxEventType; }

static void interrupt_stop(void)
{
    assert(AT8236_Stop(&s_board) == AT8236_OK);
}

int __real_vsnprintf(char *buffer, size_t cap, const char *format, va_list ap);
int __wrap_vsnprintf(char *buffer, size_t cap, const char *format, va_list ap)
{
    int len;
    assert(s_primask == 0U);  /* Config formatting must not extend the IRQ-off window. */
    assert(buffer != s_board.tx_buffer);
    s_format_calls++;
    len = __real_vsnprintf(buffer, cap, format, ap);
    if (s_format_preempt != 0)
    {
        s_format_preempt = 0;
        interrupt_stop();    /* Preempt the main-loop config sender while it formats. */
    }
    return len;
}

static void complete(UART_HandleTypeDef *uart)
{
    uint32_t saved = s_primask;
    s_primask = 1U;
    uart->gState = HAL_UART_STATE_READY;
    HAL_UART_TxCpltCallback(uart);
    s_primask = saved;
}

static void reset_board(void)
{
    AT8236_Config_t cfg;
    memset(&s_board, 0, sizeof s_board);
    memset(&huart2, 0, sizeof huart2);
    huart2.gState = HAL_UART_STATE_READY;
    s_primask = 0U;
    s_tx_status = HAL_OK;
    s_before_disable = NULL;
    s_format_preempt = 0;
    AT8236_DefaultConfig(&cfg, &huart2, "host");
    assert(AT8236_Init(&s_board, &cfg) == AT8236_OK);
}

static void expect_frame(const char *expected)
{
    assert(huart2.pTxBuffPtr == (uint8_t *)s_board.tx_buffer);
    assert(huart2.TxXferSize == strlen(expected));
    assert(memcmp(huart2.pTxBuffPtr, expected, strlen(expected)) == 0);
    assert(s_board.tx_buffer[strlen(expected)] == '\0');
}

static void test_confirmed_chassis_baseline(void)
{
    Chassis_Config_t cfg;
    int before = s_tx_calls;
    reset_board();
    assert(s_tx_calls == before); /* Host config/init must not write board Flash. */
    assert(s_board.cfg.encoder_lines == 11U);
    assert(s_board.cfg.gear_ratio == 103U);
    assert(s_board.cfg.wheel_diameter_mm == 60.0f);
    Chassis_DefaultConfig(&cfg);
    assert(cfg.wheel_diameter_mm == s_board.cfg.wheel_diameter_mm);
    assert(cfg.counts_per_rev == 4532U); /* 11 x 4 x 103, not CGM's 100 ratio. */
}

static void test_wheel_diameter(void)
{
    static const struct { float value; const char *frame; } cases[] = {
        {1.0f, "$wdiameter:1.000#"}, {59.49f, "$wdiameter:59.490#"},
        {59.5f, "$wdiameter:59.500#"}, {60.0f, "$wdiameter:60.000#"},
        {999.5f, "$wdiameter:999.500#"}, {1000.0f, "$wdiameter:1000.000#"},
        {67.1234f, "$wdiameter:67.123#"}, {67.1236f, "$wdiameter:67.124#"},
        {1.0625f, "$wdiameter:1.063#"}, {99.9996f, "$wdiameter:100.000#"},
        {999.9994f, "$wdiameter:999.999#"}, {999.9996f, "$wdiameter:1000.000#"},
        {999.99945f, "$wdiameter:999.999#"}  /* Avoid float multiply/add double-rounding. */
    };
    int formats = s_format_calls;
    reset_board();
    for (size_t i = 0U; i < sizeof cases / sizeof cases[0]; i++)
    {
        assert(AT8236_ConfigWheelDiameter(&s_board, cases[i].value) == AT8236_OK);
        expect_frame(cases[i].frame);
        assert(s_board.cfg.wheel_diameter_mm == strtof(cases[i].frame + 11, NULL));
        complete(&huart2);
    }
    {
        int calls = s_tx_calls;
        assert(AT8236_ConfigWheelDiameter(&s_board, NAN) == AT8236_ERR_RANGE);
        assert(AT8236_ConfigWheelDiameter(&s_board, INFINITY) == AT8236_ERR_RANGE);
        assert(AT8236_ConfigWheelDiameter(&s_board, -INFINITY) == AT8236_ERR_RANGE);
        assert(AT8236_ConfigWheelDiameter(&s_board, -1.0f) == AT8236_ERR_RANGE);
        assert(AT8236_ConfigWheelDiameter(&s_board, 0.99f) == AT8236_ERR_RANGE);
        assert(AT8236_ConfigWheelDiameter(&s_board, 1000.1f) == AT8236_ERR_RANGE);
        assert(s_tx_calls == calls);
    }
    assert(s_format_calls == formats);
    assert(AT8236_ConfigWheelDiameter(&s_board, 12.3456f) == AT8236_OK);
    expect_frame("$wdiameter:12.346#");
    assert(AT8236_ConfigWheelDiameter(&s_board, 50.0f) == AT8236_ERR_BUSY);
    assert(s_board.cfg.wheel_diameter_mm == 12.346f);
    expect_frame("$wdiameter:12.346#");
    complete(&huart2);
}

static void test_pid_fixed(void)
{
    static const float invalid[] = { NAN, INFINITY, -INFINITY, -0.001f, 1000.001f };
    int formats = s_format_calls;
    int calls;
    float saved_kp;

    reset_board();
    assert(s_board.cfg.pid_kp == 0.8f);
    assert(s_board.cfg.pid_ki == 0.06f);
    assert(s_board.cfg.pid_kd == 0.5f);
    assert(AT8236_ConfigPID(&s_board, 0.8f, 0.06f, 0.5f) == AT8236_OK);
    expect_frame("$mpid:0.800,0.060,0.500#");
    complete(&huart2);
    assert(AT8236_ConfigPID(&s_board, 0.1234f, 1.0625f, 0.9996f) == AT8236_OK);
    expect_frame("$mpid:0.123,1.063,1.000#");
    assert(s_board.cfg.pid_kp == 0.123f);
    assert(s_board.cfg.pid_ki == 1.063f);
    assert(s_board.cfg.pid_kd == 1.0f);
    complete(&huart2);
    assert(AT8236_ConfigPID(&s_board, 0.0004f, 0.0006f, 999.9996f) == AT8236_OK);
    expect_frame("$mpid:0.000,0.001,1000.000#");
    complete(&huart2);
    assert(AT8236_ConfigPID(&s_board, nextafterf(1.0625f, 0.0f),
                            1.0625f, nextafterf(1.0625f, INFINITY)) == AT8236_OK);
    expect_frame("$mpid:1.062,1.063,1.063#");
    complete(&huart2);
    assert(AT8236_ConfigPID(&s_board, -0.0f, 1000.0f, 999.9994f) == AT8236_OK);
    expect_frame("$mpid:0.000,1000.000,999.999#");
    assert(s_board.cfg.pid_kp == 0.0f);
    assert(s_board.cfg.pid_ki == 1000.0f);
    assert(s_board.cfg.pid_kd == 999.999f);
    complete(&huart2);
    assert(AT8236_ConfigPID(&s_board, 1000.0f, 1000.0f, 1000.0f) == AT8236_OK);
    expect_frame("$mpid:1000.000,1000.000,1000.000#");
    saved_kp = s_board.cfg.pid_kp;
    assert(AT8236_ConfigPID(&s_board, 0.9f, 0.1f, 0.2f) == AT8236_ERR_BUSY);
    assert(s_board.cfg.pid_kp == saved_kp);
    expect_frame("$mpid:1000.000,1000.000,1000.000#");
    complete(&huart2);
    calls = s_tx_calls;
    for (size_t i = 0U; i < sizeof invalid / sizeof invalid[0]; i++)
    {
        assert(AT8236_ConfigPID(&s_board, invalid[i], 0.0f, 0.0f) == AT8236_ERR_RANGE);
        assert(AT8236_ConfigPID(&s_board, 0.0f, invalid[i], 0.0f) == AT8236_ERR_RANGE);
        assert(AT8236_ConfigPID(&s_board, 0.0f, 0.0f, invalid[i]) == AT8236_ERR_RANGE);
    }
    assert(s_tx_calls == calls);
    assert(s_board.cfg.pid_kp == saved_kp);
    assert(s_format_calls == formats);  /* Works even with float printf disabled. */
}

static void test_motion_frames(void)
{
    int calls = s_format_calls;
    reset_board();
    assert(AT8236_SetSpeed(&s_board, 0, 1, -1, 1000) == AT8236_OK);
    expect_frame("$spd:0,1,-1,1000#");
    complete(&huart2);
    assert(AT8236_SetSpeed(&s_board, INT16_MIN, INT16_MAX, -1001, 1001) == AT8236_OK);
    expect_frame("$spd:-1000,1000,-1000,1000#");
    assert(s_board.stats.sat_count == 4U);
    complete(&huart2);
    assert(AT8236_SetPwm(&s_board, 3600, -3600, INT16_MIN, INT16_MAX) == AT8236_OK);
    expect_frame("$pwm:3600,-3600,-3600,3600#");
    complete(&huart2);
    assert(AT8236_SetPwm(&s_board, -1, 0, 1, -3599) == AT8236_OK);
    expect_frame("$pwm:-1,0,1,-3599#");
    complete(&huart2);
    assert(AT8236_Stop(&s_board) == AT8236_OK);
    expect_frame("$spd:0,0,0,0#");
    assert(s_board.command_active == 0U);
    complete(&huart2);
    assert(AT8236_Coast(&s_board) == AT8236_OK);
    expect_frame("$pwm:0,0,0,0#");
    assert(s_board.command_is_pwm == 1U);
    assert(s_format_calls == calls);  /* Real running / stopping frames never printf. */
}

static void test_upload_frames(void)
{
    int calls = s_format_calls;
    reset_board();
    for (uint8_t bits = 0U; bits < 8U; bits++)
    {
        char expected[] = "$upload:0,0,0#";
        s_primask = bits & 1U;
        assert(AT8236_SetUpload(&s_board, bits & 1U, bits & 2U, bits & 4U) == AT8236_OK);
        expected[8] = (bits & 1U) ? '1' : '0';
        expected[10] = (bits & 2U) ? '1' : '0';
        expected[12] = (bits & 4U) ? '1' : '0';
        expect_frame(expected);
        assert(s_primask == (bits & 1U));
        assert(s_board.upload_total == (uint8_t)(expected[8] - '0'));
        assert(s_board.upload_delta == (uint8_t)(expected[10] - '0'));
        assert(s_board.upload_speed == (uint8_t)(expected[12] - '0'));
        complete(&huart2);
    }
    assert(s_format_calls == calls);
    s_primask = 0U;
}

static void test_board_config_frames(void)
{
    reset_board();
    assert(AT8236_ConfigMotorType(&s_board, s_board.cfg.motor_type) == AT8236_OK);
    expect_frame("$mtype:2#");
    complete(&huart2);
    assert(AT8236_ConfigEncoderLines(&s_board, s_board.cfg.encoder_lines) == AT8236_OK);
    expect_frame("$mline:11#");
    complete(&huart2);
    assert(AT8236_ConfigGearRatio(&s_board, s_board.cfg.gear_ratio) == AT8236_OK);
    expect_frame("$mphase:103#");
    complete(&huart2);
    assert(AT8236_ConfigDeadzone(&s_board, s_board.cfg.deadzone) == AT8236_OK);
    expect_frame("$deadzone:1600#");
}

static void test_busy_preserves_buffer(void)
{
    char before[AT8236_TX_BUFFER_SIZE];
    int calls;
    reset_board();
    assert(AT8236_SetSpeed(&s_board, 12, -34, 56, -78) == AT8236_OK);
    memcpy(before, s_board.tx_buffer, sizeof before);
    calls = s_tx_calls;
    assert(AT8236_ConfigWheelDiameter(&s_board, 60.0f) == AT8236_ERR_BUSY);
    assert(AT8236_ConfigPID(&s_board, 0.8f, 0.06f, 0.5f) == AT8236_ERR_BUSY);
    assert(AT8236_SetUpload(&s_board, 1U, 0U, 1U) == AT8236_ERR_BUSY);
    assert(AT8236_QueryFlash(&s_board) == AT8236_ERR_BUSY);
    assert(AT8236_Stop(&s_board) == AT8236_ERR_BUSY);
    assert(AT8236_Coast(&s_board) == AT8236_ERR_BUSY);
    assert(AT8236_SetSpeed(&s_board, 99, 88, 77, 66) == AT8236_ERR_BUSY);
    assert(memcmp(before, s_board.tx_buffer, sizeof before) == 0);
    expect_frame("$spd:12,-34,56,-78#");
    assert(s_tx_calls == calls);
    assert(s_board.command_active == 1U);
}

static void test_primask_and_failures(void)
{
    reset_board();
    for (uint32_t mask = 0U; mask <= 1U; mask++)
    {
        s_primask = mask;
        assert(AT8236_Stop(&s_board) == AT8236_OK);
        assert(s_primask == mask);
        assert(AT8236_Coast(&s_board) == AT8236_ERR_BUSY);
        assert(s_primask == mask);
        expect_frame("$spd:0,0,0,0#");
        complete(&huart2);
        s_tx_status = HAL_ERROR;
        assert(AT8236_Stop(&s_board) == AT8236_ERR_BUSY);
        assert(s_primask == mask);
        assert(huart2.gState == HAL_UART_STATE_READY);
        s_tx_status = HAL_BUSY;
        assert(AT8236_Coast(&s_board) == AT8236_ERR_BUSY);
        assert(s_primask == mask);
        s_tx_status = HAL_OK;
        assert(AT8236_SetPwm(&s_board, 1, 2, 3, 4) == AT8236_OK);
        expect_frame("$pwm:1,2,3,4#");
        assert(s_primask == mask);
        complete(&huart2);
    }
    s_primask = 0U;
}

static void test_preempted_config(void)
{
    reset_board();
    s_format_preempt = 1;
    assert(AT8236_ConfigDeadzone(&s_board, 1600U) == AT8236_ERR_BUSY);
    expect_frame("$spd:0,0,0,0#");
    assert(s_primask == 0U);
    complete(&huart2);
    s_before_disable = interrupt_stop;
    assert(AT8236_ConfigWheelDiameter(&s_board, 60.1234f) == AT8236_ERR_BUSY);
    expect_frame("$spd:0,0,0,0#");
    assert(s_board.cfg.wheel_diameter_mm == 60.0f);
    complete(&huart2);
    s_before_disable = interrupt_stop;
    assert(AT8236_ConfigPID(&s_board, 9.0f, 9.0f, 9.0f) == AT8236_ERR_BUSY);
    expect_frame("$spd:0,0,0,0#");
    assert(s_board.cfg.pid_kp == 0.8f);
    assert(s_primask == 0U);
    complete(&huart2);
    s_before_disable = interrupt_stop;
    assert(AT8236_SetPwm(&s_board, 100, 200, 300, 400) == AT8236_ERR_BUSY);
    expect_frame("$spd:0,0,0,0#");
    assert(s_primask == 0U);
}

static void test_uart_state_and_primask(void)
{
    static const HAL_UART_StateTypeDef states[] = {
        HAL_UART_STATE_RESET, HAL_UART_STATE_BUSY, HAL_UART_STATE_BUSY_TX,
        HAL_UART_STATE_BUSY_TX_RX, HAL_UART_STATE_TIMEOUT, HAL_UART_STATE_ERROR
    };
    uint8_t first[] = "first";
    uint8_t second[] = "second";
    reset_board();
    for (uint32_t mask = 0U; mask <= 1U; mask++)
    {
        int calls;
        s_primask = mask;
        assert(UART_Port_Send(&s_board.uart, first, sizeof first) == 0U);
        assert(s_primask == mask);
        calls = s_tx_calls;
        assert(UART_Port_Send(&s_board.uart, second, sizeof second) == 2U);
        assert(s_tx_calls == calls);
        assert(huart2.pTxBuffPtr == first);
        assert(s_primask == mask);
        complete(&huart2);
        for (size_t i = 0U; i < sizeof states / sizeof states[0]; i++)
        {
            char before[AT8236_TX_BUFFER_SIZE];
            memcpy(before, s_board.tx_buffer, sizeof before);
            huart2.gState = states[i];
            assert(UART_Port_TxBusy(&s_board.uart) == 1U);
            assert(UART_Port_Send(&s_board.uart, second, sizeof second) == 2U);
            assert(AT8236_Stop(&s_board) == AT8236_ERR_BUSY);
            assert(memcmp(before, s_board.tx_buffer, sizeof before) == 0);
            assert(s_tx_calls == calls);
            assert(s_primask == mask);
        }
        huart2.gState = HAL_UART_STATE_READY;
        assert(UART_Port_TxBusy(&s_board.uart) == 0U);
    }
    assert(UART_Port_Send(NULL, first, sizeof first) == 1U);
    assert(UART_Port_TxBusy(NULL) == 0U);
    s_primask = 0U;
}

static void test_uart1_ring_unchanged(void)
{
    uint8_t first[] = "abc";
    uint8_t second[] = "def";
    uint8_t *stage;
    memset(&huart1, 0, sizeof huart1);
    huart1.gState = HAL_UART_STATE_READY;
    Driver_UART1_Init();
    assert(UART_Port_Send(&uart1_port, first, 3U) == 0U);
    stage = huart1.pTxBuffPtr;
    assert(stage != first);
    assert(memcmp(stage, "abc", 3U) == 0);
    assert(UART_Port_Send(&uart1_port, second, 3U) == 0U);
    assert(memcmp(stage, "abc", 3U) == 0);
    complete(&huart1);
    assert(memcmp(huart1.pTxBuffPtr, "def", 3U) == 0);
    complete(&huart1);
    assert(s_primask == 0U);
}

static void feed(const char *text)
{
    size_t len = strlen(text);
    assert(len <= sizeof s_board.rx_buffer);
    memcpy(s_board.rx_buffer, text, len);
    HAL_UARTEx_RxEventCallback(&huart2, (uint16_t)len);
}

static void test_uart_error_discards_partial_frame(void)
{
    reset_board();
    feed("$MAll:12");
    assert(s_board.receiving != 0U);
    HAL_UART_ErrorCallback(&huart2);
    assert(s_board.receiving == 0U && s_board.frame_len == 0U);

    /* Bytes after a UART error must not complete the pre-error partial MAll. */
    feed("56,7,8,9#");
    assert(s_board.stats.total_frames == 0U);
    assert(!AT8236_HasFreshTotals(&s_board, s_tick, UINT32_MAX));

    /* A new '$' re-synchronizes the parser and a complete frame is accepted. */
    feed("$MAll:123456,7,8,9#");
    assert(s_board.stats.total_frames == 1U);
    assert(s_board.encoder_total[0] == 123456);
    assert(AT8236_HasFreshTotals(&s_board, s_tick, 0U));
}

static void test_dma_half_transfer_is_not_consumed_twice(void)
{
    static const char frame[] = "$MAll:11,22,33,44#";
    int arms;

    reset_board();
    arms = s_rx_arm_calls;
    memcpy(s_board.rx_buffer, frame, sizeof frame - 1U);

    /* HT: reception is still armed (RxState stays BUSY_RX in the real HAL).
       drv_uart must neither re-arm nor hand the bytes to the parser. */
    huart2.RxEventType = HAL_UART_RXEVENT_HT;
    HAL_UARTEx_RxEventCallback(&huart2, (uint16_t)(sizeof frame - 1U));
    assert(s_rx_arm_calls == arms);
    assert(s_board.stats.total_frames == 0U);

    /* The IDLE/TC event reports the same bytes from offset 0: consumed once,
       then RX is re-armed exactly once. */
    huart2.RxEventType = HAL_UART_RXEVENT_IDLE;
    HAL_UARTEx_RxEventCallback(&huart2, (uint16_t)(sizeof frame - 1U));
    assert(s_rx_arm_calls == arms + 1);
    assert(s_board.stats.total_frames == 1U);
    assert(s_board.encoder_total[0] == 11);
}

static void test_total_freshness(void)
{
    static const char *const invalid[] = {
        "$MAll:1,2,3#", "$MAll:1,2,3,4,5#", "$MAll:1,2,x,4#",
        "$MAll:2147483648,2,3,4#", "$MAll:-2147483649,2,3,4#",
        "$MAll:999999999999999999999999,2,3,4#"
    };
    uint32_t errors;

    reset_board();
    assert(s_board.last_total_rx_ms == 0U);
    assert(s_board.totals_valid == 0U);
    assert(!AT8236_HasFreshTotals(NULL, 0U, UINT32_MAX));
    assert(!AT8236_HasFreshTotals(&s_board, 0U, UINT32_MAX));
    feed("$mpid:0.8,0.06,0.5#OK$MSPD:1,2,3,4#$MTEP:1,2,3,4#");
    assert(!AT8236_HasFreshTotals(&s_board, s_tick, UINT32_MAX));
    s_tick = 0U;
    feed("$MAll:-2147483648,2147483647,3,4");
    assert(!AT8236_HasFreshTotals(&s_board, 0U, 0U));
    feed("#");
    assert(s_board.encoder_total[0] == INT32_MIN);
    assert(s_board.encoder_total[1] == INT32_MAX);
    assert(s_board.last_total_rx_ms == 0U);  /* Tick zero is valid, not a sentinel. */
    assert(AT8236_HasFreshTotals(&s_board, 0U, 0U));
    assert(AT8236_HasFreshTotals(&s_board, 100U, 100U));
    assert(!AT8236_HasFreshTotals(&s_board, 101U, 100U));
    s_tick = 100U;
    errors = s_board.stats.parse_errors;
    for (size_t i = 0U; i < sizeof invalid / sizeof invalid[0]; i++) { feed(invalid[i]); }
    feed("$upload:1,1,1#OK$MSPD:1,2,3,4#$MTEP:1,2,3,4#$Battery:7.4V#");
    assert(s_board.stats.parse_errors == errors + sizeof invalid / sizeof invalid[0]);
    assert(s_board.stats.total_frames == 1U);
    assert(s_board.last_total_rx_ms == 0U);
    assert(!AT8236_HasFreshTotals(&s_board, 101U, 100U));
    assert(AT8236_IsOnline(&s_board, 101U, 100U));
    s_tick = UINT32_MAX - 10U;
    feed("$MAll:5,6,7,8#");
    assert(AT8236_HasFreshTotals(&s_board, 5U, 16U));
    assert(!AT8236_HasFreshTotals(&s_board, 6U, 16U));
    s_primask = 1U;
    assert(AT8236_HasFreshTotals(&s_board, 5U, 16U));
    assert(s_primask == 1U);
    s_primask = 0U;
    s_board.initialized = 0U;
    assert(!AT8236_HasFreshTotals(&s_board, 5U, 16U));
    s_board.initialized = 1U;
    s_board.stats.total_frames = 0U;
    assert(!AT8236_HasFreshTotals(&s_board, 5U, 16U));
    s_tick = 1000U;
}

static void test_restart_invalidates_totals(void)
{
    uint32_t total_frames;
    uint32_t last;

    reset_board();
    feed("$MAll:11,22,33,44#");
    total_frames = s_board.stats.total_frames;
    last = s_board.last_total_rx_ms;
    assert(AT8236_SetUpload(&s_board, 1U, 1U, 1U) == AT8236_OK);
    complete(&huart2);
    assert(AT8236_SetSpeed(&s_board, 20, 20, 20, 20) == AT8236_OK);
    assert(AT8236_ConfigPID(&s_board, 0.8f, 0.06f, 0.5f) == AT8236_ERR_BUSY);
    assert(AT8236_ResetFactory(&s_board) == AT8236_ERR_BUSY);
    assert(AT8236_HasFreshTotals(&s_board, s_tick, 0U));
    assert(s_board.command_active && s_board.upload_total && s_board.upload_delta && s_board.upload_speed);
    complete(&huart2);
    s_tx_status = HAL_ERROR;
    assert(AT8236_ConfigPID(&s_board, 0.8f, 0.06f, 0.5f) == AT8236_ERR_BUSY);
    assert(AT8236_ResetFactory(&s_board) == AT8236_ERR_BUSY);
    assert(AT8236_HasFreshTotals(&s_board, s_tick, 0U));
    assert(s_board.command_active && s_board.upload_total);
    s_tx_status = HAL_OK;
    feed("$MAll:101,202,");
    s_primask = 1U;
    assert(AT8236_ConfigPID(&s_board, 0.8f, 0.06f, 0.5f) == AT8236_OK);
    assert(s_primask == 1U);
    s_primask = 0U;
    expect_frame("$mpid:0.800,0.060,0.500#");
    assert(s_board.stats.total_frames == total_frames);
    assert(s_board.last_total_rx_ms == last);
    assert(!AT8236_HasFreshTotals(&s_board, s_tick, UINT32_MAX));
    assert(!s_board.command_active && !s_board.upload_total && !s_board.upload_delta && !s_board.upload_speed);
    complete(&huart2);
    feed("303,404#$mpid:0.800,0.060,0.500#OK$MSPD:1,2,3,4#");
    assert(!AT8236_HasFreshTotals(&s_board, s_tick, UINT32_MAX));
    feed("$MAll:1,2,3,4#");
    assert(AT8236_HasFreshTotals(&s_board, s_tick, 0U));
    assert(AT8236_SetUpload(&s_board, 1U, 1U, 1U) == AT8236_OK);
    complete(&huart2);
    assert(AT8236_SetSpeed(&s_board, 20, 20, 20, 20) == AT8236_OK);
    complete(&huart2);
    total_frames = s_board.stats.total_frames;
    assert(AT8236_ResetFactory(&s_board) == AT8236_OK);
    expect_frame("$flash_reset#");
    assert(!AT8236_HasFreshTotals(&s_board, s_tick, UINT32_MAX));
    assert(s_board.stats.total_frames == total_frames);
    assert(!s_board.command_active && !s_board.upload_total && !s_board.upload_delta && !s_board.upload_speed);
    complete(&huart2);
    feed("$flash_reset#OK$MAll:1,2,3#");
    assert(!AT8236_HasFreshTotals(&s_board, s_tick, UINT32_MAX));
    feed("$MAll:7,8,9,10#");
    assert(AT8236_HasFreshTotals(&s_board, s_tick, 0U));
}

static void test_hold_busy_retry(void)
{
    Chassis_Config_t cfg;
    uint32_t before;
    reset_board();
    Chassis_DefaultConfig(&cfg);
    memset(&s_chassis, 0, sizeof s_chassis);
    assert(Chassis_Init(&s_chassis, &cfg, Chassis_GetAT8236Ops(), &s_board) == CHASSIS_OK);
    complete(&huart2);
    assert(AT8236_SetSpeed(&s_board, 100, -100, 100, -100) == AT8236_OK);
    before = s_board.stats.tx_ok;
    assert(Chassis_Hold(&s_chassis) == CHASSIS_OK);
    assert(s_board.stats.tx_ok == before);  /* Hold only requests; no main-loop TX. */
    Chassis_Task(&s_chassis, 1005U);
    assert(s_chassis.hold_pending == 1U);
    assert(s_chassis.stats.cmd_busy == 1U);
    expect_frame("$spd:100,-100,100,-100#");
    complete(&huart2);
    Chassis_Task(&s_chassis, 1010U);  /* Next 5ms tick retries without waiting a command period. */
    assert(s_chassis.hold_pending == 0U);
    expect_frame("$spd:0,0,0,0#");
    assert(s_chassis.mode == CHASSIS_MODE_HOLD);
    complete(&huart2);
    Chassis_SetEnabled(&s_chassis, 0U);
    Chassis_Task(&s_chassis, 1015U);
    complete(&huart2);
    before = s_board.stats.tx_ok;
    Chassis_Task(&s_chassis, 1015U + cfg.command_period_ms);
    assert(s_board.stats.tx_ok == before + 1U);  /* Disabled HOLD still resends zero. */
    expect_frame("$spd:0,0,0,0#");
}

static void test_motion_stop_restores_primask(void)
{
    Chassis_Config_t cfg;
    reset_board();
    Chassis_DefaultConfig(&cfg);
    memset(&s_chassis, 0, sizeof s_chassis);
    assert(Chassis_Init(&s_chassis, &cfg, Chassis_GetAT8236Ops(), &s_board) == CHASSIS_OK);
    complete(&huart2);
    ChassisMotion_Bind(&s_chassis);
    for (uint32_t mask = 0U; mask <= 1U; mask++)
    {
        int calls = s_tx_calls;
        assert(ChassisMotion_MoveStraight(100.0f, 50.0f, 1000U) == 0U);
        s_primask = mask;
        ChassisMotion_Stop();
        assert(s_primask == mask);
        assert(ChassisMotion_GetState() == CMOTION_DONE);
        assert(s_chassis.mode == CHASSIS_MODE_STOPPING);
        ChassisMotion_Hold();
        assert(s_primask == mask);
        assert(ChassisMotion_GetState() == CMOTION_IDLE);
        assert(s_chassis.mode == CHASSIS_MODE_HOLD);
        assert(s_chassis.hold_pending == 1U);
        assert(s_tx_calls == calls);
        s_primask = 0U;
    }
}

static char s_text_lines[16][AT8236_FRAME_MAX];
static unsigned s_text_count;

static void capture_text(void *ctx, const char *line)
{
    assert(ctx == &s_board);
    assert(s_text_count < 16U);
    assert(strlen(line) < AT8236_FRAME_MAX);
    strcpy(s_text_lines[s_text_count++], line);
}

static void test_read_flash_plain_text(void)
{
    /* Actual 1.7.3 Type-C transcript: RX2 may or may not return this format.
     * Feed byte-by-byte to split every field and CRLF across RX callbacks. */
    static const char transcript[] =
        "read_flash:OK!\r\nMotor_Version:1.7.3\r\nMotor_type:1\r\n"
        "Dead_Zone:1600\r\nPulse_Line:11\r\nPulse_Phase:30\r\n"
        "wheel_diameter:67.000\r\nP:0.800\t I:0.060\t \r\nD:0.500\r\n";
    reset_board();
    feed("ignored:without hook\r\n");
    assert(s_board.stats.text_lines == 0U);
    s_board.response_ctx = &s_board;
    s_board.on_text_line = capture_text;
    s_text_count = 0U;
    for (size_t i = 0U; i < sizeof transcript - 1U; ++i)
    {
        char chunk[2] = {transcript[i], '\0'};
        feed(chunk);
    }
    assert(s_text_count == 9U);
    assert(strcmp(s_text_lines[0], "read_flash:OK!") == 0);
    assert(strcmp(s_text_lines[1], "Motor_Version:1.7.3") == 0);
    assert(strcmp(s_text_lines[5], "Pulse_Phase:30") == 0);
    assert(strcmp(s_text_lines[7], "P:0.800\t I:0.060\t ") == 0);
    assert(strcmp(s_text_lines[8], "D:0.500") == 0);
    assert(s_board.stats.rx_frames == 0U && s_board.stats.ack_frames == 0U);
    assert(!s_board.totals_valid && !s_board.command_active);
    assert(s_board.last_response[0] == '\0');

    /* Multi-line burst, independent CR/LF, framed telemetry not duplicated. */
    feed("\r\n$MAll:1,2,3,4#Motor_type:1\nDead_Zone:1600\rD:0.500\n");
    assert(s_text_count == 12U && s_board.stats.total_frames == 1U);
    assert(strcmp(s_text_lines[9], "Motor_type:1") == 0);
    assert(strcmp(s_text_lines[10], "Dead_Zone:1600") == 0);
    assert(strcmp(s_text_lines[11], "D:0.500") == 0);
    assert(s_board.stats.ack_frames == 0U);
    assert(AT8236_HasFreshTotals(&s_board, s_tick, 0U));
    feed("MAll:99,99,99,99\n"); /* Unframed text must not alter feedback. */
    assert(s_board.encoder_total[0] == 1);
    assert(s_board.stats.total_frames == 1U);
}

static void test_text_line_recovery(void)
{
    char long_line[AT8236_FRAME_MAX + 5U];
    reset_board();
    s_board.response_ctx = &s_board;
    s_board.on_text_line = capture_text;
    s_text_count = 0U;
    memset(long_line, 'A', sizeof long_line - 2U);
    long_line[sizeof long_line - 2U] = '\n';
    long_line[sizeof long_line - 1U] = '\0';
    feed(long_line);
    assert(s_text_count == 0U && s_board.stats.text_overflow == 1U);
    feed("valid\r\n");
    assert(s_text_count == 1U && strcmp(s_text_lines[0], "valid") == 0);
    feed("Motor_type:");
    HAL_UART_ErrorCallback(&huart2);
    feed("1\r\nvalid after error\n");
    assert(s_text_count == 2U);
    assert(strcmp(s_text_lines[1], "valid after error") == 0);
    feed("partial$read_flash#OK\r\n");
    assert(s_text_count == 3U && strcmp(s_text_lines[2], "OK") == 0);
    assert(s_board.stats.ack_frames == 1U);
    feed("bad\001line\nvalid after noise\n");
    assert(s_text_count == 4U);
    assert(strcmp(s_text_lines[3], "valid after noise") == 0);
}

int main(void)
{
    test_confirmed_chassis_baseline();
    test_read_flash_plain_text();
    test_text_line_recovery();
    test_wheel_diameter();
    test_pid_fixed();
    test_motion_frames();
    test_uart_error_discards_partial_frame();
    test_dma_half_transfer_is_not_consumed_twice();
    test_total_freshness();
    test_restart_invalidates_totals();
    test_upload_frames();
    test_board_config_frames();
    test_busy_preserves_buffer();
    test_primask_and_failures();
    test_preempted_config();
    test_uart_state_and_primask();
    test_uart1_ring_unchanged();
    test_hold_busy_retry();
    test_motion_stop_restores_primask();
    puts("ALL PASS: real AT8236/UART/chassis/motion (20 test groups; confirmed 11/103/60mm baseline/read-only replies/plain text/resync/fixed-point/freshness/restart/RX-error-resync/DMA-HT/integer frames/busy/preemption/PRIMASK/HOLD retry)");
    return 0;
}
