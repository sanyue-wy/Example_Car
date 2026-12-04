/* Real at8236.c + drv_uart.c + chassis.c; only the HAL / IRQ boundary is stubbed. */
#include "at8236.h"
#include "chassis.h"
#include "chassis_motion.h"

#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
static AT8236_Object s_board;
static Chassis_Object s_chassis;
static uint32_t s_primask;
static uint32_t s_tick = 1000U;
static int s_tx_calls;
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
{ (void)uart; (void)data; (void)len; return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{ (void)uart; (void)data; (void)len; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{ (void)uart; return HAL_OK; }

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

static void test_wheel_diameter(void)
{
    static const struct { float value; const char *frame; } cases[] = {
        {1.0f, "$wdiameter:1#"}, {59.49f, "$wdiameter:59#"},
        {59.5f, "$wdiameter:60#"}, {60.0f, "$wdiameter:60#"},
        {999.5f, "$wdiameter:1000#"}, {1000.0f, "$wdiameter:1000#"}
    };
    reset_board();
    for (size_t i = 0U; i < sizeof cases / sizeof cases[0]; i++)
    {
        assert(AT8236_ConfigWheelDiameter(&s_board, cases[i].value) == AT8236_OK);
        expect_frame(cases[i].frame);
        complete(&huart2);
    }
    {
        int calls = s_tx_calls;
        assert(AT8236_ConfigWheelDiameter(&s_board, NAN) == AT8236_ERR_RANGE);
        assert(AT8236_ConfigWheelDiameter(&s_board, INFINITY) == AT8236_ERR_RANGE);
        assert(AT8236_ConfigWheelDiameter(&s_board, -1.0f) == AT8236_ERR_RANGE);
        assert(AT8236_ConfigWheelDiameter(&s_board, 0.99f) == AT8236_ERR_RANGE);
        assert(AT8236_ConfigWheelDiameter(&s_board, 1000.1f) == AT8236_ERR_RANGE);
        assert(s_tx_calls == calls);
    }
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
    assert(AT8236_ConfigWheelDiameter(&s_board, 60.0f) == AT8236_ERR_BUSY);
    expect_frame("$spd:0,0,0,0#");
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

int main(void)
{
    test_wheel_diameter();
    test_motion_frames();
    test_upload_frames();
    test_board_config_frames();
    test_busy_preserves_buffer();
    test_primask_and_failures();
    test_preempted_config();
    test_uart_state_and_primask();
    test_uart1_ring_unchanged();
    test_hold_busy_retry();
    test_motion_stop_restores_primask();
    puts("ALL PASS: real AT8236/UART/chassis/motion (11 test groups; integer frames/busy/preemption/PRIMASK/HOLD retry)");
    return 0;
}
