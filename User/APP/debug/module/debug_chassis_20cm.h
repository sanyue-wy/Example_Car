#ifndef DEBUG_CHASSIS_20CM_H
#define DEBUG_CHASSIS_20CM_H

#include <stdint.h>

typedef enum {
    D20_WAIT_FEEDBACK = 0,
    D20_STABLE,
    D20_ARMED,       /* 等外部启动命令(串口 'G'); 不自动开跑 */
    D20_COUNTDOWN,
    D20_RUNNING,
    D20_DONE,
    D20_ABORTED
} Debug20_State;

typedef enum {
    D20_FAIL_NONE = 0,
    D20_FAIL_FEEDBACK_TIMEOUT,
    D20_FAIL_FEEDBACK_STALE,
    D20_FAIL_NO_PROGRESS,
    D20_FAIL_MOTION_TIMEOUT,
    D20_FAIL_ESTOP,
    D20_FAIL_START,
    D20_FAIL_HARDWARE_KEY_NOT_CONFIGURED
} Debug20_Failure;

#define D20_ENCODER_COUNT 4U

typedef struct {
    uint8_t (*feedback_fresh)(void *ctx, uint32_t now_ms);
    void (*feedback_counters)(void *ctx, int32_t counters[D20_ENCODER_COUNT]);
    uint8_t (*estop_active)(void *ctx);
    uint8_t (*motion_state)(void *ctx); /* 0=RUN, 2=DONE, other=failed */
    int32_t (*distance_mm)(void *ctx);
    uint8_t (*start_motion)(void *ctx, float distance_mm, float speed_mmps, uint32_t timeout_ms);
    void (*hold)(void *ctx);
    uint8_t (*start_requested)(void *ctx); /* NULL = 保持旧的自动倒计时行为 */
    void *ctx;
} Debug20_IO;

typedef struct {
    Debug20_State state;
    Debug20_Failure failure;
    uint32_t state_since_ms;
    uint32_t wait_started_ms;
    uint32_t last_progress_ms;
    uint32_t last_forward_progress_ms;
    int32_t best_distance_mm;
    int32_t last_counters[D20_ENCODER_COUNT];
    uint32_t started_ms;
    uint8_t started;
    float target_mm;      /* 目标距离(有符号): 正=前进 */
    float speed_mmps;     /* 目标速度绝对值 */
} Debug20;

void Debug20_Init(Debug20 *d, uint32_t now_ms);

/**
 * @brief  设定目标距离与速度(必须在启动前调用)
 * @retval 0 = 已接受; 非 0 = 超出自检允许范围, 保持原值
 * @note   允许范围是台架自检的护栏, 不是底盘能力上限:
 *         距离 |mm| <= 300, 速度 10..100 mm/s
 */
uint8_t Debug20_SetTarget(Debug20 *d, float distance_mm, float speed_mmps);

void Debug20_Tick(Debug20 *d, uint32_t now_ms, const Debug20_IO *io);

#endif
