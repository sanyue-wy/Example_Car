/*
 * Forward odometry regression for the Example_Car AT8236 direction setup.
 * Bench push (2026-12-06): forward raw deltas are M1 positive and M2/M3/M4
 * negative. With logical map {FL=M4, RL=M3, FR=M1, RR=M2}, FL/RL/RR are
 * inverted (mask 0x0B). This does not verify the board PID loop.
 */
#include <assert.h>
#include <stdio.h>

#include "chassis.h"
#include "app_config.h"

#if CHASSIS_FEEDBACK_INVERT_MASK != 0x0BU
#error "bench-push forward raw deltas: M1 positive, M2/M3/M4 negative; invert logical FL/RL/RR (0x0B)"
#endif

static Chassis_Feedback_t s_feedback;

static uint8_t test_set_wheels(void *ctx, const float wheel_mmps[CHASSIS_MOTOR_NUM])
{
    (void)ctx;
    (void)wheel_mmps;
    return 0U;
}

static uint8_t test_hold(void *ctx)
{
    (void)ctx;
    return 0U;
}

static uint8_t test_coast(void *ctx)
{
    (void)ctx;
    return 0U;
}

static uint8_t test_get_feedback(void *ctx, Chassis_Feedback_t *feedback)
{
    (void)ctx;
    *feedback = s_feedback;
    return 1U;
}

int main(void)
{
    static const Chassis_MotorOps_t ops = {
        test_set_wheels,
        test_hold,
        test_coast,
        test_get_feedback
    };
    Chassis_Object chassis;
    Chassis_Config_t config;
    Chassis_Odometry_t odometry;
    uint8_t i;

    Chassis_DefaultConfig(&config);
    {
        static const uint8_t wheel_map[CHASSIS_MOTOR_NUM] = CHASSIS_WHEEL_MAP;
        for (i = 0U; i < CHASSIS_MOTOR_NUM; i++)
        {
            config.wheel_map[i] = wheel_map[i];
        }
    }
    config.feedback_invert_mask = CHASSIS_FEEDBACK_INVERT_MASK;
    assert(Chassis_Init(&chassis, &config, &ops, NULL) == CHASSIS_OK);

    /* test_get_feedback returns 1 for valid feedback. */
    for (i = 0U; i < CHASSIS_MOTOR_NUM; i++)
    {
        s_feedback.wheel_count[i] = 0;
    }
    Chassis_Task(&chassis, 10U); /* Establish encoder baseline. */

    /* Physical M1..M4 while pushing forward: +, -, -, -. */
    s_feedback.wheel_count[0] = 1000;
    s_feedback.wheel_count[1] = -1000;
    s_feedback.wheel_count[2] = -1000;
    s_feedback.wheel_count[3] = -1000;
    Chassis_Task(&chassis, 20U);
    Chassis_GetOdometry(&chassis, &odometry);

    assert(odometry.x_mm > 0.0f);
    /* 1000 / 3960 圈 × π × 80mm ≈ 63.5mm */
    assert(odometry.x_mm > 61.0f && odometry.x_mm < 66.0f);
    assert(odometry.y_mm > -0.01f && odometry.y_mm < 0.01f);

    printf("ALL PASS: new-board mixed raw counts produce positive chassis odometry\n");
    return 0;
}
