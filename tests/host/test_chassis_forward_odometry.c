/*
 * Forward odometry regression for the Example_Car AT8236 direction setup.
 * After mtype=2, forward rotation produces negative raw deltas on all four
 * channels (2026-12-05 confirmation). This does not verify the board PID loop.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "chassis.h"
#include "app_config.h"

#if CHASSIS_FEEDBACK_INVERT_MASK != 0x0FU
#error "mtype=2 forward raw deltas are negative; invert all four feedback channels"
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
    float yaw_1x;
    float yaw_2x;
    uint8_t i;

    Chassis_DefaultConfig(&config);
    config.feedback_invert_mask = CHASSIS_FEEDBACK_INVERT_MASK;
    assert(Chassis_Init(&chassis, &config, &ops, NULL) == CHASSIS_OK);

    /* test_get_feedback returns 1 for valid feedback. */
    for (i = 0U; i < CHASSIS_MOTOR_NUM; i++)
    {
        s_feedback.wheel_count[i] = 0;
    }
    Chassis_Task(&chassis, 10U); /* Establish encoder baseline. */

    for (i = 0U; i < CHASSIS_MOTOR_NUM; i++)
    {
        s_feedback.wheel_count[i] = -1000;
    }
    Chassis_Task(&chassis, 20U);
    Chassis_GetOdometry(&chassis, &odometry);

    assert(odometry.x_mm > 0.0f);
    assert(odometry.x_mm > 35.0f && odometry.x_mm < 45.0f);
    assert(odometry.y_mm > -0.01f && odometry.y_mm < 0.01f);

    /* YAW_SCALE 只缩放航向: 同一组左右差速计数, K=2.0 应得到 2 倍 yaw,
       前进距离不受影响(轮速差速指令仍按物理轮距换算). */
    for (i = 0U; i < CHASSIS_MOTOR_NUM; i++) { s_feedback.wheel_count[i] = 0; }
    Chassis_Task(&chassis, 30U);
    Chassis_ResetOdometry(&chassis);   /* last_count 同步为 0 */

    for (i = 0U; i < 2U; i++) { s_feedback.wheel_count[i] = -1000; }
    for (i = 2U; i < CHASSIS_MOTOR_NUM; i++) { s_feedback.wheel_count[i] = 1000; }
    Chassis_Task(&chassis, 40U);
    Chassis_GetOdometry(&chassis, &odometry);
    yaw_1x = odometry.yaw_deg;
    assert(fabsf(yaw_1x) > 0.1f);

    for (i = 0U; i < CHASSIS_MOTOR_NUM; i++) { s_feedback.wheel_count[i] = 0; }
    Chassis_Task(&chassis, 50U);
    Chassis_ResetOdometry(&chassis);   /* last_count 归零 */
    Chassis_SetYawScale(&chassis, 2.0f);

    for (i = 0U; i < 2U; i++) { s_feedback.wheel_count[i] = -1000; }
    for (i = 2U; i < CHASSIS_MOTOR_NUM; i++) { s_feedback.wheel_count[i] = 1000; }
    Chassis_Task(&chassis, 60U);
    Chassis_GetOdometry(&chassis, &odometry);
    yaw_2x = odometry.yaw_deg;

    assert(fabsf((yaw_2x / yaw_1x) - 2.0f) < 0.01f);

    printf("ALL PASS: forward negative raw counts produce positive chassis odometry\n");
    return 0;
}
