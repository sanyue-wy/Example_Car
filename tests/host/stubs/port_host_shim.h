/*
 * port_host_shim.h - 宿主桩测试用的最小平台 shim
 *
 * 仅提供 port_example_car.c 在 "PORT_HOST_TEST" 编译分支下引用的类型/宏/函数;
 * 生产编译不使用本文件 (生产走真实 app.h / chassis_motion.h / ...).
 */
#ifndef PORT_HOST_SHIM_H
#define PORT_HOST_SHIM_H

#include <stdint.h>
#include <stdbool.h>

/* ---- 常量 (镜像真实头) ---- */
#define CHASSIS_MOTOR_NUM   4
#define AT8236_MOTOR_NUM    4
#define CHASSIS_WHEEL_MAP   { 3U, 2U, 0U, 1U }
#define CHASSIS_INVERT_MASK 0x04U

/* ---- HAL ---- */
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t value);

/* ---- USART1 端口对象 (镜像 drv_uart.h 的 on_rx 契约) ---- */
struct UART_PortObject;
typedef struct UART_PortObject UART_PortObject;
struct UART_PortObject
{
    void (*on_rx)(struct UART_PortObject *port, uint8_t *data, uint16_t size);
};
extern UART_PortObject uart1_port;

/* ---- 业务层 ---- */
typedef struct AT8236_Object
{
    UART_PortObject uart;
    uint32_t last_total_rx_ms;
} AT8236_Object;
#define AT8236_ERR_BUSY 3u
typedef struct Chassis_Object
{
    volatile uint8_t hold_pending;
    volatile uint8_t coast_pending;
    volatile uint8_t external_control;
    uint8_t enabled;
} Chassis_Object;
void Chassis_SetExternalControl(Chassis_Object *chassis, uint8_t enabled);
void Chassis_SetLimits(Chassis_Object *chassis, float max_linear_mmps,
                       float max_angular_dps);
uint8_t Chassis_BrakeAndCoast(Chassis_Object *chassis);

/* 镜像 app_config.h 中定距/转向用到的编译期常量 */
#define CHASSIS_ACC_DPS2        360.0f
#define CHASSIS_ANG_TOL_DEG     1.5f
#define HEADING_HOLD_MAX_DPS    30.0f
uint8_t AT8236_HasFreshTotals(const AT8236_Object *dev, uint32_t now, uint32_t timeout);
const Chassis_Object *App_GetChassis(void);
uint8_t UART_Port_TxBusy(UART_PortObject *port);
uint8_t AT8236_IsOnline(const AT8236_Object *dev, uint32_t now, uint32_t timeout);

struct AT8236_Object *App_GetBoard(void);
uint8_t AT8236_SetSpeedArray(struct AT8236_Object *dev, const int16_t *speed);
uint8_t AT8236_SetPwmArray(struct AT8236_Object *dev, const int16_t *pwm);
uint8_t AT8236_Stop(struct AT8236_Object *dev);
int32_t AT8236_GetEncoderTotal(const struct AT8236_Object *dev, uint8_t index);
uint8_t AT8236_ConfigPID(struct AT8236_Object *dev, float kp, float ki, float kd);
uint8_t AT8236_SetUpload(struct AT8236_Object *dev, uint8_t enc_total,
                         uint8_t enc_delta, uint8_t speed);

enum { CMOTION_IDLE = 0, CMOTION_RUN = 1, CMOTION_DONE = 2,
       CMOTION_TIMEOUT = 3, CMOTION_FAULT = 4 };
void    ChassisMotion_Hold(void);
void    ChassisMotion_Stop(void);
int     ChassisMotion_GetState(void);   /* ChassisMotionState_e */

typedef struct { float target; float achieved; } ChassisMotionReport_t;
void    ChassisMotion_GetReport(ChassisMotionReport_t *out);
uint8_t ChassisMotion_MoveStraight(float dist_mm, float v_mms, uint32_t timeout_ms);
uint8_t ChassisMotion_Turn(float angle_deg, float w_dps, uint32_t timeout_ms);
void    ChassisMotion_SetStraightTuning(float v_max_mms, float acc_mmps2,
                                        float pos_tol_mm, float lag_s);
void    ChassisMotion_SetTurnTuning(float w_max_dps, float acc_dps2,
                                    float ang_tol_deg);
void    ChassisMotion_SetHeadingTuning(float kp, float kd, float max_dps);

/* DC_MotorId_e 的最小替身: id <= DC_MOTOR_RR 表示整组底盘 */
#define DC_MOTOR_FL   0
#define DC_MOTOR_RL   1
#define DC_MOTOR_FR   2
#define DC_MOTOR_RR   3
#define DC_MOTOR_LIFT 4

void    DC_Motor_EmergencyStopAll(void);
void    DC_Motor_ClearFaults(void);
bool    DC_Motor_IsEmergencyStopped(void);
void    DC_Motor_Enable(int id, bool enable);

void    Lift_Stop(void);
uint8_t Lift_SetHeight(float mm);
uint8_t Lift_SetSpeedMmS(float mm_s);
void    Lift_SetZero(void);
void    Lift_SetPosGains(float kp, float ki, float kd);
void    Lift_SetSpeedGains(float kp, float ki, float kd);

void    Bucket_Arm(void);
void    Bucket_Disarm(void);
bool    Bucket_IsArmed(void);
uint8_t Bucket_SetAngle(uint16_t deg);

#endif /* PORT_HOST_SHIM_H */
