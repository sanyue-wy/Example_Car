/**
 * @file    bench_cmd.h
 * @brief   台架调试串口命令解析(纯逻辑, 不碰硬件, 可宿主回归)
 *
 * @note    语法(大小写不敏感, 参数用空格分隔, 行尾 CR/LF 由调用方去掉):
 *              S                 打印状态(MAll/MSPD 计数, 反馈年龄, 里程计)
 *              E                 编码器观察模式开关(只读, 不驱动电机)
 *              X                 立即零 PWM 停车(任何模式下都有效)
 *              R                 复位到待命(清中止锁存)
 *              M<ch> [ms] [mmps] 单通道短脉冲, ch=1..4, 默认 200ms / 50mm/s
 *              D [mm] [mmps]     整车定距, 默认 100mm / 50mm/s
 *
 *          Bench: 脉冲时长 1..1000 ms, 速度 |mmps| 1..100, 定距 |mm| 1..300。
 *          Car4: A <0..270> 设置舵机角度; W [mm] [mmps] 边走边摆
 *                (定距同时舵机以 135° 为中位 ±30° 往返, 默认 200mm / 100mm/s);
 *                禁用 M; 定距 |mm| 10..1000, 速度 30..100 mm/s。
 *
 * @note    解析器只做语法与范围判定。是否允许执行(例如正在运动时只接受 X)
 *          由调用方决定, 这里不保存任何状态。
 */

#ifndef __BENCH_CMD_H__
#define __BENCH_CMD_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BENCH_CMD_CHANNELS      4U
#define BENCH_CMD_MS_MAX     1000U
#define BENCH_CMD_MMPS_MAX     100
#define BENCH_CMD_MM_MAX       300
#if defined(APP_CAR4) && APP_CAR4
#define BENCH_CMD_DIST_MM_MIN       10
#define BENCH_CMD_DIST_MM_MAX     1000
#define BENCH_CMD_DIST_MMPS_MIN     30
#else
#define BENCH_CMD_DIST_MM_MIN        1
#define BENCH_CMD_DIST_MM_MAX     BENCH_CMD_MM_MAX
#define BENCH_CMD_DIST_MMPS_MIN      1
#endif
#define BENCH_CMD_DEF_MS       200U
#define BENCH_CMD_DEF_MMPS      50
#define BENCH_CMD_DEF_MM       100

/* Car4 "边走边摆" 默认: 前进 200mm(20cm), 100mm/s */
#define BENCH_CMD_WAVE_MM       200
#define BENCH_CMD_WAVE_MMPS     100

typedef enum
{
    BC_CMD_NONE = 0,      /* 空行: 什么都不做, 也不算错误 */
    BC_CMD_INVALID,       /* 语法或范围不合法: 只打印用法, 不产生任何动作 */
    BC_CMD_STATUS,
    BC_CMD_ENCODER,
    BC_CMD_STOP,
    BC_CMD_RESET,
    BC_CMD_MOTOR,
    BC_CMD_DISTANCE,
    BC_CMD_SERVO,
    BC_CMD_WAVE       /* Car4: 定距 + 舵机 ±30° 摆动 */
} BenchCmdType;

typedef struct
{
    BenchCmdType type;
    uint8_t      channel;     /* 0..3, 对应 M1..M4 */
    int16_t      speed_mmps;  /* 可负: 负号就是反向 */
    uint16_t     duration_ms;
    int32_t      distance_mm; /* 可负: 负号就是后退 */
    uint16_t     angle_deg;   /* Car4 舵机: 0..270 */
} BenchCmd;

/**
  * @brief  解析一行命令
  * @param  line 命令行(不含 CR/LF)
  * @param  len  字节数
  * @param  out  解析结果; type 为 BC_CMD_INVALID 时其余字段无意义
  * @retval 1 = out 已填写; 0 = 参数非法(未填写)
  */
uint8_t BenchCmd_Parse(const char *line, uint16_t len, BenchCmd *out);

#ifdef __cplusplus
}
#endif

#endif /* __BENCH_CMD_H__ */
