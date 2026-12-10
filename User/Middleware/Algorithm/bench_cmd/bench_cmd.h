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
 *              RUN               固定点检: LIFT +10mm, SERVO ZERO/+30/-30/ZERO
 *              SERVO ZERO        输出标定中位 PWM
 *              SERVO SWING       中位 -> +30° -> -30° -> 中位
 *              LIFT ZERO         人工确认已在机械底部, 建立当前零点(不动作)
 *              LIFT JOG <+|->    固定低速、限时点动
 *              LIFT TEST         从零点上升 10mm 的位置闭环试验
 *              HELP              打印用法
 *
 *          所有数值都有台架护栏, 超限直接判为非法命令, 不会"就近取整"后执行:
 *              脉冲时长 1..1000 ms, 速度 |mmps| 1..100, 定距 |mm| 1..300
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
#define BENCH_CMD_DEF_MS       200U
#define BENCH_CMD_DEF_MMPS      50
#define BENCH_CMD_DEF_MM       100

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
    BC_CMD_RUN,
    BC_CMD_SERVO_ZERO,
    BC_CMD_SERVO_SWING,
    BC_CMD_LIFT_ZERO,
    BC_CMD_LIFT_JOG_UP,
    BC_CMD_LIFT_JOG_DOWN,
    BC_CMD_LIFT_TEST,
    BC_CMD_HELP
} BenchCmdType;

typedef struct
{
    BenchCmdType type;
    uint8_t      channel;     /* 0..3, 对应 M1..M4 */
    int16_t      speed_mmps;  /* 可负: 负号就是反向 */
    uint16_t     duration_ms;
    int32_t      distance_mm; /* 可负: 负号就是后退 */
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
