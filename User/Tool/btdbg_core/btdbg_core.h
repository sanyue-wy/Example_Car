/*
 * btdbg_core.h - 蓝牙调试上位机 下位机协议核心 (L1 + L2, 协议 0x0103)
 *
 * 零 STM32 依赖: 严禁 #include 任何 HAL / main.h / usart.h 或业务头;
 * 严禁在本文件或 btdbg_core/ 内包裹 #if DEBUG_VISION_ENABLE
 * (裁剪由调用方在 port_example_car.c / debug_vision.c 侧包裹 + -ffunction-sections
 *  -fdata-sections -Wl,--gc-sections 自动完成).
 *
 * C99, 无 malloc, 无操作系统依赖, 单实例.
 * 真值源: docs/protocol-v1.3.md (首行 marker: 0x0103; estop: 0x31; local_estop_reason: 0x08)
 *
 * 线程模型:
 *   - BtDbg_RxByte() 可在中断中调用 (单生产者无锁环形缓冲);
 *   - 其余函数只能在同一个上下文 (主循环或同一任务) 中调用.
 */
#ifndef BTDBG_CORE_H
#define BTDBG_CORE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*==============================================================================
 * 常量
 *============================================================================*/
#define BTDBG_PROTO_VER        0x0103u   /* v1.3 */
#define BTDBG_MAX_FRAME        256u      /* L1: 编码前最大帧长 (含 CRC) */
#define BTDBG_MAX_ID_LEN       16u       /* 参数 ID 最大长度 */
#define BTDBG_MAX_TELEM_VALS   13u       /* 遥测帧 <= 64 字节 */
#define BTDBG_MAX_MODEL_LEN    32u       /* HELLO 尾部 device_model 上限 */

#ifndef BTDBG_RX_RING_SIZE
#define BTDBG_RX_RING_SIZE     512u      /* 必须是 2 的幂 */
#endif

/* ---- 命令码 ---- */
#define BTDBG_CMD_HELLO        0x01
#define BTDBG_CMD_PING         0x02
#define BTDBG_CMD_GET          0x10
#define BTDBG_CMD_SET          0x11
#define BTDBG_CMD_LIST         0x12
#define BTDBG_CMD_SAVE         0x13
#define BTDBG_CMD_SET_RATE     0x20
#define BTDBG_CMD_PSET_VER     0x21
#define BTDBG_CMD_GYRO_CALIB   0x30
#define BTDBG_CMD_ESTOP        0x31    /* v1.3 新增动作指令 0x31..0x34 */
#define BTDBG_CMD_MOTOR_CTRL   0x32
#define BTDBG_CMD_SERVO_CTRL   0x33
#define BTDBG_CMD_CHASSIS_MOVE 0x34
#define BTDBG_EVT_STATE        0x40
#define BTDBG_EVT_TELEM        0x41
#define BTDBG_EVT_HEARTBEAT    0x42
#define BTDBG_EVT_CALIB_DONE   0x43

/*==============================================================================
 * 设备状态 (R30) 与允许写入掩码
 *============================================================================*/
typedef enum {
    BTDBG_ST_IDLE     = 1,  /* 已连接空闲 */
    BTDBG_ST_SELFTEST = 2,  /* 自检中 */
    BTDBG_ST_RUNNING  = 3,  /* 运行中 */
    BTDBG_ST_CALIB    = 4,  /* 标定中 */
    BTDBG_ST_SLEEP    = 5,  /* 待机休眠 */
    BTDBG_ST_FAULT    = 6   /* 故障 */
} btdbg_state_t;

#define BTDBG_W(st)          (1u << (st))
#define BTDBG_W_IDLE         BTDBG_W(BTDBG_ST_IDLE)
#define BTDBG_W_IDLE_RUN     (BTDBG_W(BTDBG_ST_IDLE) | BTDBG_W(BTDBG_ST_RUNNING))
#define BTDBG_W_ANY          0xFFu   /* v1.3: LIFT_* / HEADING_KP 等任意态可写 */

/*==============================================================================
 * 结果码 (严格复用 v1.2 全量定义, 严禁新造冲突码)
 *============================================================================*/
enum {
    BTDBG_OK            = 0x00,  /* OK               */
    BTDBG_E_RANGE       = 0x01,  /* OutOfRange       */
    BTDBG_E_UNSUPPORTED = 0x02,  /* UnsupportedParam */
    BTDBG_E_NOPERSIST   = 0x03,  /* NotPersistable   */
    BTDBG_E_STATE       = 0x04,  /* StateNotAllowed  */
    BTDBG_E_TYPE        = 0x05,  /* TypeMismatch     */
    BTDBG_IN_PROGRESS   = 0x06,  /* InProgress       */
    BTDBG_E_FORMAT      = 0x07,  /* BadFrame         */
    BTDBG_E_UNKNOWN_CMD = 0x08,  /* UnknownCmd       */
    BTDBG_E_BUSY        = 0x09   /* Busy             */
};

/* 状态推送 reason 码 (CMD_STATE EVT_STATE) */
#define BTDBG_R_IDLE_CONN      0x01  /* 连接后进入 IDLE (历史) */
#define BTDBG_R_ESTOP_HOST     0x02  /* 上位机 CMD_ESTOP(0x31) */
#define BTDBG_R_WDG_TIMEOUT    0x07  /* 1500ms 看门狗超时 */
#define BTDBG_R_ESTOP_LOCAL    0x08  /* 本地物理急停 (PB12, 调试态运行中) */
#define BTDBG_R_MOTION_TIMEOUT 0x09  /* 动作超时后软停止 */
#define BTDBG_R_FAULT_NO_FB    0x10  /* 无编码器反馈超时 (300ms) */
#define BTDBG_R_FAULT_STALL    0x11  /* 升降堵转 */
#define BTDBG_R_FAULT_LIMIT    0x12  /* 升降软限位 */

/*==============================================================================
 * 数据类型 (与上位机 type 码一致) / 持久化属性
 *============================================================================*/
typedef enum {
    BTDBG_I8 = 1, BTDBG_I16 = 2, BTDBG_I32 = 3,
    BTDBG_U8 = 4, BTDBG_U16 = 5, BTDBG_U32 = 6,
    BTDBG_F32 = 7
} btdbg_type_t;

#define BTDBG_RAM      0u
#define BTDBG_PERSIST  1u
#define BTDBG_RO       2u

typedef struct {
    const char *id;        /* ASCII 短名, [A-Za-z0-9_], <=16 */
    void       *ptr;       /* 指向你的变量 */
    uint8_t     type;      /* btdbg_type_t */
    uint8_t     persist;   /* BTDBG_RAM / BTDBG_PERSIST / BTDBG_RO */
    uint8_t     wmask;     /* 允许写入的状态 */
    float       min, max;  /* 闭区间 */
} btdbg_param_t;

#define BTDBG_PARAM(id_, var_, type_, persist_, wmask_, min_, max_) \
    { (id_), (void *)&(var_), (type_), (persist_), (wmask_), (float)(min_), (float)(max_) }

/* ---- 遥测通道 ---- */
/* 旧通道 (v1.2, 兼容) */
#define BTDBG_CH_MOTOR  0x01
#define BTDBG_CH_GYRO   0x02
#define BTDBG_CH_CAR    0x03
/* v1.3 通道 (docs/protocol-v1.3.md §4) */
#define BTDBG_CH_DIAG   0x10  /* [odom_x, odom_y, yaw, v, at8236_frames, at8236_busy, tx_drops] */
#define BTDBG_CH_MOTOR1 0x11  /* [motor_id, target, measured, output_pct, enc_cnt] */
#define BTDBG_CH_SERVO  0x12  /* [servo_cur, servo_tgt, lift_pos, lift_tgt] */

/*==============================================================================
 * 生成端 (Host/下位机) 运行环境契约
 *============================================================================*/
/**
 * @brief  下位机运行环境 (由移植层提供)
 * @note   write_frame_async 返回 false 表示发送环已满/丢弃, 核心据此累加 tx_drops.
 *         priority 帧 = ACK / CMD_STATE (预留 128B 专用余量).
 */
typedef struct {
    bool     (*write_frame_async)(const uint8_t *frame, uint16_t len, bool is_priority);
    uint32_t (*get_tick_ms)(void);
    uint32_t (*enter_critical)(void);         /* 可为 NULL */
    void     (*exit_critical)(uint32_t state);/* 可为 NULL */
} BtDbg_HalOps_t;

/**
 * @brief  业务动作回调 (由移植层提供). 返回 btdbg 结果码.
 * @note   on_estop              : CMD_ESTOP(0x31, 空载荷)
 *         on_motor_ctrl         : CMD_MOTOR_CTRL(0x32) 返回 result, 并回填 *clamped 无
 *         on_servo_ctrl         : CMD_SERVO_CTRL(0x33) 回填 *clamped_deg
 *         on_chassis_move       : CMD_CHASSIS_MOVE(0x34)
 *         caps_mask             : 声明 bit3..6 (CAP_CHASSIS_DIFF/MECANUM/IMU/LIFT);
 *                                 bit0..2 由回调是否非 NULL 自动推导
 */
typedef struct {
    const char *device_model;                          /* ASCII, <=32, 如 "example_car_warman39" */
    uint32_t    caps_mask;                             /* bit3..6 声明值 (可 0) */

    uint8_t (*on_estop)(void);
    uint8_t (*on_motor_ctrl)(uint8_t motor_id, uint8_t mode,
                             float target, uint16_t timeout_ms);
    uint8_t (*on_servo_ctrl)(uint8_t servo_id, float angle_deg,
                             uint16_t duration_ms, float *clamped_deg);
    uint8_t (*on_chassis_move)(uint8_t mode, float value,
                               float speed, uint16_t timeout_ms);
} BtDbg_AppHooks_t;

/**
 * @brief  核心配置
 */
typedef struct {
    const BtDbg_HalOps_t  *hal;      /* 必填 */
    const BtDbg_AppHooks_t *app;     /* 必填 */

    const btdbg_param_t *params;     /* 参数表, 可为 NULL */
    uint16_t             param_count;

    uint8_t  uid[12];                /* 芯片 96 位 UID 原样 */
    uint16_t fw_ver;

    /* ---- 可选 (NULL 即不支持) ---- */
    void    (*on_param_changed)(const btdbg_param_t *p);
    uint8_t (*save_param)(const btdbg_param_t *p);   /* 返回结果码 */
    uint8_t (*start_gyro_calib)(void);
    void    (*save_pset_ver)(uint32_t ver);
    uint32_t  pset_ver;
    uint8_t  *report_hz_var;         /* NULL 则用内部 store */
    bool     *report_hz_valid;       /* 可为 NULL */

    uint16_t watchdog_ms;            /* 0 => 默认 1500 */
} BtDbg_Config_t;

/*==============================================================================
 * 统计
 *============================================================================*/
typedef struct {
    uint32_t rx_frames;
    uint32_t rx_errors;
    uint32_t tx_frames;
    uint32_t tx_drops;
    uint32_t dedup_hits;
    uint32_t unknown_cmds;
} btdbg_stats_t;

/*==============================================================================
 * 生命周期与主循环
 *============================================================================*/
void     BtDbg_Init(const BtDbg_Config_t *cfg);

/** 串口接收中断里每收到 1 字节调用 (ISR 安全) */
void     BtDbg_RxByte(uint8_t b);

/** 主循环周期调用: 解析入站帧 / 心跳 / 看门狗 / 排空接收环 */
void     BtDbg_Poll(void);

/*==============================================================================
 * 查询接口 (供业务层)
 *============================================================================*/
bool     BtDbg_IsSessionActive(void);   /* 收到 HELLO 后置位, 断链清零 */
bool     BtDbg_IsWatchdogArmed(void);   /* 看门狗已武装 */
uint32_t BtDbg_GetTxDrops(void);        /* 累计发送丢弃帧数 */
void     BtDbg_NotifyMotionDone(void);  /* 业务层告知动作结束 -> 解除 wdg_armed */

/*==============================================================================
 * 发送接口 (主循环上下文)
 *============================================================================*/
void     BtDbg_SetState(btdbg_state_t state, uint8_t reason);   /* 推 EVT_STATE(0x40) */
void     BtDbg_SendTelemetry(uint8_t ch, const float *vals, uint16_t n);
bool     BtDbg_TelemetryDue(uint8_t ch);   /* 该通道本轮是否该发 */

const btdbg_stats_t *BtDbg_GetStats(void);

/*==============================================================================
 * 供宿主测试 / 导出器使用的纯函数 (零 STM32 依赖)
 *============================================================================*/
uint16_t btdbg_crc16(const uint8_t *d, size_t n);
size_t   btdbg_cobs_encode(const uint8_t *in, size_t n, uint8_t *out, size_t out_cap);
size_t   btdbg_cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t out_cap);

/** 供离线导出器直接构造一帧 (不经过状态机): 返回编码后长度, 0=失败 */
size_t   BtDbg_BuildFrame(uint8_t cmd, uint8_t seq, const uint8_t *payload,
                          size_t payload_len, uint8_t *out, size_t out_cap);

/** 供离线导出器构造 HELLO v1.3 响应 (含 caps + model 尾部) */
size_t   BtDbg_BuildHelloResp(uint8_t seq, uint16_t proto_ver, uint32_t caps,
                              const char *model, uint8_t *out, size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* BTDBG_CORE_H */
