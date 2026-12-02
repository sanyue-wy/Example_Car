/*
 * btdbg_core.c - 协议核心实现 (L1 + L2, 协议 0x0103)
 *
 * 零 STM32 依赖: 不含任何 HAL / main.h / usart.h / 业务头; 无 #if DEBUG_VISION_ENABLE.
 * C99, 无 malloc, 单实例.
 * 真值源: docs/protocol-v1.3.md
 *
 * v1.3 相对 v1.2 增量:
 *   - HELLO 响应尾部追加 caps(u32 BE) | model_len(u8) | device_model_ascii;
 *   - 完整结果码 0..9; 新增动作指令 0x31..0x34 分发到 AppHooks;
 *   - 看门狗状态机 (0x32..0x34 成功且 mode!=0 武装; 任意校验通过帧喂狗; 超时
 *     调 on_estop() 并推 STATE(IDLE, 0x07));
 *   - hal->write_frame_async 返回 false 时累加 tx_drops.
 */
#include "btdbg_core.h"
#include "btdbg_proto.h"
#include "btdbg_cobs.h"
#include "btdbg_crc16.h"

#include <string.h>

/*==============================================================================
 * 常量
 *============================================================================*/
#define DEDUP_MS        2000u    /* 幂等命令去重窗口 */
#define HEARTBEAT_MS    1000u    /* 1 Hz 心跳 */
#define WDG_DEFAULT_MS  1500u    /* 看门狗默认超时 */

/* L1 编码缓冲 (含 COBS 最坏膨胀) */
#define ENC_BUF         (BTDBG_MAX_FRAME + BTDBG_MAX_FRAME / 254u + 2u)

#if (BTDBG_RX_RING_SIZE & (BTDBG_RX_RING_SIZE - 1u)) != 0
#error "BTDBG_RX_RING_SIZE must be a power of 2"
#endif

/*==============================================================================
 * 状态
 *============================================================================*/
typedef struct {
    uint8_t  valid, seq, len;
    uint32_t t;
    uint8_t  resp[40];
} dedup_t;

static const BtDbg_Config_t *g_cfg;
/* 配置副本: BtDbg_Init 必须拷贝, 不能只存调用方传入的指针 —— 调用方常常用的是
 * 栈上对象(例如 PortExampleCar_Init 里的局部 BtDbg_Config_t), 函数返回后栈帧
 * 被覆盖, g_cfg 就会指向垃圾, 随后 g_cfg->hal->get_tick_ms() 之类的间接调用
 * 会跳到非法地址 -> HardFault(IACCVIOL). */
static BtDbg_Config_t        g_cfg_store;

static volatile uint16_t g_rx_head, g_rx_tail;
static uint8_t  g_ring[BTDBG_RX_RING_SIZE];

static uint8_t  g_acc[ENC_BUF];              /* 正在累积的编码帧 */
static uint16_t g_acc_len;
static uint8_t  g_acc_discard;

static uint8_t  g_dec[BTDBG_MAX_FRAME + 4];  /* 解码输出 */
static uint8_t  g_tx_enc[ENC_BUF + 1];       /* 线缆输出 (含结尾 0x00) */
static uint8_t  g_resp[BTDBG_MAX_FRAME];     /* 应答装配缓冲 */

static btdbg_state_t g_state = BTDBG_ST_IDLE;
static uint8_t  g_rate_store = 50;
static uint8_t *g_rate = &g_rate_store;
static uint32_t g_pset_ver;
static uint32_t g_last_hb;
static dedup_t  g_dedup_save, g_dedup_calib;
static btdbg_stats_t g_stats;

/* v1.3: 会话 / 看门狗 */
static bool     g_session_active;
static bool     g_wdg_armed;
static uint32_t g_wdg_last_feed;
static uint16_t g_watchdog_ms;

/* v1.3: 每通道遥测节拍 */
#define TELEM_NCH 8
static struct { uint8_t ch; uint8_t used; uint32_t t; } g_telem[TELEM_NCH];

/* 无配置时 BuildHelloResp 的回退 (与 v1.2 金样参考字段一致) */
static const uint8_t g_def_uid[12] = {
    0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c
};

/*==============================================================================
 * 大端读写 (btdbg_proto.h 内部契约)
 *============================================================================*/
void btdbg_put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
void btdbg_put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}
void btdbg_put_f32(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, 4); btdbg_put_u32(p, u); }
uint16_t btdbg_get_u16(const uint8_t *p) { return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }
uint32_t btdbg_get_u32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}
float btdbg_get_f32(const uint8_t *p) { uint32_t u = btdbg_get_u32(p); float f; memcpy(&f, &u, 4); return f; }

/*==============================================================================
 * L1 编码 / 发送
 *============================================================================*/
size_t btdbg_wire_encode(const uint8_t *l2, size_t l2_len, uint8_t *out, size_t out_cap)
{
    uint8_t raw[BTDBG_MAX_FRAME];
    uint16_t crc;
    size_t e;

    if (l2_len + 2u > BTDBG_MAX_FRAME) return 0;
    if (l2_len) memcpy(raw, l2, l2_len);
    crc = btdbg_crc16(raw, l2_len);
    raw[l2_len]     = (uint8_t)(crc >> 8);
    raw[l2_len + 1] = (uint8_t)crc;

    e = btdbg_cobs_encode(raw, l2_len + 2u, out, out_cap);
    if (e == 0 || e + 1u > out_cap) return 0;
    out[e++] = 0x00;
    return e;
}

static uint32_t now_ms(void) { return g_cfg->hal->get_tick_ms(); }

/* 发送一段 L2 帧 (cmd+seq+payload): 组 CRC/COBS 后经 HAL 异步入队. */
static void send_l2(const uint8_t *l2, uint16_t n, bool is_priority)
{
    size_t e = btdbg_wire_encode(l2, n, g_tx_enc, sizeof g_tx_enc);
    if (e == 0) return;
    if (g_cfg->hal->write_frame_async(g_tx_enc, (uint16_t)e, is_priority))
        g_stats.tx_frames++;
    else
        g_stats.tx_drops++;
}

/*==============================================================================
 * 参数表辅助 (复用 v1.2 语义, 逐字节兼容)
 *============================================================================*/
static const btdbg_param_t *find_param(const uint8_t *id, uint8_t len)
{
    for (uint16_t i = 0; i < g_cfg->param_count; i++) {
        const btdbg_param_t *p = &g_cfg->params[i];
        if (strlen(p->id) == (size_t)len && memcmp(p->id, id, len) == 0) return p;
    }
    return NULL;
}

static uint32_t param_raw(const btdbg_param_t *p)
{
    switch (p->type) {
    case BTDBG_I8:  return (uint32_t)(int32_t)*(int8_t *)p->ptr;
    case BTDBG_I16: return (uint32_t)(int32_t)*(int16_t *)p->ptr;
    case BTDBG_I32: return (uint32_t)*(int32_t *)p->ptr;
    case BTDBG_U8:  return *(uint8_t *)p->ptr;
    case BTDBG_U16: return *(uint16_t *)p->ptr;
    case BTDBG_U32: return *(uint32_t *)p->ptr;
    default: { uint32_t u; memcpy(&u, p->ptr, 4); return u; }
    }
}

static uint8_t param_write(const btdbg_param_t *p, uint32_t raw)
{
    double v;
    switch (p->type) {
    case BTDBG_I8: case BTDBG_I16: case BTDBG_I32: v = (double)(int32_t)raw; break;
    case BTDBG_U8: case BTDBG_U16: case BTDBG_U32: v = (double)raw; break;
    default: { float f; memcpy(&f, &raw, 4); if (f != f) return BTDBG_E_RANGE; v = f; }
    }
    if (v < (double)p->min || v > (double)p->max) return BTDBG_E_RANGE;
    if ((p->type == BTDBG_I8  && (v < -128 || v > 127)) ||
        (p->type == BTDBG_I16 && (v < -32768 || v > 32767)) ||
        (p->type == BTDBG_U8  && v > 255) ||
        (p->type == BTDBG_U16 && v > 65535)) return BTDBG_E_RANGE;

    switch (p->type) {
    case BTDBG_I8:  *(int8_t *)p->ptr   = (int8_t)(int32_t)raw; break;
    case BTDBG_I16: *(int16_t *)p->ptr  = (int16_t)(int32_t)raw; break;
    case BTDBG_I32: *(int32_t *)p->ptr  = (int32_t)raw; break;
    case BTDBG_U8:  *(uint8_t *)p->ptr  = (uint8_t)raw; break;
    case BTDBG_U16: *(uint16_t *)p->ptr = (uint16_t)raw; break;
    case BTDBG_U32: *(uint32_t *)p->ptr = raw; break;
    default: memcpy(p->ptr, &raw, 4); break;
    }
    return BTDBG_OK;
}

static uint8_t state_allows(const btdbg_param_t *p)
{
    return (p->wmask & BTDBG_W(g_state)) != 0;
}

static uint16_t put_param(uint8_t *out, const btdbg_param_t *p)
{
    uint8_t l = (uint8_t)strlen(p->id);
    out[0] = l;
    memcpy(out + 1, p->id, l);
    out[1 + l] = p->type;
    btdbg_put_u32(out + 2 + l, param_raw(p));
    return (uint16_t)(6u + l);
}

static uint8_t parse_id(const uint8_t *pl, uint16_t n, const uint8_t **id, uint8_t *len)
{
    if (n < 1) return 0;
    uint8_t l = pl[0];
    if (l == 0 || l > BTDBG_MAX_ID_LEN || n < 1u + (uint16_t)l) return 0;
    for (uint8_t i = 0; i < l; i++) {
        uint8_t c = pl[1 + i];
        if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
              (c >= '0' && c <= '9') || c == '_')) return 0;
    }
    *id = pl + 1; *len = l;
    return (uint8_t)(1u + l);
}

/*==============================================================================
 * 应答装配
 *============================================================================*/
static uint16_t resp_begin(uint8_t cmd, uint8_t seq, uint8_t rc)
{
    g_resp[0] = (uint8_t)(cmd | 0x80u); g_resp[1] = seq; g_resp[2] = rc;
    return 3;
}

static void dedup_store(dedup_t *d, uint8_t seq, uint16_t n)
{
    if (n > sizeof d->resp) { d->valid = 0; return; }
    d->valid = 1; d->seq = seq; d->len = (uint8_t)n; d->t = now_ms();
    memcpy(d->resp, g_resp, n);
}

static int dedup_hit(dedup_t *d, uint8_t seq)
{
    if (d->valid && d->seq == seq && (uint32_t)(now_ms() - d->t) < DEDUP_MS) {
        send_l2(d->resp, d->len, true);   /* 不重复执行, 回缓存 */
        g_stats.dedup_hits++;
        return 1;
    }
    return 0;
}

/*==============================================================================
 * v1.3 HELLO 尾部 / caps
 *============================================================================*/
static uint32_t derive_caps(void)
{
    uint32_t c = 0;
    const BtDbg_AppHooks_t *a = g_cfg->app;
    if (!a) return 0;
    if (a->on_estop)      c |= 0x01u;   /* CAP_ESTOP */
    if (a->on_motor_ctrl) c |= 0x02u;   /* CAP_MOTOR_CTRL */
    if (a->on_servo_ctrl) c |= 0x04u;   /* CAP_SERVO_CTRL */
    c |= (a->caps_mask & 0x78u);        /* bit3..6 声明位 */
    return c;
}

/*
 * 装配 HELLO (v1.3) 的 L2 帧到 out (容量 cap).
 * v1.2 既有字段取自当前配置 (无配置时用与 v1.2 金样一致的回退值), 其后追加
 * caps(u32 BE) | model_len(u8) | model. 返回 L2 长度, 0=失败.
 */
static uint16_t hello_resp_l2(uint8_t seq, uint16_t proto_ver, uint32_t caps,
                              const char *model, uint8_t *out, uint16_t cap)
{
    const uint8_t *uid  = g_cfg ? g_cfg->uid : g_def_uid;
    uint16_t       fw   = g_cfg ? g_cfg->fw_ver : 0x0001u;
    uint32_t       psv  = g_cfg ? g_pset_ver : 7u;
    uint8_t        rate = g_cfg ? *g_rate : 50u;
    uint8_t        st   = g_cfg ? (uint8_t)g_state : (uint8_t)BTDBG_ST_IDLE;
    uint8_t        mlen = 0;
    uint16_t       r = 0;

    while (model && model[mlen] && mlen < BTDBG_MAX_MODEL_LEN) mlen++;

    /* 3 (cmd/seq/result) + 22 (v1.2 字段) + 4 + 1 + mlen */
    if ((uint32_t)cap < (uint32_t)(3u + 22u + 5u + mlen)) return 0;

    out[r++] = (uint8_t)(BTDBG_CMD_HELLO | 0x80u);
    out[r++] = seq;
    out[r++] = BTDBG_OK;
    btdbg_put_u16(out + r, proto_ver); r += 2;
    out[r++] = st;
    memcpy(out + r, uid, 12); r += 12;
    btdbg_put_u16(out + r, fw); r += 2;
    btdbg_put_u32(out + r, psv); r += 4;
    out[r++] = rate;
    btdbg_put_u32(out + r, caps); r += 4;
    out[r++] = mlen;
    if (mlen) { memcpy(out + r, model, mlen); r += mlen; }
    return r;
}

/*==============================================================================
 * 看门狗
 *============================================================================*/
static uint16_t wdg_timeout_ms(void)
{
    return g_watchdog_ms ? g_watchdog_ms : WDG_DEFAULT_MS;
}

static void wdg_arm(void)  { g_wdg_armed = true; g_wdg_last_feed = now_ms(); }
static void wdg_disarm(void) { g_wdg_armed = false; }

/* 无条件推一帧 EVT_STATE (即使目标状态与当前相同), 用于看门狗超时通知. */
static void emit_state(btdbg_state_t st, uint8_t reason)
{
    uint8_t f[4];
    g_state = st;
    f[0] = BTDBG_EVT_STATE; f[1] = 0; f[2] = (uint8_t)st; f[3] = reason;
    send_l2(f, 4, true);
}

/*==============================================================================
 * 命令分发
 *============================================================================*/
static void handle(const uint8_t *f, uint16_t n)
{
    uint8_t cmd = f[0], seq = f[1];
    const uint8_t *pl = f + 2;
    uint16_t pn = (uint16_t)(n - 2u), r = 0;
    const uint8_t *id; uint8_t idl, used;
    const btdbg_param_t *p;

    if (cmd & 0x80u) return;                       /* 设备不处理应答帧 */
    if (seq == 0) {                                /* 设备帧误入: 格式错误 */
        r = resp_begin(cmd, seq, BTDBG_E_FORMAT);
        send_l2(g_resp, r, true);
        return;
    }

    switch (cmd) {
    case BTDBG_CMD_HELLO:
        r = hello_resp_l2(seq, BTDBG_PROTO_VER, derive_caps(),
                          g_cfg->app ? g_cfg->app->device_model : NULL,
                          g_resp, (uint16_t)sizeof g_resp);
        if (r == 0) { r = resp_begin(cmd, seq, BTDBG_E_FORMAT); }
        else { g_session_active = true; }
        break;

    case BTDBG_CMD_PING:
        r = resp_begin(cmd, seq, BTDBG_OK);
        g_resp[r++] = (uint8_t)g_state;
        break;

    case BTDBG_CMD_GET:
        if (!(used = parse_id(pl, pn, &id, &idl)) || used != pn) { r = resp_begin(cmd, seq, BTDBG_E_FORMAT); break; }
        if (!(p = find_param(id, idl))) { r = resp_begin(cmd, seq, BTDBG_E_UNSUPPORTED); break; }
        r = resp_begin(cmd, seq, BTDBG_OK);
        r += put_param(g_resp + r, p);
        break;

    case BTDBG_CMD_SET: {
        uint8_t rc;
        if (!(used = parse_id(pl, pn, &id, &idl)) || pn != (uint16_t)(used + 5u)) { r = resp_begin(cmd, seq, BTDBG_E_FORMAT); break; }
        if (!(p = find_param(id, idl)) || p->persist == BTDBG_RO) { r = resp_begin(cmd, seq, BTDBG_E_UNSUPPORTED); break; }
        if (pl[used] != p->type) { r = resp_begin(cmd, seq, BTDBG_E_TYPE); break; }
        if (!state_allows(p)) { r = resp_begin(cmd, seq, BTDBG_E_STATE); break; }
        rc = param_write(p, btdbg_get_u32(pl + used + 1));
        if (rc == BTDBG_OK && g_cfg->on_param_changed) g_cfg->on_param_changed(p);
        r = resp_begin(cmd, seq, rc);
        if (rc == BTDBG_OK) r += put_param(g_resp + r, p);   /* 回显实际生效值 */
        break;
    }

    case BTDBG_CMD_LIST: {
        uint16_t idx;
        if (pn != 2) { r = resp_begin(cmd, seq, BTDBG_E_FORMAT); break; }
        idx = btdbg_get_u16(pl);
        if (!g_cfg->params || idx >= g_cfg->param_count) { r = resp_begin(cmd, seq, BTDBG_E_UNSUPPORTED); break; }
        r = resp_begin(cmd, seq, BTDBG_OK);
        btdbg_put_u16(g_resp + r, g_cfg->param_count); r += 2;
        btdbg_put_u16(g_resp + r, idx); r += 2;
        r += put_param(g_resp + r, &g_cfg->params[idx]);
        break;
    }

    case BTDBG_CMD_SAVE: {
        uint8_t rc;
        if (dedup_hit(&g_dedup_save, seq)) return;
        if (!(used = parse_id(pl, pn, &id, &idl)) || used != pn) { r = resp_begin(cmd, seq, BTDBG_E_FORMAT); break; }
        if (!(p = find_param(id, idl))) rc = BTDBG_E_UNSUPPORTED;
        else if (p->persist != BTDBG_PERSIST || !g_cfg->save_param) rc = BTDBG_E_NOPERSIST;
        else if (!state_allows(p)) rc = BTDBG_E_STATE;
        else rc = g_cfg->save_param(p);
        r = resp_begin(cmd, seq, rc);
        if (rc == BTDBG_OK) { memcpy(g_resp + r, pl, used); r += used; }
        dedup_store(&g_dedup_save, seq, r);
        break;
    }

    case BTDBG_CMD_SET_RATE:
        if (pn != 1) { r = resp_begin(cmd, seq, BTDBG_E_FORMAT); break; }
        if (pl[0] < 1 || pl[0] > 100) { r = resp_begin(cmd, seq, BTDBG_E_RANGE); break; }
        *g_rate = pl[0];
        r = resp_begin(cmd, seq, BTDBG_OK);
        g_resp[r++] = *g_rate;
        break;

    case BTDBG_CMD_PSET_VER:
        if (pn != 4) { r = resp_begin(cmd, seq, BTDBG_E_FORMAT); break; }
        g_pset_ver = btdbg_get_u32(pl);
        if (g_cfg->save_pset_ver) g_cfg->save_pset_ver(g_pset_ver);
        r = resp_begin(cmd, seq, BTDBG_OK);
        btdbg_put_u32(g_resp + r, g_pset_ver); r += 4;
        break;

    case BTDBG_CMD_GYRO_CALIB: {
        uint8_t rc;
        if (dedup_hit(&g_dedup_calib, seq)) return;
        if (pn != 0) rc = BTDBG_E_FORMAT;
        else if (!g_cfg->start_gyro_calib) rc = BTDBG_E_UNKNOWN_CMD;
        else if (g_state != BTDBG_ST_IDLE) rc = BTDBG_E_STATE;
        else {
            rc = g_cfg->start_gyro_calib();
            if (rc == BTDBG_OK) rc = BTDBG_IN_PROGRESS;
        }
        r = resp_begin(cmd, seq, rc);
        dedup_store(&g_dedup_calib, seq, r);
        send_l2(g_resp, r, true);
        if (rc == BTDBG_IN_PROGRESS) {             /* 先应答, 再上报状态 */
            BtDbg_SetState(BTDBG_ST_CALIB, 0);
        }
        return;
    }

    /* ---- v1.3 动作指令 0x31..0x34 ---- */
    case BTDBG_CMD_ESTOP: {                        /* 0x31, 空载荷, 幂等安全指令 */
        uint8_t rc;
        wdg_disarm();                              /* 安全: 无条件解除武装 */
        if (pn != 0) rc = BTDBG_E_FORMAT;
        else if (!g_cfg->app || !g_cfg->app->on_estop) rc = BTDBG_E_UNKNOWN_CMD;
        else rc = g_cfg->app->on_estop();
        r = resp_begin(cmd, seq, rc);              /* 响应载荷仅 result */
        send_l2(g_resp, r, true);
        if (rc == BTDBG_OK) BtDbg_SetState(BTDBG_ST_IDLE, BTDBG_R_ESTOP_HOST);
        return;
    }

    case BTDBG_CMD_MOTOR_CTRL: {                   /* 0x32 */
        uint8_t motor_id, mode, rc;
        if (pn != 8) { r = resp_begin(cmd, seq, BTDBG_E_FORMAT); break; }
        motor_id = pl[0]; mode = pl[1];
        if (!g_cfg->app || !g_cfg->app->on_motor_ctrl) rc = BTDBG_E_UNKNOWN_CMD;
        else rc = g_cfg->app->on_motor_ctrl(motor_id, mode, btdbg_get_f32(pl + 2), btdbg_get_u16(pl + 6));
        r = resp_begin(cmd, seq, rc);
        g_resp[r++] = motor_id;
        g_resp[r++] = mode;
        if (rc == BTDBG_OK) { if (mode != 0) wdg_arm(); else wdg_disarm(); }
        break;
    }

    case BTDBG_CMD_SERVO_CTRL: {                   /* 0x33 */
        uint8_t servo_id, rc;
        float angle, clamped;
        if (pn != 7) { r = resp_begin(cmd, seq, BTDBG_E_FORMAT); break; }
        servo_id = pl[0];
        angle = btdbg_get_f32(pl + 1);
        clamped = angle;
        if (!g_cfg->app || !g_cfg->app->on_servo_ctrl) rc = BTDBG_E_UNKNOWN_CMD;
        else rc = g_cfg->app->on_servo_ctrl(servo_id, angle, btdbg_get_u16(pl + 5), &clamped);
        r = resp_begin(cmd, seq, rc);
        g_resp[r++] = servo_id;
        btdbg_put_f32(g_resp + r, clamped); r += 4;
        if (rc == BTDBG_OK) wdg_arm();             /* 舵机指令即产生运动 */
        break;
    }

    case BTDBG_CMD_CHASSIS_MOVE: {                 /* 0x34 */
        uint8_t mode, rc;
        if (pn != 11) { r = resp_begin(cmd, seq, BTDBG_E_FORMAT); break; }
        mode = pl[0];
        if (!g_cfg->app || !g_cfg->app->on_chassis_move) rc = BTDBG_E_UNKNOWN_CMD;
        else rc = g_cfg->app->on_chassis_move(mode, btdbg_get_f32(pl + 1),
                                              btdbg_get_f32(pl + 5), btdbg_get_u16(pl + 9));
        r = resp_begin(cmd, seq, rc);
        g_resp[r++] = mode;
        if (rc == BTDBG_OK) { if (mode != 0) wdg_arm(); else wdg_disarm(); }
        break;
    }

    default:
        g_stats.unknown_cmds++;
        r = resp_begin(cmd, seq, BTDBG_E_UNKNOWN_CMD);
        break;
    }
    send_l2(g_resp, r, true);
}

/*==============================================================================
 * L1 收帧
 *============================================================================*/
static void frame_done(void)
{
    size_t n;
    if (g_acc_len == 0) return;
    n = btdbg_cobs_decode(g_acc, g_acc_len, g_dec, sizeof g_dec);
    if (n == 0) { g_stats.rx_errors++; return; }
    if (n < 4 || n > BTDBG_MAX_FRAME) { g_stats.rx_errors++; return; }
    if (btdbg_crc16(g_dec, n - 2) != btdbg_get_u16(g_dec + n - 2)) { g_stats.rx_errors++; return; }
    g_stats.rx_frames++;
    g_wdg_last_feed = now_ms();                    /* 任意校验通过帧喂狗 */
    handle(g_dec, (uint16_t)(n - 2));
}

/*==============================================================================
 * 生命周期
 *============================================================================*/
void BtDbg_Init(const BtDbg_Config_t *cfg)
{
    if (cfg == NULL) { return; }
    g_cfg_store = *cfg;          /* 拷贝, 不持有调用方的指针(见 g_cfg_store 注释) */
    g_cfg = &g_cfg_store;
    g_rx_head = g_rx_tail = 0;
    g_acc_len = 0; g_acc_discard = 0;
    g_state = BTDBG_ST_IDLE;
    g_rate = (cfg->report_hz_var) ? cfg->report_hz_var : &g_rate_store;
    if (*g_rate < 1 || *g_rate > 100) *g_rate = 50;
    g_pset_ver = cfg->pset_ver;
    g_last_hb = cfg->hal->get_tick_ms();
    memset(&g_dedup_save, 0, sizeof g_dedup_save);
    memset(&g_dedup_calib, 0, sizeof g_dedup_calib);
    memset(&g_stats, 0, sizeof g_stats);

    g_session_active = false;
    g_wdg_armed = false;
    g_wdg_last_feed = g_last_hb;
    g_watchdog_ms = cfg->watchdog_ms;

    memset(g_telem, 0, sizeof g_telem);
}

void BtDbg_RxByte(uint8_t b)
{
    uint16_t h = g_rx_head, nh = (uint16_t)((h + 1u) & (BTDBG_RX_RING_SIZE - 1u));
    if (nh == g_rx_tail) { g_stats.rx_errors++; return; }   /* 满: 丢字节, CRC 会兜住 */
    g_ring[h] = b;
    g_rx_head = nh;
}

void BtDbg_Poll(void)
{
    /* 排空 512B 接收环 */
    while (g_rx_tail != g_rx_head) {
        uint8_t b = g_ring[g_rx_tail];
        g_rx_tail = (uint16_t)((g_rx_tail + 1u) & (BTDBG_RX_RING_SIZE - 1u));
        if (b == 0x00) {
            if (!g_acc_discard) frame_done();
            g_acc_len = 0; g_acc_discard = 0;          /* 重新对齐 */
        } else if (!g_acc_discard) {
            if (g_acc_len >= sizeof g_acc) { g_acc_discard = 1; g_stats.rx_errors++; }
            else g_acc[g_acc_len++] = b;
        }
    }

    /* 1 Hz 心跳 */
    if ((uint32_t)(now_ms() - g_last_hb) >= HEARTBEAT_MS) {
        uint8_t f[3];
        f[0] = BTDBG_EVT_HEARTBEAT; f[1] = 0; f[2] = (uint8_t)g_state;
        g_last_hb = now_ms();
        send_l2(f, 3, false);
    }

    /* 看门狗超时 */
    if (g_wdg_armed && (uint32_t)(now_ms() - g_wdg_last_feed) >= (uint32_t)wdg_timeout_ms()) {
        g_wdg_armed = false;
        if (g_cfg->app && g_cfg->app->on_estop) g_cfg->app->on_estop();
        emit_state(BTDBG_ST_IDLE, BTDBG_R_WDG_TIMEOUT);   /* 无条件推 STATE(IDLE,0x07) */
        g_session_active = false;                      /* 断链: 清会话 */
    }
}

/*==============================================================================
 * 查询 / 发送接口
 *============================================================================*/
bool BtDbg_IsSessionActive(void)  { return g_session_active; }
bool BtDbg_IsWatchdogArmed(void)  { return g_wdg_armed; }
uint32_t BtDbg_GetTxDrops(void)   { return g_stats.tx_drops; }

void BtDbg_NotifyMotionDone(void) { wdg_disarm(); }

const btdbg_stats_t *BtDbg_GetStats(void) { return &g_stats; }

void BtDbg_SetState(btdbg_state_t st, uint8_t reason)
{
    uint8_t f[4];
    if (st == g_state) return;
    g_state = st;
    f[0] = BTDBG_EVT_STATE; f[1] = 0; f[2] = (uint8_t)st; f[3] = reason;
    send_l2(f, 4, true);
}

void BtDbg_SendTelemetry(uint8_t ch, const float *vals, uint16_t n)
{
    uint8_t f[8 + 4 * BTDBG_MAX_TELEM_VALS];
    uint16_t k = 0, i;

    if (n > BTDBG_MAX_TELEM_VALS) n = BTDBG_MAX_TELEM_VALS;
    f[k++] = BTDBG_EVT_TELEM; f[k++] = 0; f[k++] = ch;
    btdbg_put_u32(f + k, now_ms()); k += 4;
    f[k++] = (uint8_t)n;
    for (i = 0; i < n; i++) { btdbg_put_f32(f + k, vals[i]); k += 4; }

    /* 记录该通道发送时刻, 与 TelemetryDue 协同 */
    for (i = 0; i < TELEM_NCH; i++) {
        if (g_telem[i].used && g_telem[i].ch == ch) { g_telem[i].t = now_ms(); break; }
    }
    send_l2(f, k, false);
}

bool BtDbg_TelemetryDue(uint8_t ch)
{
    uint8_t hz = (*g_rate >= 1 && *g_rate <= 100) ? *g_rate : 50;
    uint32_t period = 1000u / hz, t = now_ms();
    uint16_t i, free = TELEM_NCH;

    for (i = 0; i < TELEM_NCH; i++) {
        if (g_telem[i].used && g_telem[i].ch == ch) {
            if ((uint32_t)(t - g_telem[i].t) >= period) { g_telem[i].t = t; return true; }
            return false;
        }
        if (!g_telem[i].used && free == TELEM_NCH) free = i;
    }
    if (free == TELEM_NCH) return false;          /* 表满: 视作不时 */
    g_telem[free].used = 1; g_telem[free].ch = ch; g_telem[free].t = t;
    return true;                                  /* 首次即应发 */
}

/*==============================================================================
 * 纯函数 (宿主测试 / 离线导出器)
 *============================================================================*/
size_t BtDbg_BuildFrame(uint8_t cmd, uint8_t seq, const uint8_t *payload,
                        size_t payload_len, uint8_t *out, size_t out_cap)
{
    uint8_t l2[BTDBG_MAX_FRAME];
    size_t n = 0;

    if (payload_len + 2u > BTDBG_MAX_FRAME) return 0;
    l2[n++] = cmd;
    l2[n++] = seq;
    if (payload_len) {
        if (!payload) return 0;
        memcpy(l2 + n, payload, payload_len);
        n += payload_len;
    }
    return btdbg_wire_encode(l2, n, out, out_cap);
}

size_t BtDbg_BuildHelloResp(uint8_t seq, uint16_t proto_ver, uint32_t caps,
                            const char *model, uint8_t *out, size_t out_cap)
{
    uint8_t l2[BTDBG_MAX_FRAME];
    uint16_t n = hello_resp_l2(seq, proto_ver, caps, model, l2, (uint16_t)sizeof l2);
    if (n == 0) return 0;
    return btdbg_wire_encode(l2, n, out, out_cap);
}
