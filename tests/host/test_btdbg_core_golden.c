/*
 * test_btdbg_core_golden.c - btdbg v1.3 协议核心宿主回归测试 (零 STM32 依赖)
 *
 * 目标:
 *   1. L1 逐字节: 对 v1.2 金样全部 16 帧, 用核心把 l2_hex 编码后必须等于 wire_hex;
 *      且 COBS 解码 wire_hex 必须还原 l2_hex + CRC16.
 *   2. L2 语义: 用核心 BuildFrame 重建请求帧; 用核心状态机 (喂请求帧) 重建响应帧;
 *      直接驱动 API 重建 STATE / HEARTBEAT / TELEMETRY 帧; 全部与 wire_hex 逐字节一致.
 *   3. HELLO v1.3: 前 22 字节 (payload) 除 proto_ver 外与 v1.2 金样逐字节一致,
 *      尾部 = caps(u32 BE) | model_len(u8) | device_model, 且 v1.2 规则解码字段相同.
 *   4. v1.3 行为: caps 推导 / 会话 / 看门狗状态机 / tx_drops / 结果码;
 *      并覆盖金样 Schema 所需的状态帧集 (IDLE 0x02/0x07/0x08, FAULT 0x10/0x11/0x12).
 *
 * 金样真值源: tests/host/fixtures_v12/v12_golden.json (只读).
 * 编译: gcc -Wall -Wextra -Werror -std=c99
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>

#include "btdbg_core.h"

/*==============================================================================
 * 断言与统计
 *============================================================================*/
static int  g_fail;
static const char *g_name = "(general)";

static void failf(const char *fmt, ...)
{
    va_list ap;
    g_fail++;
    fprintf(stderr, "  FAIL [%s] ", g_name);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
}

#define CK(cond) do { if (!(cond)) failf("line %d: %s", __LINE__, #cond); } while (0)

static void dump_cmp(const char *what, const uint8_t *a, size_t an, const uint8_t *b, size_t bn)
{
    size_t i, n = an > bn ? an : bn;
    fprintf(stderr, "  %s: got(%zu) vs exp(%zu)\n    got: ", what, an, bn);
    for (i = 0; i < an; i++) fprintf(stderr, "%02x", a[i]);
    fprintf(stderr, "\n    exp: ");
    for (i = 0; i < bn; i++) fprintf(stderr, "%02x", b[i]);
    fprintf(stderr, "\n    diff@:");
    for (i = 0; i < n; i++) {
        uint8_t x = i < an ? a[i] : 0;
        uint8_t y = i < bn ? b[i] : 0;
        if (x != y) fprintf(stderr, " %zu(%02x/%02x)", i, x, y);
    }
    fputc('\n', stderr);
}

/*==============================================================================
 * 极简 JSON 抽取 (仅取 name / l2_hex / wire_hex 三个字符串字段)
 *============================================================================*/
static const char *extract_str(const char *from, const char *end,
                               const char *key, char *out, size_t cap)
{
    size_t klen = strlen(key);
    const char *p;
    for (p = from; p + klen + 1 < end; p++) {
        if (p[0] != '"') continue;
        if (strncmp(p + 1, key, klen) != 0) continue;
        if (p[1 + klen] != '"') continue;
        break;
    }
    if (!(p + klen + 1 < end)) return NULL;
    p += 1 + klen + 1;                       /* 越过 key 的闭合引号 */
    while (p < end && *p != ':') p++;
    if (p >= end) return NULL;
    p++;
    if (p < end && (*p == ' ' || *p == '\t')) while (p < end && *p != '"') p++;
    if (p >= end || *p != '"') return NULL;
    p++;                                     /* 越过值的开引号 */
    {
        size_t i = 0;
        while (p < end && *p != '"') { if (i + 1 < cap) out[i++] = *p; p++; }
        if (cap) out[i < cap ? i : cap - 1] = 0;
        if (p < end) p++;
    }
    return p;
}

static int hexval(int c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static size_t hex2bin(const char *h, uint8_t *out, size_t cap)
{
    size_t n = 0;
    while (h[0] && h[1]) {
        int hi = hexval((unsigned char)h[0]), lo = hexval((unsigned char)h[1]);
        if (hi < 0 || lo < 0) break;
        if (n >= cap) break;
        out[n++] = (uint8_t)((hi << 4) | lo);
        h += 2;
    }
    return n;
}

/*==============================================================================
 * 金样表
 *============================================================================*/
typedef struct {
    char    name[96];
    uint8_t l2[512];   size_t l2n;
    uint8_t wire[600]; size_t wiren;
} golden_t;

static golden_t g_g[32];
static int      g_gn;

static golden_t *G(const char *name)
{
    int i;
    for (i = 0; i < g_gn; i++) if (strcmp(g_g[i].name, name) == 0) return &g_g[i];
    return NULL;
}

static int load_goldens(const char *path)
{
    FILE *fp = fopen(path, "rb");
    long sz;
    char *buf, name[80], l2[600], wire[700];
    const char *p, *end;

    if (!fp) { fprintf(stderr, "cannot open %s\n", path); return 0; }
    fseek(fp, 0, SEEK_END); sz = ftell(fp); fseek(fp, 0, SEEK_SET);
    if (sz <= 0) { fclose(fp); return 0; }
    buf = (char *)malloc((size_t)sz + 1);
    if (!buf) { fclose(fp); return 0; }
    if (fread(buf, 1, (size_t)sz, fp) != (size_t)sz) { free(buf); fclose(fp); return 0; }
    buf[sz] = 0;
    fclose(fp);

    p = buf; end = buf + sz;
    while (g_gn < (int)(sizeof g_g / sizeof g_g[0])) {
        const char *q = extract_str(p, end, "name", name, sizeof name);
        if (!q) break;
        q = extract_str(q, end, "l2_hex", l2, sizeof l2);
        if (!q) break;
        q = extract_str(q, end, "wire_hex", wire, sizeof wire);
        if (!q) break;
        p = q;
        snprintf(g_g[g_gn].name, sizeof g_g[g_gn].name, "%s", name);
        g_g[g_gn].l2n   = hex2bin(l2, g_g[g_gn].l2, sizeof g_g[g_gn].l2);
        g_g[g_gn].wiren = hex2bin(wire, g_g[g_gn].wire, sizeof g_g[g_gn].wire);
        g_gn++;
    }
    free(buf);
    return g_gn;
}

/*==============================================================================
 * Mock HAL + 配置
 *============================================================================*/
static uint32_t g_tick;
static uint8_t  g_cap[8192];
static size_t   g_cap_len;
static bool     g_cap_ret = true;

static bool mock_write(const uint8_t *f, uint16_t len, bool prio)
{
    (void)prio;
    if (!g_cap_ret) return false;
    if (g_cap_len + len <= sizeof g_cap) { memcpy(g_cap + g_cap_len, f, len); g_cap_len += len; }
    return true;
}
static uint32_t mock_tick(void) { return g_tick; }
static const BtDbg_HalOps_t g_hal = { mock_write, mock_tick, NULL, NULL };

static int g_estop_calls;
static uint8_t h_estop(void)                 { g_estop_calls++; return BTDBG_OK; }
static uint8_t h_motor(uint8_t id, uint8_t mode, float t, uint16_t to)
{ (void)id; (void)mode; (void)t; (void)to; return BTDBG_OK; }
static uint8_t h_servo(uint8_t id, float a, uint16_t d, float *cl)
{ (void)id; (void)d; *cl = a; return BTDBG_OK; }
static uint8_t h_chassis(uint8_t mode, float v, float s, uint16_t to)
{ (void)mode; (void)v; (void)s; (void)to; return BTDBG_OK; }

static const BtDbg_AppHooks_t g_app = {
    "example_car_warman39", 0x48u,   /* caps_mask: bit3 DIFF + bit6 LIFT */
    h_estop, h_motor, h_servo, h_chassis
};
static const BtDbg_AppHooks_t g_app_none = { "no_hooks", 0u, NULL, NULL, NULL, NULL };

/* 金样 LIST/SET 用的 3 参数表 (total 必须 = 3) */
static float   g_pos_kp = 2.4f;
static int32_t g_mid    = 0;
static uint8_t g_gyro   = 1;
static const btdbg_param_t g_params[3] = {
    BTDBG_PARAM("POS_KP",    g_pos_kp, BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY,  0.0f, 100.0f),
    BTDBG_PARAM("MID_PARAM", g_mid,    BTDBG_I32, BTDBG_RAM, BTDBG_W_ANY, -1000.0f, 1000.0f),
    BTDBG_PARAM("GYRO_FILT", g_gyro,   BTDBG_U8,  BTDBG_RAM, BTDBG_W_ANY, 0.0f, 255.0f)
};

/* 行为测试用的扩展参数表 */
static float   g_idle_kp = 1.0f;
static const btdbg_param_t g_params_ext[1] = {
    BTDBG_PARAM("IDLE_KP", g_idle_kp, BTDBG_F32, BTDBG_RAM, BTDBG_W_IDLE, 0.0f, 100.0f)
};

static uint8_t g_uid[12] = { 0x11,0x12,0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1a,0x1b,0x1c };
static BtDbg_Config_t g_cfg;

static void cap_reset(void) { g_cap_len = 0; g_cap_ret = true; }

/* 测试本地 L1 组帧: L2 || CRC16_BE -> COBS -> 0x00 (仅用公共 cobs/crc16 原语) */
static size_t test_wire_encode(const uint8_t *l2, size_t n, uint8_t *out, size_t cap)
{
    uint8_t raw[640];
    uint16_t crc;
    size_t e;
    if (n + 2u > sizeof raw) return 0;
    memcpy(raw, l2, n);
    crc = btdbg_crc16(raw, n);
    raw[n] = (uint8_t)(crc >> 8);
    raw[n + 1] = (uint8_t)crc;
    e = btdbg_cobs_encode(raw, n + 2u, out, cap);
    if (e == 0 || e + 1u > cap) return 0;
    out[e++] = 0x00;
    return e;
}

static void setup(const BtDbg_AppHooks_t *app, const btdbg_param_t *params,
                  uint16_t pcount, uint32_t tick_ms)
{
    memset(&g_cfg, 0, sizeof g_cfg);
    g_cfg.hal = &g_hal;
    g_cfg.app = app;
    g_cfg.params = params;
    g_cfg.param_count = pcount;
    g_cfg.fw_ver = 0x0001u;
    g_cfg.pset_ver = 7u;
    memcpy(g_cfg.uid, g_uid, 12);
    g_pos_kp = 2.4f; g_mid = 0; g_gyro = 1; g_idle_kp = 1.0f;
    g_estop_calls = 0;
    g_tick = tick_ms;
    cap_reset();
    BtDbg_Init(&g_cfg);
}

static void feed(const uint8_t *b, size_t n)
{
    size_t i;
    for (i = 0; i < n; i++) BtDbg_RxByte(b[i]);
    BtDbg_Poll();
}

static void expect_cap(const uint8_t *exp, size_t en, const char *what)
{
    if (g_cap_len != en || memcmp(g_cap, exp, en) != 0)
        dump_cmp(what, g_cap, g_cap_len, exp, en);
    CK(g_cap_len == en && memcmp(g_cap, exp, en) == 0);
}

/* 在捕获流中按 0x00 分隔查找是否存在某条线缆帧 */
static int cap_has(const uint8_t *exp, size_t en)
{
    size_t i = 0;
    while (i < g_cap_len) {
        size_t start = i;
        while (i < g_cap_len && g_cap[i] != 0x00) i++;
        if (i < g_cap_len) i++;                 /* 含结尾 0x00 */
        if (i - start == en && memcmp(g_cap + start, exp, en) == 0) return 1;
    }
    return 0;
}

/*==============================================================================
 * 测试 1: L1 逐字节 (全部金样)
 *============================================================================*/
static void test_l1_all(void)
{
    int i;
    g_name = "L1";
    for (i = 0; i < g_gn; i++) {
        golden_t *g = &g_g[i];
        uint8_t out[700];
        uint8_t dec[512];
        size_t e, d;
        uint16_t crc;

        g_name = g->name;
        /* 编码 l2 -> wire */
        e = test_wire_encode(g->l2, g->l2n, out, sizeof out);
        if (e != g->wiren || memcmp(out, g->wire, g->wiren) != 0)
            dump_cmp("L1-encode", out, e, g->wire, g->wiren);
        CK(e == g->wiren && memcmp(out, g->wire, g->wiren) == 0);

        /* 解码 wire (去掉结尾 0x00) -> l2 || crc */
        d = btdbg_cobs_decode(g->wire, g->wiren - 1, dec, sizeof dec);
        CK(d == g->l2n + 2);
        if (d == g->l2n + 2) {
            CK(memcmp(dec, g->l2, g->l2n) == 0);
            crc = btdbg_crc16(g->l2, g->l2n);
            CK((uint16_t)((dec[g->l2n] << 8) | dec[g->l2n + 1]) == crc);
        }
    }
    g_name = "L1";
}

/*==============================================================================
 * 测试 2: 请求帧 BuildFrame
 *============================================================================*/
static void test_build_requests(void)
{
    uint8_t out[64], pl[16];
    size_t e, n;
    golden_t *g;

    g_name = "build_req";

    /* list index 0/2/3 */
    {
        struct { const char *nm; uint8_t seq; uint16_t idx; } t[3] = {
            { "list_req_index0", 4, 0 }, { "list_req_index2", 5, 2 }, { "list_req_index3_out_of_range", 6, 3 }
        };
        int k;
        for (k = 0; k < 3; k++) {
            g = G(t[k].nm);
            pl[0] = (uint8_t)(t[k].idx >> 8); pl[1] = (uint8_t)t[k].idx;
            e = BtDbg_BuildFrame(0x12, t[k].seq, pl, 2, out, sizeof out);
            if (!g || e != g->wiren || memcmp(out, g->wire, g->wiren) != 0) dump_cmp("list_req", out, e, g ? g->wire : out, g ? g->wiren : 0);
            CK(g && e == g->wiren && memcmp(out, g->wire, g->wiren) == 0);
        }
    }
    /* ping_req / hello_req: 空载荷 */
    g = G("ping_req");
    e = BtDbg_BuildFrame(0x02, 3, NULL, 0, out, sizeof out);
    CK(g && e == g->wiren && memcmp(out, g->wire, g->wiren) == 0);

    g = G("hello_req");
    e = BtDbg_BuildFrame(0x01, 1, NULL, 0, out, sizeof out);
    CK(g && e == g->wiren && memcmp(out, g->wire, g->wiren) == 0);

    /* set_req: idlen|id|type|value */
    g = G("set_req");
    n = 0;
    pl[n++] = 6; memcpy(pl + n, "POS_KP", 6); n += 6; pl[n++] = BTDBG_F32;
    { float v = 2.4f; uint32_t u; memcpy(&u, &v, 4);
      pl[n++] = (uint8_t)(u >> 24); pl[n++] = (uint8_t)(u >> 16); pl[n++] = (uint8_t)(u >> 8); pl[n++] = (uint8_t)u; }
    e = BtDbg_BuildFrame(0x11, 2, pl, n, out, sizeof out);
    if (!g || e != g->wiren || memcmp(out, g->wire, g->wiren) != 0) dump_cmp("set_req", out, e, g ? g->wire : out, g ? g->wiren : 0);
    CK(g && e == g->wiren && memcmp(out, g->wire, g->wiren) == 0);
}

/*==============================================================================
 * 测试 3: 状态机响应 (喂请求帧 -> 期望响应帧)
 *============================================================================*/
static void test_sm_responses(void)
{
    g_name = "sm_resp";

    /* LIST 0 */
    setup(&g_app, g_params, 3, 0);
    {
        golden_t *req = G("list_req_index0"), *rsp = G("list_resp_index0");
        feed(req->wire, req->wiren);
        expect_cap(rsp->wire, rsp->wiren, "list_resp_index0");
    }
    /* LIST 2 */
    setup(&g_app, g_params, 3, 0);
    {
        golden_t *req = G("list_req_index2"), *rsp = G("list_resp_index2");
        feed(req->wire, req->wiren);
        expect_cap(rsp->wire, rsp->wiren, "list_resp_index2");
    }
    /* LIST 3 -> UNSUPPORTED(2) */
    setup(&g_app, g_params, 3, 0);
    {
        golden_t *req = G("list_req_index3_out_of_range"), *rsp = G("list_resp_unsupported");
        feed(req->wire, req->wiren);
        expect_cap(rsp->wire, rsp->wiren, "list_resp_unsupported");
    }
    /* PING */
    setup(&g_app, g_params, 3, 0);
    {
        golden_t *req = G("ping_req"), *rsp = G("ping_resp");
        feed(req->wire, req->wiren);
        expect_cap(rsp->wire, rsp->wiren, "ping_resp");
    }
    /* SET */
    setup(&g_app, g_params, 3, 0);
    {
        golden_t *req = G("set_req"), *rsp = G("set_resp");
        feed(req->wire, req->wiren);
        expect_cap(rsp->wire, rsp->wiren, "set_resp");
    }
}

/*==============================================================================
 * 测试 4: 直接驱动 API 生成推送帧
 *============================================================================*/
static void test_emits(void)
{
    g_name = "emits";

    /* STATE(FAULT, 4) */
    setup(&g_app, g_params, 3, 0);
    {
        golden_t *g = G("state_report");
        BtDbg_SetState(BTDBG_ST_FAULT, 4);
        expect_cap(g->wire, g->wiren, "state_report");
    }
    /* HEARTBEAT: tick 推进 1000ms */
    setup(&g_app, g_params, 3, 0);
    {
        golden_t *g = G("heartbeat");
        g_tick = 1000;
        BtDbg_Poll();
        expect_cap(g->wire, g->wiren, "heartbeat");
    }
    /* TELEMETRY ch1 */
    setup(&g_app, g_params, 3, 1234);
    {
        golden_t *g = G("telemetry_ch1");
        float v[5] = { 90.0f, 88.5f, 180.0f, 175.0f, 42.0f };
        BtDbg_SendTelemetry(1, v, 5);
        expect_cap(g->wire, g->wiren, "telemetry_ch1");
    }
    /* TELEMETRY ch2 */
    setup(&g_app, g_params, 3, 1234);
    {
        golden_t *g = G("telemetry_ch2");
        float v[3] = { 0.5f, -0.25f, 1.0f };
        BtDbg_SendTelemetry(2, v, 3);
        expect_cap(g->wire, g->wiren, "telemetry_ch2");
    }
}

/*==============================================================================
 * 测试 5: HELLO v1.3 (前 22 字节兼容 + 尾部)
 *============================================================================*/
static void test_hello_v13(void)
{
    golden_t *req, *v12;
    uint8_t dec[300];
    size_t d;
    static const char MODEL[] = "example_car_warman39";

    g_name = "hello_v13";
    setup(&g_app, g_params, 3, 0);
    req = G("hello_req");
    v12 = G("hello_resp");

    feed(req->wire, req->wiren);
    d = btdbg_cobs_decode(g_cap, g_cap_len - 1, dec, sizeof dec);
    CK(d == v12->l2n + 5u + (size_t)strlen(MODEL) + 2u);  /* l2 50 + CRC 2 = 52 */

    /* 前 22 字节 (payload) 除 proto_ver 外逐字节一致 */
    CK(dec[0] == 0x81 && dec[1] == 0x01 && dec[2] == 0x00);
    CK(dec[3] == 0x01 && dec[4] == 0x03);              /* proto_ver 0x0103 */
    {
        size_t i;
        int diffs = 0;
        for (i = 5; i < 25; i++) if (dec[i] != v12->l2[i]) diffs++;
        CK(diffs == 0);                                 /* 5..24 与 v1.2 完全一致 */
    }
    /* 尾部 caps + model_len + model */
    CK(dec[25] == 0x00 && dec[26] == 0x00 && dec[27] == 0x00 && dec[28] == 0x4F);
    CK(dec[29] == (uint8_t)strlen(MODEL));
    CK(memcmp(dec + 30, MODEL, strlen(MODEL)) == 0);

    /* 握手后会话已激活 */
    CK(BtDbg_IsSessionActive() == true);

    /* BuildHelloResp 与状态机输出一致 */
    {
        uint8_t out[300];
        size_t e = BtDbg_BuildHelloResp(1, BTDBG_PROTO_VER, 0x0000004Fu, MODEL, out, sizeof out);
        CK(e == g_cap_len);
        CK(memcmp(out, g_cap, g_cap_len) == 0);
    }
    g_name = "hello_v13";
}

/*==============================================================================
 * 测试 6: 结果码 / 会话 / tx_drops
 *============================================================================*/
static void test_result_codes(void)
{
    uint8_t out[64], dec[64];
    size_t e, d;
    g_name = "result_codes";

    /* 未注册回调 -> 8 (UnknownCmd) */
    setup(&g_app_none, g_params, 3, 0);
    {
        uint8_t pl[8] = { 0, 1, 0,0,0,0, 0,0 };
        e = BtDbg_BuildFrame(0x32, 9, pl, 8, out, sizeof out);
        CK(e > 0);
        cap_reset(); feed(out, e);
        d = btdbg_cobs_decode(g_cap, g_cap_len - 1, dec, sizeof dec);
        CK(d >= 3 && dec[2] == BTDBG_E_UNKNOWN_CMD);
    }
    /* SAVE 不可持久化 (RAM 参数) -> 3 */
    setup(&g_app, g_params, 3, 0);
    {
        uint8_t pl[7];
        pl[0] = 6; memcpy(pl + 1, "POS_KP", 6);
        e = BtDbg_BuildFrame(0x13, 7, pl, 7, out, sizeof out);
        cap_reset(); feed(out, e);
        d = btdbg_cobs_decode(g_cap, g_cap_len - 1, dec, sizeof dec);
        CK(d >= 3 && dec[2] == BTDBG_E_NOPERSIST);
    }
    /* 非 IDLE 态写 W_IDLE 参数 -> 4 (StateNotAllowed) */
    setup(&g_app, g_params_ext, 1, 0);
    {
        uint8_t full[13];                            /* idlen|id(7)|type|value(4) */
        BtDbg_SetState(BTDBG_ST_RUNNING, 0);
        full[0] = 7; memcpy(full + 1, "IDLE_KP", 7); full[8] = BTDBG_F32;
        full[9] = 0x3f; full[10] = 0x80; full[11] = 0x00; full[12] = 0x00;  /* 1.0f */
        e = BtDbg_BuildFrame(0x11, 8, full, 13, out, sizeof out);
        cap_reset(); feed(out, e);
        d = btdbg_cobs_decode(g_cap, g_cap_len - 1, dec, sizeof dec);
        CK(d >= 3 && dec[2] == BTDBG_E_STATE);
    }
    /* tx_drops: 写环满返回 false 时累加 */
    setup(&g_app, g_params, 3, 0);
    {
        uint32_t before = BtDbg_GetTxDrops();
        g_cap_ret = false;
        BtDbg_SetState(BTDBG_ST_FAULT, 1);      /* 发送被丢弃 */
        g_cap_ret = true;
        CK(BtDbg_GetTxDrops() == before + 1u);
    }
}

/*==============================================================================
 * 测试 7: 看门狗状态机
 *============================================================================*/
static uint8_t motor_wire(uint8_t seq, uint8_t mode, uint8_t *out, size_t cap)
{
    uint8_t pl[8];
    float t = 100.0f; uint32_t u; memcpy(&u, &t, 4);
    pl[0] = 0; pl[1] = mode;
    pl[2] = (uint8_t)(u >> 24); pl[3] = (uint8_t)(u >> 16); pl[4] = (uint8_t)(u >> 8); pl[5] = (uint8_t)u;
    pl[6] = 0; pl[7] = 0;
    return (uint8_t)BtDbg_BuildFrame(0x32, seq, pl, 8, out, cap);
}

static void test_watchdog(void)
{
    uint8_t out[64], exp[4];
    g_name = "watchdog";

    /* 武装: mode!=0 成功 */
    setup(&g_app, g_params, 3, 0);
    CK(BtDbg_IsWatchdogArmed() == false);
    { uint8_t n = motor_wire(1, 1, out, sizeof out); cap_reset(); feed(out, n); }
    CK(BtDbg_IsWatchdogArmed() == true);

    /* 解除: NotifyMotionDone */
    BtDbg_NotifyMotionDone();
    CK(BtDbg_IsWatchdogArmed() == false);

    /* 解除: mode==0 */
    { uint8_t n = motor_wire(2, 1, out, sizeof out); cap_reset(); feed(out, n); }
    CK(BtDbg_IsWatchdogArmed() == true);
    { uint8_t n = motor_wire(3, 0, out, sizeof out); cap_reset(); feed(out, n); }
    CK(BtDbg_IsWatchdogArmed() == false);

    /* 解除: CMD_ESTOP */
    { uint8_t n = motor_wire(4, 1, out, sizeof out); cap_reset(); feed(out, n); }
    CK(BtDbg_IsWatchdogArmed() == true);
    { uint8_t n = (uint8_t)BtDbg_BuildFrame(0x31, 5, NULL, 0, out, sizeof out); cap_reset(); feed(out, n); }
    CK(BtDbg_IsWatchdogArmed() == false);

    /* 超时: 武装后 1500ms 无喂狗 -> on_estop + STATE(IDLE,0x07) */
    setup(&g_app, g_params, 3, 0);
    { uint8_t n = motor_wire(6, 1, out, sizeof out); cap_reset(); feed(out, n); }
    CK(BtDbg_IsWatchdogArmed() == true);
    g_estop_calls = 0;
    g_tick += 1500;
    cap_reset();
    BtDbg_Poll();
    CK(g_estop_calls == 1);
    CK(BtDbg_IsWatchdogArmed() == false);
    exp[0] = 0x40; exp[1] = 0x00; exp[2] = (uint8_t)BTDBG_ST_IDLE; exp[3] = BTDBG_R_WDG_TIMEOUT;
    {
        uint8_t w[8]; size_t e = test_wire_encode(exp, 4, w, sizeof w);
        CK(cap_has(w, e));
    }

    /* 任意校验通过帧喂狗: 武装后持续喂, 不超时 */
    setup(&g_app, g_params, 3, 0);
    { uint8_t n = motor_wire(7, 1, out, sizeof out); cap_reset(); feed(out, n); }
    {
        int k;
        for (k = 0; k < 6; k++) {
            uint8_t n = (uint8_t)BtDbg_BuildFrame(0x02, (uint8_t)(k + 10), NULL, 0, out, sizeof out);
            g_tick += 1200;                        /* 每次间隔 < 1500 */
            cap_reset(); feed(out, n);
            CK(BtDbg_IsWatchdogArmed() == true);
        }
    }
    g_name = "watchdog";
}

/*==============================================================================
 * 测试 8: 金样 Schema 所需状态帧集 (IDLE 0x02/0x07/0x08, FAULT 0x10/0x11/0x12)
 *============================================================================*/
static void check_state_frame(btdbg_state_t st, uint8_t reason)
{
    uint8_t raw[4], wire[16];
    size_t e;
    btdbg_state_t other = (st == BTDBG_ST_IDLE) ? BTDBG_ST_FAULT : BTDBG_ST_IDLE;

    BtDbg_SetState(other, 0);          /* 制造状态跃迁 */
    cap_reset();
    BtDbg_SetState(st, reason);
    raw[0] = 0x40; raw[1] = 0x00; raw[2] = (uint8_t)st; raw[3] = reason;
    e = test_wire_encode(raw, 4, wire, sizeof wire);
    expect_cap(wire, e, "state_frame");
}

static void test_state_frame_set(void)
{
    g_name = "state_frames";
    setup(&g_app, g_params, 3, 0);
    check_state_frame(BTDBG_ST_IDLE,  BTDBG_R_ESTOP_HOST);     /* 0x02 */
    check_state_frame(BTDBG_ST_IDLE,  BTDBG_R_WDG_TIMEOUT);    /* 0x07 */
    check_state_frame(BTDBG_ST_IDLE,  BTDBG_R_ESTOP_LOCAL);    /* 0x08 */
    check_state_frame(BTDBG_ST_FAULT, BTDBG_R_FAULT_NO_FB);    /* 0x10 */
    check_state_frame(BTDBG_ST_FAULT, BTDBG_R_FAULT_STALL);    /* 0x11 */
    check_state_frame(BTDBG_ST_FAULT, BTDBG_R_FAULT_LIMIT);    /* 0x12 */
}

static void test_same_state_reason_frame(void)
{
    uint8_t raw[4] = { BTDBG_EVT_STATE, 0x00u, (uint8_t)BTDBG_ST_IDLE,
                       BTDBG_R_MOTION_TIMEOUT };
    uint8_t wire[16];
    size_t e;

    g_name = "same_state_reason";
    setup(&g_app, g_params, 3, 0);
    BtDbg_SetState(BTDBG_ST_IDLE, BTDBG_R_MOTION_TIMEOUT);
    e = test_wire_encode(raw, sizeof raw, wire, sizeof wire);
    expect_cap(wire, e, "same_state_reason_frame");
}

/*==============================================================================
 * main
 *============================================================================*/
int main(int argc, char **argv)
{
    const char *path = (argc > 1) ? argv[1] : "tests/host/fixtures_v12/v12_golden.json";

    if (!load_goldens(path)) { fprintf(stderr, "load goldens failed: %s\n", path); return 2; }
    printf("loaded %d golden frames from %s\n", g_gn, path);
    if (g_gn != 16) { fprintf(stderr, "expected 16 goldens, got %d\n", g_gn); return 2; }

    test_l1_all();
    test_build_requests();
    test_sm_responses();
    test_emits();
    test_hello_v13();
    test_result_codes();
    test_watchdog();
    test_state_frame_set();
    test_same_state_reason_frame();

    if (g_fail == 0) { printf("ALL PASS (%d goldens)\n", g_gn); return 0; }
    fprintf(stderr, "%d CHECK(s) FAILED\n", g_fail);
    return 1;
}
