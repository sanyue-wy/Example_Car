/*
 * export_v13_goldens.c - v1.3 金样导出器 (docs/v13_golden_frames.json)
 *
 * 严禁手写金样帧: 本程序链接真实核心 (btdbg_core), 请求帧由 BtDbg_BuildFrame
 * 产出线缆, 响应/推送帧由核心状态机自身产出, 再 COBS 反解出 L2 打印 JSON.
 *
 * 用法: export_v13_goldens <source_sha_40hex>  >  docs/v13_golden_frames.json
 */
#include "btdbg_core.h"
#include "btdbg_cobs.h"

#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* ---- 假 HAL: 捕获核心发出的线缆帧 ---- */
#define CAP_MAX 16
static uint8_t  g_cap[CAP_MAX][512];
static uint16_t g_cap_len[CAP_MAX];
static int      g_cap_n;

static bool cap_write(const uint8_t *f, uint16_t len, bool pri)
{
    (void)pri;
    if (g_cap_n < CAP_MAX && len <= 511u) { memcpy(g_cap[g_cap_n], f, len); g_cap_len[g_cap_n] = len; g_cap_n++; }
    return true;
}
static uint32_t cap_tick(void) { return 1000u; }

/* ---- 假 AppHooks ---- */
static uint8_t h_estop(void) { return BTDBG_OK; }
static uint8_t h_motor(uint8_t id, uint8_t mode, float t, uint16_t to)
{ (void)mode; (void)t; (void)to; return (id <= 3u || id == 4u) ? BTDBG_OK : BTDBG_E_RANGE; }
static uint8_t h_servo(uint8_t id, float ang, uint16_t dur, float *clamped)
{ (void)id; (void)dur; if (clamped) *clamped = ang; return BTDBG_OK; }
static uint8_t h_chassis(uint8_t m, float v, float s, uint16_t to)
{ (void)m; (void)v; (void)s; (void)to; return BTDBG_OK; }

static const BtDbg_HalOps_t   g_hal = { cap_write, cap_tick, NULL, NULL };
static const BtDbg_AppHooks_t g_app = {
    "example_car_warman39", 0x48u, h_estop, h_motor, h_servo, h_chassis
};

static void put_f32(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, 4);
    p[0]=(uint8_t)(u>>24); p[1]=(uint8_t)(u>>16); p[2]=(uint8_t)(u>>8); p[3]=(uint8_t)u; }
static void put_u16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)(v>>8); p[1]=(uint8_t)v; }

static int g_first = 1;
static void print_entry(const char *name, const char *fields,
                        const uint8_t *l2, int l2n,
                        const uint8_t *wire, int wlen, const char *note)
{
    printf("%s\n    { \"name\": \"%s\", \"fields\": %s, \"l2_hex\": \"", g_first ? "" : ",", name, fields);
    g_first = 0;
    for (int i = 0; i < l2n; i++) printf("%02x", l2[i]);
    printf("\", \"wire_hex\": \"");
    for (int i = 0; i < wlen; i++) printf("%02x", wire[i]);
    printf("\", \"note\": \"%s\" }", note);
}

/* 请求帧: 由 BuildFrame 产出真实线缆 */
static void emit_req(const char *name, const char *fields, uint8_t cmd, uint8_t seq,
                     const uint8_t *pl, size_t pln, const char *note)
{
    uint8_t wire[512], l2[300];
    size_t e = BtDbg_BuildFrame(cmd, seq, pl, pln, wire, sizeof wire);
    l2[0] = cmd; l2[1] = seq; if (pln) memcpy(l2 + 2, pl, pln);
    print_entry(name, fields, l2, (int)(2u + pln), wire, (int)e, note);
}

static int feed(uint8_t cmd, uint8_t seq, const uint8_t *pl, size_t pln)
{
    uint8_t wire[512];
    size_t e; int i;
    g_cap_n = 0;
    e = BtDbg_BuildFrame(cmd, seq, pl, pln, wire, sizeof wire);
    if (e == 0) return -1;
    for (i = 0; i < (int)e; i++) BtDbg_RxByte(wire[i]);
    BtDbg_Poll();
    return (g_cap_n > 0) ? (g_cap_n - 1) : -1;
}

/* 响应帧: 喂请求, 捕获核心产出的响应 */
static void emit_resp(const char *name, const char *fields, uint8_t cmd, uint8_t seq,
                      const uint8_t *pl, size_t pln, const char *note)
{
    int cap = feed(cmd, seq, pl, pln);
    uint8_t l2[300]; int n = -1;
    if (cap >= 0) { uint8_t dec[300];
        size_t d = btdbg_cobs_decode(g_cap[cap], (size_t)g_cap_len[cap] - 1u, dec, sizeof dec);
        if (d >= 2u) { memcpy(l2, dec, d - 2u); n = (int)(d - 2u); } }
    print_entry(name, fields, l2, n, cap >= 0 ? g_cap[cap] : NULL,
                cap >= 0 ? g_cap_len[cap] : 0, note);
}

/* 推送帧: 调 API 后从 g_cap 取最后一帧 */
static void emit_cap(const char *name, const char *fields, const char *note)
{
    uint8_t l2[300]; int n = -1;
    if (g_cap_n > 0) { uint8_t dec[300];
        size_t d = btdbg_cobs_decode(g_cap[g_cap_n-1], (size_t)g_cap_len[g_cap_n-1] - 1u, dec, sizeof dec);
        if (d >= 2u) { memcpy(l2, dec, d - 2u); n = (int)(d - 2u); } }
    print_entry(name, fields, l2, n, g_cap_n > 0 ? g_cap[g_cap_n-1] : NULL,
                g_cap_n > 0 ? g_cap_len[g_cap_n-1] : 0, note);
}

int main(int argc, char **argv)
{
    const char *sha = (argc > 1) ? argv[1] : "";
    BtDbg_Config_t cfg;
    uint8_t pl[32];
    float v[8];

    memset(&cfg, 0, sizeof cfg);
    cfg.hal = &g_hal; cfg.app = &g_app;
    cfg.fw_ver = 0x0001u; cfg.pset_ver = BTDBG_PROTO_VER; cfg.watchdog_ms = 1500u;
    for (int i = 0; i < 12; i++) cfg.uid[i] = (uint8_t)(0x11 + i);
    BtDbg_Init(&cfg);

    printf("{\n  \"schema\": \"btdbg-golden-v1.3\",\n");
    printf("  \"source_tag\": \"btdbg-sdk-ready\",\n");
    printf("  \"source_sha\": \"%s\",\n  \"frames\": [", sha);

    /* 1 HELLO v1.3 响应 */
    emit_resp("hello_resp_v13_example_car",
              "{ \"proto_ver\": 259, \"caps\": 79, \"device_model\": \"example_car_warman39\" }",
              0x01, 0x01, NULL, 0, "HELLO v1.3 响应 (caps=0x4F + 尾部 model)");

    /* 2 0x31 ESTOP */
    emit_req("estop_req", "{ \"cmd\": 49, \"payload_len\": 0 }", 0x31, 0x02, NULL, 0, "0x31 请求 (空载荷)");
    emit_resp("estop_resp", "{ \"result\": 0 }", 0x31, 0x02, NULL, 0, "0x31 成功响应");

    /* 3 0x32 MOTOR_CTRL */
    pl[0] = 0; pl[1] = 1; put_f32(pl + 2, 100.0f); put_u16(pl + 6, 1000);
    emit_req("motor_req", "{ \"motor_id\": 0, \"mode\": 1, \"target\": 100.0, \"timeout_ms\": 1000 }", 0x32, 0x03, pl, 8, "0x32 请求");
    emit_resp("motor_resp", "{ \"result\": 0, \"motor_id\": 0, \"mode\": 1 }", 0x32, 0x03, pl, 8, "0x32 成功响应");

    /* 4 0x33 SERVO_CTRL */
    pl[0] = 0; put_f32(pl + 1, 135.0f); put_u16(pl + 5, 0);
    emit_req("servo_req", "{ \"servo_id\": 0, \"angle_deg\": 135.0, \"duration_ms\": 0 }", 0x33, 0x04, pl, 7, "0x33 请求");
    emit_resp("servo_resp", "{ \"result\": 0, \"servo_id\": 0, \"clamped_deg\": 135.0 }", 0x33, 0x04, pl, 7, "0x33 成功响应");

    /* 5 0x34 CHASSIS_MOVE */
    pl[0] = 1; put_f32(pl + 1, 200.0f); put_f32(pl + 5, 150.0f); put_u16(pl + 9, 1000);
    emit_req("chassis_req", "{ \"mode\": 1, \"value\": 200.0, \"speed\": 150.0, \"timeout_ms\": 1000 }", 0x34, 0x05, pl, 11, "0x34 请求");
    emit_resp("chassis_resp", "{ \"result\": 0, \"mode\": 1 }", 0x34, 0x05, pl, 11, "0x34 成功响应");

    /* 6 错误响应 OutOfRange */
    pl[0] = 9; pl[1] = 1; put_f32(pl + 2, 10.0f); put_u16(pl + 6, 100);
    emit_resp("err_range_resp", "{ \"cmd\": 50, \"motor_id\": 9, \"result\": 1 }", 0x32, 0x06, pl, 8, "0x32 越界 -> result=1");

    /* 7 错误响应 UnknownCmd */
    emit_resp("err_unknowncmd_resp", "{ \"cmd\": 127, \"result\": 8 }", 0x7F, 0x07, NULL, 0, "未知命令 -> result=8");

    /* 8 状态推送 (SetState 对同态去重, 故先弹到 RUNNING 再推目标态) */
#define STATE_FRAME(nm, fld, st, rsn, nt) do {      \
        g_cap_n = 0; BtDbg_SetState(BTDBG_ST_RUNNING, 0x00); \
        g_cap_n = 0; BtDbg_SetState(st, rsn);       \
        emit_cap(nm, fld, nt); } while (0)

    STATE_FRAME("state_idle_reason02", "{ \"state\": 1, \"reason\": 2 }",
                BTDBG_ST_IDLE, BTDBG_R_ESTOP_HOST, "CMD_STATE(IDLE,0x02)");
    STATE_FRAME("state_idle_reason07", "{ \"state\": 1, \"reason\": 7 }",
                BTDBG_ST_IDLE, BTDBG_R_WDG_TIMEOUT, "CMD_STATE(IDLE,0x07)");
    STATE_FRAME("state_idle_reason08", "{ \"state\": 1, \"reason\": 8 }",
                BTDBG_ST_IDLE, BTDBG_R_ESTOP_LOCAL, "CMD_STATE(IDLE,0x08)");
    STATE_FRAME("state_fault_reason10", "{ \"state\": 6, \"reason\": 16 }",
                BTDBG_ST_FAULT, BTDBG_R_FAULT_NO_FB, "CMD_STATE(FAULT,0x10)");
    STATE_FRAME("state_fault_reason11", "{ \"state\": 6, \"reason\": 17 }",
                BTDBG_ST_FAULT, BTDBG_R_FAULT_STALL, "CMD_STATE(FAULT,0x11)");
    STATE_FRAME("state_fault_reason12", "{ \"state\": 6, \"reason\": 18 }",
                BTDBG_ST_FAULT, BTDBG_R_FAULT_LIMIT, "CMD_STATE(FAULT,0x12)");
#undef STATE_FRAME

    /* 9 遥测 */
    for (int i = 0; i < 7; i++) v[i] = (float)(i + 1);
    g_cap_n = 0; BtDbg_SendTelemetry(BTDBG_CH_DIAG, v, 7);
    emit_cap("telem_ch10_diag", "{ \"ch\": 16, \"n\": 7 }", "CMD_TELEMETRY ch=0x10");
    v[0]=0.0f; v[1]=100.0f; v[2]=99.0f; v[3]=12.5f; v[4]=40.0f;
    g_cap_n = 0; BtDbg_SendTelemetry(BTDBG_CH_MOTOR1, v, 5);
    emit_cap("telem_ch11_motor1", "{ \"ch\": 17, \"n\": 5 }", "CMD_TELEMETRY ch=0x11");
    v[0]=135.0f; v[1]=135.0f; v[2]=10.0f; v[3]=10.0f;
    g_cap_n = 0; BtDbg_SendTelemetry(BTDBG_CH_SERVO, v, 4);
    emit_cap("telem_ch12_servo", "{ \"ch\": 18, \"n\": 4 }", "CMD_TELEMETRY ch=0x12");

    printf("\n  ]\n}\n");
    return 0;
}
