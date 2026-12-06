#!/usr/bin/env bash
# 宿主桩测试: 编译并运行 port_example_car 的 hook 分发/越界码/急停 reason 验证.
# 用法: 在仓库根目录执行  bash tests/host/run_host_tests.sh
set -euo pipefail

cd "$(dirname "$0")/../.."

OUT="$(mktemp -d)/t_port"

gcc -Wall -Wextra -Werror -std=c99 \
    -DPORT_HOST_TEST -DDEBUG_VISION_ENABLE=1 \
    -I User/Tool -I User/Tool/btdbg_core -I tests/host/stubs \
    User/Tool/port_example_car.c \
    User/Tool/params_example_car.c \
    tests/host/stubs/port_host_stubs.c \
    tests/host/test_port_example_car.c \
    -o "$OUT"

"$OUT"
echo "host tests OK"

# 真实核心 + 完整 COBS/CRC 协议帧 (用例 4): 链接 btdbg_core 而非核心桩.
OUT_PROTO="$(mktemp -d)/t_port_proto"

gcc -Wall -Wextra -Werror -std=c99 \
    -DPORT_HOST_TEST -DDEBUG_VISION_ENABLE=1 -DBTDBG_HOST_REAL_CORE \
    -I User/Tool -I User/Tool/btdbg_core -I tests/host/stubs \
    User/Tool/port_example_car.c \
    User/Tool/params_example_car.c \
    User/Tool/btdbg_core/btdbg_core.c \
    User/Tool/btdbg_core/btdbg_cobs.c \
    User/Tool/btdbg_core/btdbg_crc16.c \
    tests/host/stubs/port_host_stubs.c \
    tests/host/test_port_example_car.c \
    -o "$OUT_PROTO"

"$OUT_PROTO"
echo "host protocol tests OK"

# 真实驱动 + UART + HOLD 状态机; 只桩 HAL 边界, 包装 vsnprintf 检查运行帧不格式化。
OUT_DRIVER="$(mktemp -d)/t_at8236"
gcc -Wall -Wextra -Werror -std=c11 \
    -I tests/host/stubs/driver -I User/Device/AT8236_driver \
    -I User/Middleware/Driver/UART -I User/Module/Chassis -I User/APP \
    User/Device/AT8236_driver/at8236.c \
    User/Middleware/Driver/UART/drv_uart.c \
    User/Module/Chassis/chassis.c User/Module/Chassis/chassis_motion.c \
    tests/host/test_at8236.c -Wl,--wrap=vsnprintf -lm -o "$OUT_DRIVER"
"$OUT_DRIVER"
echo "host real driver tests OK"

# 保留协议核心的全部既有 v1.2/v1.3 金样与行为回归。
OUT_GOLDEN="$(mktemp -d)/t_core_golden"
gcc -Wall -Wextra -Werror -std=c99 -I User/Tool/btdbg_core \
    User/Tool/btdbg_core/btdbg_core.c \
    User/Tool/btdbg_core/btdbg_cobs.c \
    User/Tool/btdbg_core/btdbg_crc16.c \
    tests/host/test_btdbg_core_golden.c -o "$OUT_GOLDEN"
"$OUT_GOLDEN" tests/host/fixtures_v12/v12_golden.json

# 真实 Chassis 外控模式: Task 仍处理反馈/里程/停车, 普通周期轮速输出受门控.
OUT_EXTERNAL="$(mktemp -d)/t_chassis_external"
gcc -Wall -Wextra -Werror -std=c99 \
    -DPORT_CHASSIS_EXTERNAL_TEST -DCHASSIS_ENABLE_AT8236=0 \
    -I User/Module/Chassis \
    User/Module/Chassis/chassis.c tests/host/test_port_example_car.c \
    -lm -o "$OUT_EXTERNAL"
"$OUT_EXTERNAL"
echo "host chassis external-control tests OK"

# 独立自动 20cm 状态机: 使用假时钟/反馈，不驱动实物.
OUT_D20="$(mktemp -d)/t_debug_chassis_20cm"
gcc -Wall -Wextra -Werror -std=c11 -I User/APP \
    User/APP/debug_chassis_20cm.c tests/host/test_debug_chassis_20cm.c \
    -o "$OUT_D20"
"$OUT_D20"
echo "host Debug20cm state-machine tests OK"

# 逐轮编码器方向标定: 纯逻辑/假计数, 不驱动实物.
OUT_ENCDIR="$(mktemp -d)/t_debug_encoder_dir"
gcc -Wall -Wextra -Werror -std=c11 -I User/APP \
    User/APP/debug_encoder_dir.c tests/host/test_debug_encoder_dir.c \
    -o "$OUT_ENCDIR"
"$OUT_ENCDIR"
echo "host encoder-direction tests OK"

# 逐轮转向 + A/B 相序状态机: 假 PWM/假计数, 不驱动实物.
OUT_WPROBE="$(mktemp -d)/t_debug_wheel_probe"
gcc -Wall -Wextra -Werror -std=c11 -I User/APP \
    User/APP/debug_wheel_probe.c tests/host/test_debug_wheel_probe.c \
    -o "$OUT_WPROBE"
"$OUT_WPROBE"
echo "host wheel-probe tests OK"

# 只停车恢复: 终态仍重发 PWM 零输出, 重复 X/忙重试/反馈停转检查.
OUT_STOP_GUARD="$(mktemp -d)/t_debug_stop_guard"
gcc -Wall -Wextra -Werror -std=c11 -I User/APP \
    User/APP/debug_stop_guard.c tests/host/test_debug_stop_guard.c \
    -o "$OUT_STOP_GUARD"
"$OUT_STOP_GUARD"

# 单通道低速闭环探测状态机: 单脉冲、超时停车和中止后不重试.
OUT_SPEED_PROBE="$(mktemp -d)/t_debug_speed_probe"
gcc -Wall -Wextra -Werror -std=c11 -I User/APP \
    User/APP/debug_speed_probe.c tests/host/test_debug_speed_probe.c \
    -o "$OUT_SPEED_PROBE"
"$OUT_SPEED_PROBE"

# 台架命令解析: 语法、默认值、越界拒绝.
OUT_BENCH_CMD="$(mktemp -d)/t_bench_cmd"
gcc -Wall -Wextra -Werror -std=c11 -I User/APP \
    User/APP/bench_cmd.c tests/host/test_bench_cmd.c \
    -o "$OUT_BENCH_CMD"
"$OUT_BENCH_CMD"

OUT_CAR4_CMD="$(mktemp -d)/t_car4_cmd"
gcc -Wall -Wextra -Werror -std=c11 -DAPP_CAR4=1 -I User/APP \
    User/APP/bench_cmd.c tests/host/test_bench_cmd.c \
    -o "$OUT_CAR4_CMD"
"$OUT_CAR4_CMD"

# 串口启动/中止门控: 行结束符忽略、非 G/R 字节锁存中止、溢出即中止.
OUT_SERIAL_GATE="$(mktemp -d)/t_debug_serial_gate"
gcc -Wall -Wextra -Werror -std=c11 -I User/APP \
    User/APP/debug_serial_gate.c tests/host/test_debug_serial_gate.c \
    -o "$OUT_SERIAL_GATE"
"$OUT_SERIAL_GATE"

# 前进负计数的实车反馈方向回归, 不依赖速度指令符号.
OUT_FORWARD="$(mktemp -d)/t_chassis_forward"
gcc -Wall -Wextra -Werror -std=c11 -DCHASSIS_ENABLE_AT8236=0 \
    -I tests/host/stubs/driver -I User/Device/AT8236_driver \
    -I User/Middleware/Driver/UART -I User/Module/Chassis -I User/APP \
    User/Module/Chassis/chassis.c tests/host/test_chassis_forward_odometry.c \
    -lm -o "$OUT_FORWARD"
"$OUT_FORWARD"
