#!/usr/bin/env bash
# 宿主桩测试: 编译并运行 port_example_car 的 hook 分发/越界码/急停 reason 验证.
# 用法: 在仓库根目录执行  bash tests/host/run_host_tests.sh
set -euo pipefail

cd "$(dirname "$0")/../.."

OUT="$(mktemp -d)/t_port"

gcc -Wall -Wextra -Werror -std=c99 \
    -DPORT_HOST_TEST -DDEBUG_VISION_ENABLE=1 \
    -I User/Device/Tool/BtDbg -I User/Device/Tool/BtDbg/btdbg_core -I tests/host/stubs \
    User/Device/Tool/BtDbg/port_example_car.c \
    User/Device/Tool/BtDbg/params_example_car.c \
    tests/host/stubs/port_host_stubs.c \
    tests/host/test_port_example_car.c \
    -o "$OUT"

"$OUT"
echo "host tests OK"

# 真实核心 + 完整 COBS/CRC 协议帧 (用例 4): 链接 btdbg_core 而非核心桩.
OUT_PROTO="$(mktemp -d)/t_port_proto"

gcc -Wall -Wextra -Werror -std=c99 \
    -DPORT_HOST_TEST -DDEBUG_VISION_ENABLE=1 -DBTDBG_HOST_REAL_CORE \
    -I User/Device/Tool/BtDbg -I User/Device/Tool/BtDbg/btdbg_core -I tests/host/stubs \
    User/Device/Tool/BtDbg/port_example_car.c \
    User/Device/Tool/BtDbg/params_example_car.c \
    User/Device/Tool/BtDbg/btdbg_core/btdbg_core.c \
    User/Device/Tool/BtDbg/btdbg_core/btdbg_cobs.c \
    User/Device/Tool/BtDbg/btdbg_core/btdbg_crc16.c \
    tests/host/stubs/port_host_stubs.c \
    tests/host/test_port_example_car.c \
    -o "$OUT_PROTO"

"$OUT_PROTO"
echo "host protocol tests OK"

# 真实驱动 + UART + HOLD 状态机; 只桩 HAL 边界, 包装 vsnprintf 检查运行帧不格式化。
OUT_DRIVER="$(mktemp -d)/t_at8236"
gcc -Wall -Wextra -Werror -std=c11 \
    -I tests/host/stubs/driver -I User/Device/AT8236_driver \
    -I User/Middleware/Driver/UART -I User/Module/Chassis -I User/APP -I User/APP/app \
    User/Device/AT8236_driver/at8236.c \
    User/Middleware/Driver/UART/drv_uart.c \
    User/Module/Chassis/chassis.c User/Module/Chassis/chassis_motion.c \
    tests/host/test_at8236.c -Wl,--wrap=vsnprintf -lm -o "$OUT_DRIVER"
"$OUT_DRIVER"
echo "host real driver tests OK"

# 保留协议核心的全部既有 v1.2/v1.3 金样与行为回归。
OUT_GOLDEN="$(mktemp -d)/t_core_golden"
gcc -Wall -Wextra -Werror -std=c99 -I User/Device/Tool/BtDbg/btdbg_core \
    User/Device/Tool/BtDbg/btdbg_core/btdbg_core.c \
    User/Device/Tool/BtDbg/btdbg_core/btdbg_cobs.c \
    User/Device/Tool/BtDbg/btdbg_core/btdbg_crc16.c \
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

# 只停车恢复: 终态仍重发 PWM 零输出, 重复 X/忙重试/反馈停转检查.
OUT_STOP_GUARD="$(mktemp -d)/t_debug_stop_guard"
gcc -Wall -Wextra -Werror -std=c11 -I User/APP -I User/APP/debug/module \
    User/APP/debug/module/debug_stop_guard.c tests/host/test_debug_stop_guard.c \
    -o "$OUT_STOP_GUARD"
"$OUT_STOP_GUARD"

# 台架命令解析: 语法、默认值、越界拒绝.
OUT_BENCH_CMD="$(mktemp -d)/t_bench_cmd"
gcc -Wall -Wextra -Werror -std=c11 -I User/Middleware/Algorithm/bench_cmd \
    User/Middleware/Algorithm/bench_cmd/bench_cmd.c tests/host/test_bench_cmd.c \
    -o "$OUT_BENCH_CMD"
"$OUT_BENCH_CMD"

# 日常控制台集成：真实解析和状态机，桩化时钟、串口和执行器。
OUT_DEBUG_BENCH="$(mktemp -d)/t_debug_bench"
gcc -Wall -Wextra -Werror -std=c11 -Dbench_debug=1 \
    -I User/APP -I User/APP/app -I User/APP/debug/module -I User/Middleware/Algorithm/bench_cmd -I tests/host/stubs/driver \
    -I User/Module/Chassis -I User/Module/Bucket -I User/Module/Lift -I User/Module/Elevating \
    -I User/Device/AT8236_driver -I User/Device/DC_Motor -I User/Device/Encode_motor \
    -I User/Middleware/Driver/UART -I User/Middleware/Driver/PWM \
    -I User/Middleware/Driver/ENCODER -I User/Middleware/Algorithm/Controller \
    User/APP/debug/module/debug_bench.c User/Middleware/Algorithm/bench_cmd/bench_cmd.c User/APP/debug/module/debug_stop_guard.c \
    tests/host/test_debug_bench.c -o "$OUT_DEBUG_BENCH"
"$OUT_DEBUG_BENCH"

# 前进负计数的实车反馈方向回归, 不依赖速度指令符号.
OUT_FORWARD="$(mktemp -d)/t_chassis_forward"
gcc -Wall -Wextra -Werror -std=c11 -DCHASSIS_ENABLE_AT8236=0 \
    -I tests/host/stubs/driver -I User/Device/AT8236_driver \
    -I User/Middleware/Driver/UART -I User/Module/Chassis -I User/APP -I User/APP/app \
    User/Module/Chassis/chassis.c tests/host/test_chassis_forward_odometry.c \
    -lm -o "$OUT_FORWARD"
"$OUT_FORWARD"
