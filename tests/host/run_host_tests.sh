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
