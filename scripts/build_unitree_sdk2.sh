#!/usr/bin/env bash
#
# 文件作用：
# 一键编译第三方 unitree_sdk2，用于 Go2 和机械臂相关本地测试。
#
# 使用边界：
# 这里只负责构建第三方依赖，不包含主项目业务逻辑。
#
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SDK_DIR="$ROOT_DIR/third_party/unitree_sdk2"

cmake -S "$SDK_DIR" -B "$SDK_DIR/build"
cmake --build "$SDK_DIR/build" -j"$(nproc)"

echo "Built Unitree SDK2. Binaries are in:"
echo "$SDK_DIR/build/bin"
