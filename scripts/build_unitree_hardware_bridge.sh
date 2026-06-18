#!/usr/bin/env bash
#
# 文件作用：
# 编译 Dogwalk 实机硬件桥接程序。
#
# 使用边界：
# 需要本地存在 third_party/unitree_sdk2 和 third_party/Robot_arm/D1_SDK。
#
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cmake -S "$ROOT_DIR/apps/unitree_hardware_bridge" -B "$ROOT_DIR/build/unitree_hardware_bridge" \
  -DUNITREE_SDK2_DIR="$ROOT_DIR/third_party/unitree_sdk2" \
  -DD1_SDK_DIR="$ROOT_DIR/third_party/Robot_arm/D1_SDK"
cmake --build "$ROOT_DIR/build/unitree_hardware_bridge" -j"$(nproc)"

