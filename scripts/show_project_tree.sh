#!/usr/bin/env bash
#
# 文件作用：
# 输出项目目录树的精简视图，便于检查目录结构和交付内容。
#
# 使用边界：
# 这里只读目录，不做任何文件修改。
#
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
find "$ROOT_DIR" -maxdepth 2 -mindepth 1 \
  -not -path "$ROOT_DIR/third_party/IsaacLab/*" \
  -not -path "$ROOT_DIR/third_party/unitree_sdk2/*" \
  -not -path "$ROOT_DIR/third_party/Robot_arm/*" \
  -printf '%y %p\n' | sort
