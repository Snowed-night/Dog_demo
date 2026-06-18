#!/usr/bin/env bash
#
# 文件作用：
# 在没有真实机器狗和机械臂的情况下运行 Dogwalk 主状态机。
#
# 使用边界：
# 该脚本用于验证任务编排，不会连接任何硬件。
#
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"
python3 -m apps.dogwalk_state_machine \
  --config "$ROOT_DIR/configs/task/dogwalk_task.example.json" \
  --backend dry-run "$@"

