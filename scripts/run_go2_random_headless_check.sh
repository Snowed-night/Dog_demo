#!/usr/bin/env bash
#
# 文件作用：
# 用 IsaacLab 自带随机策略做 Go2 headless 冒烟检查。
#
# 使用边界：
# 该脚本只用于快速确认环境可运行，不代表项目主线策略。
#
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ISAACLAB_DIR="$ROOT_DIR/third_party/IsaacLab"

cd "$ISAACLAB_DIR"
timeout 90s env TERM=xterm ./isaaclab.sh -p scripts/environments/random_agent.py \
  --task Isaac-Velocity-Flat-Unitree-Go2-Play-v0 \
  --num_envs 1 \
  --headless \
  --rendering_mode performance
