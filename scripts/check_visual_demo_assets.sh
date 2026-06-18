#!/usr/bin/env bash
#
# 文件作用：
# 检查 Dogwalk Isaac Sim 可视化演示在迁移到 A6000 前所需的项目内文件是否齐全。
#
# 使用边界：
# 该脚本只检查项目文件和第三方入口是否存在，不启动 Isaac Sim。
#
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

required_paths=(
  "$ROOT_DIR/apps/sim_visual_demo/dogwalk_demo_logic.py"
  "$ROOT_DIR/apps/sim_visual_demo/dogwalk_visual_demo.py"
  "$ROOT_DIR/configs/sim/dogwalk_visual_demo.example.json"
  "$ROOT_DIR/scripts/run_dogwalk_visual_demo.sh"
  "$ROOT_DIR/third_party/README.md"
)

echo "== Dogwalk visual demo files =="
for path in "${required_paths[@]}"; do
  if [[ -e "$path" ]]; then
    echo "[OK]   $path"
  else
    echo "[MISS] $path"
    exit 2
  fi
done

echo
echo "== Optional runtime dependencies =="
for path in \
  "$ROOT_DIR/third_party/IsaacLab" \
  "$ROOT_DIR/third_party/IsaacLab/_isaac_sim" \
  "$ROOT_DIR/third_party/Robot_arm/URDF/d1_description"; do
  if [[ -e "$path" ]]; then
    echo "[OK]   $path"
  else
    echo "[WARN] $path"
  fi
done

echo
echo "Visual demo project files are ready."
