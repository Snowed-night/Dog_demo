#!/usr/bin/env bash
#
# 文件作用：
# 播放 IsaacLab 的 Go2 强化学习策略 checkpoint。
#
# 使用边界：
# 该脚本用于回放已有训练结果，不负责训练本身。
#
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ISAACLAB_DIR="$ROOT_DIR/third_party/IsaacLab"
DEFAULT_ISAACSIM_DIR="$ISAACLAB_DIR/_isaac_sim"
if [[ -n "${ISAACSIM_PATH:-}" && -e "${ISAACSIM_PATH:-}" ]]; then
  ISAACSIM_DIR="$ISAACSIM_PATH"
else
  ISAACSIM_DIR="$DEFAULT_ISAACSIM_DIR"
fi
DEFAULT_CHECKPOINT="$ISAACLAB_DIR/logs/rsl_rl/unitree_go2_rough/2026-04-10_19-24-52/model_800.pt"
CHECKPOINT="${1:-$DEFAULT_CHECKPOINT}"

if [[ ! -f "$CHECKPOINT" ]]; then
  echo "Checkpoint not found: $CHECKPOINT" >&2
  echo "Pass a checkpoint path as the first argument." >&2
  exit 2
fi

cd "$ISAACLAB_DIR"
env -u LD_LIBRARY_PATH \
  -u CUDA_HOME \
  VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json \
  __NV_PRIME_RENDER_OFFLOAD=1 \
  __GLX_VENDOR_LIBRARY_NAME=nvidia \
  ISAACSIM_PATH="$ISAACSIM_DIR" \
  ISAACSIM_PYTHON_EXE="$ISAACSIM_DIR/python.sh" \
  TERM=xterm ./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/play.py \
  --task Isaac-Velocity-Rough-Unitree-Go2-Play-v0 \
  --num_envs 1 \
  --checkpoint "$CHECKPOINT" \
  --rendering_mode performance \
  --experience isaaclab.python.rendering.kit \
  --kit_args "--/renderer/multiGpu/enabled=false --/renderer/multiGpu/autoEnable=false --/renderer/multiGpu/maxGpuCount=1 --/renderer/debug/aftermath/enabled=false --/rtx-transient/resourcemanager/enableTextureStreaming=false --/app/renderer/resolution/width=960 --/app/renderer/resolution/height=540 --/app/window/width=1100 --/app/window/height=720"
