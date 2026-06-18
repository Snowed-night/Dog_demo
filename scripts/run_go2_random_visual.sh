#!/usr/bin/env bash
#
# 文件作用：
# 用 IsaacLab 自带随机策略做 Go2 可视化冒烟检查。
#
# 使用边界：
# 该脚本只用于环境核验，不是项目最终演示。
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

cd "$ISAACLAB_DIR"
env -u LD_LIBRARY_PATH \
  -u CUDA_HOME \
  VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json \
  __NV_PRIME_RENDER_OFFLOAD=1 \
  __GLX_VENDOR_LIBRARY_NAME=nvidia \
  ISAACSIM_PATH="$ISAACSIM_DIR" \
  ISAACSIM_PYTHON_EXE="$ISAACSIM_DIR/python.sh" \
  TERM=xterm ./isaaclab.sh -p scripts/environments/random_agent.py \
  --task Isaac-Velocity-Flat-Unitree-Go2-Play-v0 \
  --num_envs 1 \
  --rendering_mode performance \
  --experience isaaclab.python.rendering.kit \
  --kit_args "--/renderer/multiGpu/enabled=false --/renderer/multiGpu/autoEnable=false --/renderer/multiGpu/maxGpuCount=1 --/renderer/debug/aftermath/enabled=false --/rtx-transient/resourcemanager/enableTextureStreaming=false --/app/renderer/resolution/width=960 --/app/renderer/resolution/height=540 --/app/window/width=1100 --/app/window/height=720"
