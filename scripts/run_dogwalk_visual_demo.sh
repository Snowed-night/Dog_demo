#!/usr/bin/env bash
#
# 文件作用：
# 启动 Dogwalk 仿真可视化演示。
#
# 使用边界：
# 该脚本只负责包装 IsaacLab 启动参数，核心逻辑在 apps/sim_visual_demo/ 中。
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
  PYTHONPATH="$ROOT_DIR:${PYTHONPATH:-}" \
  TERM=xterm ./isaaclab.sh -p "$ROOT_DIR/apps/sim_visual_demo/dogwalk_visual_demo.py" \
  --demo_config "$ROOT_DIR/configs/sim/dogwalk_visual_demo.example.json" \
  --rendering_mode performance \
  --experience isaaclab.python.rendering.kit \
  --kit_args "--/renderer/multiGpu/enabled=false --/renderer/multiGpu/autoEnable=false --/renderer/multiGpu/maxGpuCount=1 --/renderer/debug/aftermath/enabled=false --/rtx-transient/resourcemanager/enableTextureStreaming=false --/app/renderer/resolution/width=1280 --/app/renderer/resolution/height=720 --/app/window/width=1400 --/app/window/height=900" \
  "$@"
