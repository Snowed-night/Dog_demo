#!/usr/bin/env bash
#
# 文件作用：
# 检查 IsaacLab、Isaac Sim、GPU 和 D1 资源是否已正确挂载。
#
# 使用边界：
# 这里只做运行前检查，不执行真正的仿真任务。
#
set -u

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ISAACLAB_DIR="$ROOT_DIR/third_party/IsaacLab"
DEFAULT_ISAACSIM_DIR="$ISAACLAB_DIR/_isaac_sim"
if [[ -n "${ISAACSIM_PATH:-}" && -e "${ISAACSIM_PATH:-}" ]]; then
  ISAACSIM_DIR="$ISAACSIM_PATH"
else
  ISAACSIM_DIR="$DEFAULT_ISAACSIM_DIR"
fi

echo "== Paths =="
for path in "$ISAACLAB_DIR" "$ISAACLAB_DIR/_isaac_sim" "$ISAACSIM_DIR" "$ROOT_DIR/third_party/Robot_arm/URDF/d1_description"; do
  if [[ -e "$path" ]]; then
    echo "[OK]   $path"
  else
    echo "[MISS] $path"
  fi
done

echo
echo "== Versions =="
if [[ -f "$ISAACLAB_DIR/VERSION" ]]; then
  echo "IsaacLab: $(cat "$ISAACLAB_DIR/VERSION")"
fi
if [[ -f "$ISAACSIM_DIR/VERSION" ]]; then
  echo "IsaacSim: $(cat "$ISAACSIM_DIR/VERSION")"
fi

echo
echo "== GPU =="
nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader 2>/dev/null || echo "[WARN] nvidia-smi unavailable"

echo
echo "== Vulkan =="
if command -v vulkaninfo >/dev/null 2>&1; then
  echo "-- Default loader --"
  vulkaninfo --summary 2>&1 | sed -n '/Devices:/,/GPU1:/p' | sed -n '1,18p'
  echo "-- NVIDIA ICD only --"
  VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json \
    __NV_PRIME_RENDER_OFFLOAD=1 \
    __GLX_VENDOR_LIBRARY_NAME=nvidia \
    vulkaninfo --summary 2>&1 | sed -n '/Devices:/,/GPU1:/p' | sed -n '1,18p'
else
  echo "[MISS] vulkaninfo; install with: sudo apt install vulkan-tools"
fi

echo
echo "== Isaac Sim Python import =="
if [[ -x "$ISAACSIM_DIR/python.sh" ]]; then
  "$ISAACSIM_DIR/python.sh" -c "import isaacsim; print('isaacsim import ok')" || true
else
  echo "[MISS] $ISAACSIM_DIR/python.sh"
fi

echo
echo "== IsaacLab Go2 tasks =="
if [[ -x "$ISAACLAB_DIR/isaaclab.sh" ]]; then
  (cd "$ISAACLAB_DIR" && TERM=xterm ./isaaclab.sh -p scripts/environments/list_envs.py | grep -i "Unitree-Go2") || true
else
  echo "[MISS] $ISAACLAB_DIR/isaaclab.sh"
fi

echo
echo "== D1 arm assets =="
find "$ROOT_DIR/third_party/Robot_arm/URDF/d1_description" -maxdepth 3 -type f \( -name '*.urdf' -o -name '*.STL' \) 2>/dev/null | sort | sed -n '1,40p'
