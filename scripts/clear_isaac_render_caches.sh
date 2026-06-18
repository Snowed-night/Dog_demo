#!/usr/bin/env bash
#
# 文件作用：
# 清理 Isaac / Omniverse 相关渲染缓存，缓解 GUI 启动异常和残留问题。
#
# 使用边界：
# 只删除缓存，不会触碰源码或模型文件。
#
set -euo pipefail

echo "This removes Isaac/Omniverse render caches only. Source installs are untouched."
echo "Paths:"
echo "  ~/.cache/ov/Kit/107.3"
echo "  ~/.cache/ov/shaders"
echo "  ~/.cache/nvidia/GLCache"
echo "  ~/.nv/ComputeCache"

rm -rf "$HOME/.cache/ov/Kit/107.3"
rm -rf "$HOME/.cache/ov/shaders"
rm -rf "$HOME/.cache/nvidia/GLCache"
rm -rf "$HOME/.nv/ComputeCache"

echo "Render caches cleared."
