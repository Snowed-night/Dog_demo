#!/usr/bin/env bash
# 运行固装相机识别、语义副本编辑和回放核验。先由 capture_robot_camera.py 生成 RGB-D 数据。
set -euo pipefail
cd -- "$(dirname -- "$0")"

data="${SEMGAUSS_STORAGE:-$HOME/fqec_workspace/storage}"
run="${1:-simulation/camera_benchmark}"
gsplat_env="${SEMGAUSS_RENDER_ENV:-$HOME/miniforge3/envs/drsplat}"
feature_env="${SEMGAUSS_FEATURE_ENV:-$HOME/miniforge3/envs/fqec}"
geometry="${SEMGAUSS_GEOMETRY:-$data/models/replica_v1_rgb_3dgs_v1_feature_stubfix/apartment_0/point_cloud/iteration_30000/point_cloud.ply}"
map="${SEMGAUSS_CAMERA_MAP:-results_apartment/semantic_gaussians.npz}"
cache="${SEMGAUSS_CACHE:-cache_apartment}"
lookup="${SEMGAUSS_CAMERA_LOOKUP:-$data/data/replica_v1/apartment_0/habitat/info_semantic.json}"
output="${SEMGAUSS_CAMERA_OUTPUT:-$run/results}"
mkdir -p "$output"

export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4
export CUDA_HOME="$gsplat_env" CPATH="$gsplat_env/targets/x86_64-linux/include"
export LD_LIBRARY_PATH="$gsplat_env/lib:$gsplat_env/targets/x86_64-linux/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export TORCH_EXTENSIONS_DIR="${TORCH_EXTENSIONS_DIR:-$PWD/torch_extensions}" TORCH_CUDA_ARCH_LIST="${TORCH_CUDA_ARCH_LIST:-8.6}"
export PATH="$gsplat_env/bin:$PATH" CXX="$gsplat_env/bin/x86_64-conda-linux-gnu-g++"
export NVCC_PREPEND_FLAGS="-ccbin=$CXX"

if [[ "${SEMGAUSS_REUSE_CAMERA_PROJECTION:-0}" != 1 ]]; then
    "$gsplat_env/bin/python" -u render_camera_semantics.py --capture "$run/frames" \
        --geometry "$geometry" --semantic-map "$map" --output "$run/map_before.npz"
fi
"$feature_env/bin/python" -u camera_benchmark.py --capture "$run/frames" \
    --semantic-map "$map" --projection "$run/map_before.npz" \
    --lookup "$lookup" --weights weights --pca "$cache/teacher_pca.npz" --output "$output"
"$gsplat_env/bin/python" -u render_camera_semantics.py --capture "$run/frames" \
    --geometry "$geometry" --semantic-map "$output/map_semantics_cleared.npz" \
    --output "$run/map_after.npz" --labels-only
"$feature_env/bin/python" -u verify_camera_edit.py --capture "$run/frames" --original "$map" \
    --before "$run/map_before.npz" --after "$run/map_after.npz" --output "$output"
ffmpeg -hide_banner -loglevel error -y -i "$output/camera_benchmark_raw.mp4" -c:v libx264 \
    -threads 2 -crf 21 -pix_fmt yuv420p -movflags +faststart "$output/camera_benchmark.mp4"
