#!/usr/bin/env bash
# 在 hxbl 上复用只读数据和两个现有 Conda 环境，依次准备特征、训练和评测。
set -euo pipefail
cd -- "$(dirname -- "$0")"

storage="${SEMGAUSS_STORAGE:-$HOME/fqec_workspace/storage}"
scene="${SEMGAUSS_SCENE:-$storage/reports/fqec_independent/replica_v1_views/apartment_0}"
geometry="${SEMGAUSS_GEOMETRY:-$storage/models/replica_v1_rgb_3dgs_v1_feature_stubfix/apartment_0/point_cloud/iteration_30000/point_cloud.ply}"
cache="${SEMGAUSS_CACHE:-cache_apartment}"
output="${1:-results_apartment}"
feature_env="${SEMGAUSS_FEATURE_ENV:-$HOME/miniforge3/envs/fqec}"
render_env="${SEMGAUSS_RENDER_ENV:-$HOME/miniforge3/envs/drsplat}"
source_args=()
if [[ -n "${SEMGAUSS_SOURCE_MANIFEST:-}" ]]; then
    source_args+=(--source-manifest "$SEMGAUSS_SOURCE_MANIFEST")
fi

if [[ "${SEMGAUSS_REUSE_CACHE:-0}" != 1 ]]; then
    "$feature_env/bin/python" -u prepare.py \
        --scene "$scene" --weights weights --cache "$cache" --height 384 --width 384 \
        --per-source "${SEMGAUSS_VIEWS_PER_STREAM:-16}" --eval-views "${SEMGAUSS_EVAL_VIEWS:-16}" \
        "${source_args[@]}"
fi

export PATH="$render_env/bin:$PATH"
export CUDA_HOME="$render_env"
export CPATH="$render_env/targets/x86_64-linux/include${CPATH:+:$CPATH}"
export LD_LIBRARY_PATH="$render_env/lib:$render_env/targets/x86_64-linux/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export TORCH_EXTENSIONS_DIR="${TORCH_EXTENSIONS_DIR:-$PWD/torch_extensions}"
export TORCH_CUDA_ARCH_LIST="${TORCH_CUDA_ARCH_LIST:-8.6}"
export MAX_JOBS="${MAX_JOBS:-4}"
export CXX="$render_env/bin/x86_64-conda-linux-gnu-g++"
export NVCC_PREPEND_FLAGS="-ccbin=$CXX"
"$render_env/bin/python" -u semgauss.py --cache "$cache" --geometry "$geometry" \
    --output "$output" --size "${SEMGAUSS_RENDER_SIZE:-256}" --steps "${SEMGAUSS_STEPS:-160}" \
    --decoder "${SEMGAUSS_DECODER:-prototype}"
