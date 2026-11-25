#!/usr/bin/env bash
# 固定协议后准备多场景缓存，再执行同一套配准与语义评测。
set -euo pipefail
cd -- "$(dirname -- "$0")"

storage="${SEMGAUSS_STUDY_STORAGE:-${SEMGAUSS_STORAGE:-$HOME/fqec_workspace/storage}}"
output="${1:-simulation/pose_robustness}"
phase="${SEMGAUSS_STUDY_PHASE:-all}"
protocol=robustness_protocol.json
recon_env="${SEMGAUSS_RENDER_ENV:-$HOME/miniforge3/envs/drsplat}"
feature_env="${SEMGAUSS_FEATURE_ENV:-$HOME/miniforge3/envs/fqec}"
habitat_python="${SEMGAUSS_HABITAT_PYTHON:-$storage/envs/replica_py39/bin/python}"
mkdir -p "$output"

expected=$(sha256sum "$protocol" | cut -d ' ' -f 1)
if [[ -f "$output/protocol.sha256" ]] && [[ "$(cat "$output/protocol.sha256")" != "$expected" ]]; then
    echo 'Study protocol differs from its frozen run hash' >&2
    exit 1
fi
cp "$protocol" "$output/protocol.json"
printf '%s\n' "$expected" > "$output/protocol.sha256"

export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4

mapfile -t scene_names < <("$feature_env/bin/python" -c 'import json; print(*[s["name"] for s in json.load(open("robustness_protocol.json"))["scenes"]], sep="\n")')
for scene in "${scene_names[@]}"; do
    if [[ -n "${SEMGAUSS_STUDY_SCENE:-}" && "$scene" != "$SEMGAUSS_STUDY_SCENE" ]]; then
        continue
    fi
    cache="$output/$scene"
    mkdir -p "$cache"
    if [[ "$phase" == prepare || "$phase" == all ]]; then
        if [[ ! -s "$cache/views.json" || ! -s "$cache/teacher.npz" ]]; then
            "$feature_env/bin/python" -u prepare_robustness.py --protocol "$protocol" --storage "$storage" \
                --weights weights --scene "$scene" --output "$cache"
        fi
        if [[ ! -s "$cache/depth.npz" ]]; then
            EGL_PLATFORM=surfaceless "$habitat_python" -u render_study_depth.py \
                --protocol "$protocol" --mesh "$storage/data/replica_v1/$scene/habitat/mesh_semantic.ply" --scene-cache "$cache"
        fi
    fi
    if [[ "$phase" == evaluate || "$phase" == all ]]; then
        (
            export CUDA_HOME="$recon_env" CPATH="$recon_env/targets/x86_64-linux/include"
            export LD_LIBRARY_PATH="$recon_env/lib:$recon_env/targets/x86_64-linux/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
            export TORCH_EXTENSIONS_DIR="${TORCH_EXTENSIONS_DIR:-$PWD/torch_extensions}" TORCH_CUDA_ARCH_LIST="${TORCH_CUDA_ARCH_LIST:-8.6}"
            export PATH="$recon_env/bin:$PATH" CXX="$recon_env/bin/x86_64-conda-linux-gnu-g++"
            export NVCC_PREPEND_FLAGS="-ccbin=$CXX"
            "$recon_env/bin/python" -u robustness_study.py --protocol "$protocol" --scene-cache "$cache"
        )
    fi
done
