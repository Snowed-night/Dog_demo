"""按地图内的视觉原型检索三维目标，并返回空间连通区域。"""

import argparse
import itertools
import json
from pathlib import Path

import numpy as np


def query(path, label, min_similarity, voxel_size):
    if voxel_size <= 0 or not -1 <= min_similarity <= 1:
        raise ValueError('Voxel size must be positive and similarity must be between -1 and 1')
    with np.load(path) as data:
        labels = data['labels'].tolist()
        if label not in labels:
            raise ValueError(f'Unknown class {label!r}. Available: {", ".join(labels)}')
        category = labels.index(label)
        features = data['features'].astype(np.float32)
        prototypes = data['prototypes']
        logits = (features @ prototypes.T) / np.maximum(np.linalg.norm(features, axis=1, keepdims=True), 1e-6)
        keep = ((logits[:, category] >= min_similarity) & (logits.argmax(axis=1) == category)
                & (data['source_count'] > 0))
        points, confidence = data['xyz'][keep], logits[keep, category]

    # 先在体素内合并高斯索引，再查 26 邻域，避免对点两两比距离。
    voxels = {}
    for index, cell in enumerate(np.floor(points / voxel_size).astype(np.int64)):
        voxels.setdefault(tuple(cell), []).append(index)
    neighbors = [offset for offset in itertools.product((-1, 0, 1), repeat=3) if offset != (0, 0, 0)]
    candidates = []
    while voxels:
        root, component = voxels.popitem()
        frontier = [root]
        while frontier:
            x, y, z = frontier.pop()
            for dx, dy, dz in neighbors:
                neighbor = (x + dx, y + dy, z + dz)
                indices = voxels.pop(neighbor, None)
                if indices is not None:
                    frontier.append(neighbor)
                    component.extend(indices)
        if len(component) < 12:
            continue
        selected, weights = points[component], confidence[component]
        centroid = np.average(selected, axis=0, weights=np.maximum(weights, 1e-3))
        candidates.append(dict(gaussians=len(component), center_xyz=centroid.tolist(),
                               bounds_xyz=[selected.min(0).tolist(), selected.max(0).tolist()],
                               mean_cosine=float(weights.mean())))
    candidates.sort(key=lambda region: region['gaussians'] * region['mean_cosine'], reverse=True)
    return dict(label=label, coordinate_frame='input_3dgs_world', voxel_size=voxel_size,
                min_similarity=min_similarity, candidates=candidates[:10])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path)
    parser.add_argument('label')
    parser.add_argument('--similarity', type=float, default=.65)
    parser.add_argument('--voxel', type=float, default=.15)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = json.dumps(query(args.map, args.label, args.similarity, args.voxel), indent=2)
    if args.output:
        args.output.write_text(report + '\n', encoding='utf-8')
    else:
        print(report)


if __name__ == '__main__':
    main()
