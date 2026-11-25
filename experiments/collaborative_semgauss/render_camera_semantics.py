"""在 A1 实际采样相机位姿下渲染语义高斯，并用对应 RGB-D 深度排除错配。"""

import argparse
import json
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F

from semgauss import View, cuda, load_geometry


@torch.inference_mode()
def render(args):
    views = json.loads((args.capture / 'frames.json').read_text())
    geometry = load_geometry(args.geometry, .015)
    with np.load(args.semantic_map) as scene:
        features, prototypes = cuda(scene['features']), cuda(scene['prototypes'])
        if not np.array_equal(scene['xyz'], geometry['means'].cpu().numpy()):
            raise ValueError('Semantic map and RGB checkpoint have different Gaussian indexing')
    with np.load(args.capture / 'rgbd_ground_truth.npz') as capture:
        depths = capture['depth']
    support = (features.norm(dim=-1, keepdim=True) > 1e-4).float()
    values = torch.cat([features, support], dim=-1)
    semantic_labels, semantic_scores, confidence = [], [], []
    for record, observed in zip(views, depths):
        height, width = record['height'], record['width']
        view = View(dict(record, source='robot_camera'), np.zeros((1, 1, 1), np.float32), height, width)
        view.project(geometry)
        predicted_depth = view.surface_depth(geometry['opacity'])
        raw, alpha = view.raster(values, geometry['opacity'])
        alpha = alpha.reshape(height, width)
        z = cuda(observed)
        agreement = (predicted_depth - z).abs() <= (.16 + .05 * z)
        valid = torch.isfinite(z) & (z > .1) & agreement & (alpha > .65)
        valid &= raw[..., -1] / alpha.clamp_min(1e-6) >= .48
        scores = F.normalize(raw[..., :-1], dim=-1) @ prototypes.T
        predicted = torch.where(valid, scores.argmax(-1), -1)
        semantic_labels.append(predicted.cpu().numpy().astype(np.int8))
        confidence.append(valid.cpu().numpy())
        if not args.labels_only:
            semantic_scores.append(scores.half().cpu().numpy())
    np.savez_compressed(args.output, labels=semantic_labels, valid=confidence, **(
        {} if args.labels_only else {'scores': semantic_scores}
    ))
    print(f'Rendered {len(views)} views; geometry/depth agreement on {np.mean(confidence):.1%} of pixels', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('capture', 'geometry', 'semantic-map', 'output'):
        parser.add_argument(f'--{name}', type=Path, required=True)
    parser.add_argument('--labels-only', action='store_true')
    render(parser.parse_args())


if __name__ == '__main__':
    main()
