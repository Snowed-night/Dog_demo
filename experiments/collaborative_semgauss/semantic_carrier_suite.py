"""同视角和同分类器下比较二维关键帧、外置体素与内嵌高斯语义。"""

import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image, ImageDraw
from scipy.spatial import cKDTree

from robustness_study import class_selection, label_preview, pool
from semgauss import View, cuda, fit_linear_probe, label_image, load_geometry, rgb_image


METHODS = {
    'current_rgb': 'Current RGB', 'keyframes': '2D keyframes',
    'voxel': 'External 3D voxels', 'gaussian': 'Gaussian features',
}
GROUPS = ('all', 'near', 'far', 'missing_center')
COLORS = ('#8894A2', '#C58A50', '#4D82A2', '#218778')


def pose_cost(view, candidates):
    translation = np.asarray([np.linalg.norm(c.center.cpu().numpy() - view.center.cpu().numpy()) for c in candidates])
    angle = np.asarray([float((c.w2c[2, :3] * view.w2c[2, :3]).sum()) for c in candidates])
    return translation + .85 * (1 - np.clip(angle, -1, 1)), translation, np.degrees(np.arccos(np.clip(angle, -1, 1)))


def world_surface(view, depth):
    yy, xx = torch.meshgrid(torch.arange(view.height, device=depth.device), torch.arange(view.width, device=depth.device), indexing='ij')
    fx, fy, cx, cy = view.intrinsics
    camera = torch.stack([(xx - cx) * depth / fx, (yy - cy) * depth / fy, depth], dim=-1)
    return (camera - view.w2c[:3, 3]) @ view.w2c[:3, :3]


def transfer(world, anchor, depth):
    camera = world @ anchor.w2c[:3, :3].T + anchor.w2c[:3, 3]
    x, y, z = camera.unbind(-1)
    fx, fy, cx, cy = anchor.intrinsics
    safe = z.clamp_min(.1)
    xy = torch.stack((2. * (fx * x / safe + cx + .5) / anchor.width - 1.,
                      2. * (fy * y / safe + cy + .5) / anchor.height - 1.), dim=-1)
    channels = torch.cat((anchor.teacher, depth[..., None]), dim=-1)
    projected = F.grid_sample(channels.permute(2, 0, 1)[None], xy[None], align_corners=False)[0].permute(1, 2, 0)
    residual = (projected[..., -1] - z).abs()
    tolerance = .075 + .035 * safe
    accepted = ((xy.abs() < 1.).all(-1) & (z > .2) & (z < 8.) & (projected[..., -1] > .19)
                & (residual < 2.5 * tolerance))
    weight = accepted * torch.exp(-.5 * (residual / tolerance).square())
    return projected[..., :-1], weight


def keyframe_field(world, anchors, measured, costs):
    picked = np.argsort(costs)[:3]
    values = anchors[0].teacher.new_zeros(anchors[0].teacher.shape)
    alpha = values.new_zeros(values.shape[:2])
    for index in picked:
        anchor = anchors[index]
        tensor, weight = transfer(world, anchor, measured[anchor.name])
        weight /= 1. + float(costs[index])
        values += tensor * weight[..., None]
        alpha += weight
    return values, alpha > .02


def build_voxels(centers, embeddings, width):
    # 将完全相同的一批已融合向量合并到外置体素表，保持语义输入不变。
    eligible = embeddings.norm(dim=-1) > 1.e-4
    points = centers[eligible].cpu().numpy()
    vectors = embeddings[eligible].cpu().numpy()
    key = np.floor(points / width).astype(np.int32)
    keys, index = np.unique(key, axis=0, return_inverse=True)
    counts = np.bincount(index)
    mean_xyz = np.stack([np.bincount(index, weights=points[:, i]) / counts for i in range(3)], -1)
    mean_features = np.stack([np.bincount(index, weights=vectors[:, i]) / counts for i in range(vectors.shape[-1])], -1)
    return cKDTree(mean_xyz), mean_features.astype(np.float32), len(keys)


def voxel_field(world, tree, attributes):
    d, ids = tree.query(world.reshape(-1, 3).cpu().numpy(), workers=3, k=4, distance_upper_bound=.16)
    usable = np.isfinite(d)
    no_missing = np.minimum(ids, len(attributes) - 1)
    weight = np.exp(-.5 * (d / .07)**2) * usable
    gathered = np.einsum('mk,mkd->md', weight, attributes[no_missing], optimize=True)
    return cuda(gathered.reshape(*world.shape[:2], -1)), torch.from_numpy(usable.any(-1).reshape(world.shape[:2])).cuda()


def classify(features, known, classifier, n):
    category = (F.normalize(features, dim=-1) @ classifier[:-1] + classifier[-1]).argmax(-1)
    return torch.where(known, category, n)


def tally(confusion, candidate, truth, n, mask):
    mask = (truth >= 0) & mask
    codes = truth[mask] * (n + 1) + candidate[mask]
    confusion += torch.bincount(codes, minlength=n * (n + 1)).reshape(n, n + 1).cpu().numpy()


def summarize(confusion, labels, ignore):
    n = len(labels)
    denominator = confusion.sum(1)
    intersection = np.diag(confusion[:, :n])
    union = denominator + confusion[:, :n].sum(0) - intersection
    iou = {label: float(intersection[k] / union[k]) for k, label in enumerate(labels) if denominator[k]}
    foreground = [value for label, value in iou.items() if label not in ignore]
    if not foreground:
        raise RuntimeError('Evaluation group does not have foreground samples')
    return dict(foreground_miou=float(np.mean(foreground)), known_coverage=float(confusion[:, :n].sum() / confusion.sum()),
                pixel_accuracy=float(intersection.sum() / confusion.sum()), ground_truth_pixels=int(confusion.sum()), per_class=iou)


def preview(output, view, target, prediction, mask, label_count):
    size = view.width
    masked = np.asarray(rgb_image(view)).copy()
    occluded = mask.cpu().numpy()
    masked[occluded] = [19, 29, 42]
    empty = np.where(occluded, label_count, prediction['current_rgb'].cpu().numpy())
    data = [('Held-out RGB', rgb_image(view)), ('2D keyframes', label_preview(prediction['keyframes'].cpu().numpy(), label_count)),
            ('External voxels', label_preview(prediction['voxel'].cpu().numpy(), label_count)),
            ('Gaussian semantics', label_preview(prediction['gaussian'].cpu().numpy(), label_count)),
            ('RGB signal blocked', Image.fromarray(masked)), ('Camera-only response', label_preview(empty, label_count)),
            ('Persistent Gaussian map', label_preview(prediction['gaussian'].cpu().numpy(), label_count)),
            ('Held-out reference', label_preview(target.cpu().numpy(), label_count))]
    board = Image.new('RGB', (size * 4, 2 * (size + 24)), '#1c2430')
    draw = ImageDraw.Draw(board)
    for index, (text, panel) in enumerate(data):
        x, y = index % 4 * size, index // 4 * (size + 24)
        draw.text((x + 7, y + 6), text, fill='white')
        board.paste(panel, (x, y + 24))
    board.save(output)


@torch.no_grad()
def evaluate(scene_cache, protocol, experiment):
    manifest = json.loads((scene_cache / 'views.json').read_text())
    records = {v['name']: dict(v, depth='') for v in manifest['views']}
    with np.load(scene_cache / 'teacher.npz') as data:
        teacher = {key: data[key] for key in data.files}
    with np.load(scene_cache / 'depth.npz') as data:
        observed = {key: data[key] for key in data.files}
    labels, lookup = class_selection(manifest, protocol, records)
    size = protocol['assessment_size']
    n = len(labels)
    geometry = load_geometry(Path(manifest['rgb_geometry']), protocol['geometry_opacity_min'])
    training = [View(records[name], teacher[name], size, size) for name in manifest['classifier']]
    classifier = fit_linear_probe(training, lookup, labels)
    tests = [View(records[name], teacher[name], size, size) for name in manifest['test']]
    training_ids = manifest['a'] + manifest['b']
    anchors = [View(records[name], teacher[name], size, size) for name in training_ids]
    measured = {name: cuda(observed[name]) for name in training_ids}
    map_a = pool([records[name] for name in manifest['a']], teacher, observed, geometry, size)['gated']
    map_b = pool([records[name] for name in manifest['b']], teacher, observed, geometry, size)['gated']
    embeddings = F.normalize(map_a + map_b, dim=-1)
    tree, external, voxel_count = build_voxels(geometry['means'], embeddings, .08)
    records_of_distance = [pose_cost(test, anchors) for test in tests]
    order = np.argsort([item[0].min() for item in records_of_distance])
    near, far = set(order[:5]), set(order[-5:])
    confusion = {group: {name: np.zeros((n, n + 1), dtype=np.int64) for name in METHODS} for group in GROUPS}
    full = torch.ones((size, size), dtype=torch.bool, device='cuda')
    occluded = torch.zeros_like(full)
    occluded[round(.24 * size):round(.77 * size), round(.25 * size):round(.75 * size)] = True
    positions = []
    for k, view in enumerate(tests):
        view.project(geometry)
        expected_depth = view.surface_depth(geometry['opacity'])
        supported = (view.alpha > .65) & (expected_depth > .20) & (expected_depth < 8.)
        surface_points = world_surface(view, expected_depth)
        measures, physical, degrees = records_of_distance[k]
        best = int(np.argmin(measures))
        positions.append(dict(name=view.name, closest_distance_m=float(physical[best]), angle_deg=float(degrees[best]),
                              subset='near' if k in near else 'far' if k in far else 'middle'))
        key, key_known = keyframe_field(surface_points, anchors, measured, measures)
        voxel, voxel_known = voxel_field(surface_points, tree, external)
        fld, alpha = view.raster(embeddings, geometry['opacity'])
        predictions = dict(current_rgb=classify(view.teacher, full, classifier, n),
                           keyframes=classify(key, key_known & supported, classifier, n),
                           voxel=classify(voxel, voxel_known & supported, classifier, n),
                           gaussian=classify(fld, (alpha.reshape(size, size) > .65) & (fld.norm(dim=-1) > 1.e-4), classifier, n))
        truth = label_image(view, lookup, labels)
        for name, prediction in predictions.items():
            tally(confusion['all'][name], prediction, truth, n, full)
            if k in near:
                tally(confusion['near'][name], prediction, truth, n, full)
            if k in far:
                tally(confusion['far'][name], prediction, truth, n, full)
            # 模拟中心的图像数据丢失。缓存方法不读当前 RGB，相机方法在缺失区返回未知。
            absent = torch.full_like(prediction, n) if name == 'current_rgb' else prediction
            tally(confusion['missing_center'][name], absent, truth, n, occluded)
        if k == 0:
            preview(experiment / f'{manifest["scene"]}_view.jpg', view, truth, predictions, occluded, n)
    metrics = {group: {name: summarize(info, labels, protocol['foreground_exclusions']) for name, info in maps.items()}
               for group, maps in confusion.items()}
    return dict(scene=manifest['scene'], fused_frames=len(anchors), test_frames=len(tests),
                gaussian_points=len(geometry['means']), voxel_cells=voxel_count, labels=labels,
                pose_groups=positions, metrics=metrics)


def plotting(overall, output):
    fig, panels = plt.subplots(1, 3, figsize=(13.4, 4.7))
    fig.subplots_adjust(left=.06, right=.98, top=.89, bottom=.23, wspace=.32)
    for panel, items, title in zip(panels, [('all',), ('near', 'far'), ('missing_center',)],
                                   ('1  Store semantics', '2  Change viewpoints', '3  Lose the central RGB signal')):
        x = np.arange(len(items))
        for index, (name, label) in enumerate(METHODS.items()):
            panel.bar(x + .19 * (index - 1.5), [100 * overall[g][name]['foreground_miou'] for g in items],
                      width=.175, label=label, color=COLORS[index])
        panel.set_xticks(x, ['All held-out views' if g == 'all' else 'Center dropout' if g == 'missing_center' else g.title() for g in items])
        panel.set_ylabel('Foreground mIoU (%)')
        panel.grid(axis='y', alpha=.24)
        panel.set_axisbelow(True)
        panel.set_title(title, fontsize=11)
        for spine in ('top', 'right'):
            panel.spines[spine].set_visible(False)
    handles, labels = panels[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', bbox_to_anchor=(.5, .05), ncol=4, frameon=False)
    fig.savefig(output, dpi=175)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    protocol = json.loads((args.study / 'protocol.json').read_text())
    results = []
    for scene in protocol['scenes']:
        items = evaluate(args.study / scene['name'], protocol, args.output)
        results.append(items)
        (args.output / f'{scene["name"]}_metrics.json').write_text(json.dumps(items, indent=2))
        print(scene['name'], {m: round(v['foreground_miou'], 3) for m, v in items['metrics']['all'].items()}, flush=True)
    overall = {group: {name: {metric: float(np.mean([row['metrics'][group][name][metric] for row in results]))
                             for metric in ('foreground_miou', 'known_coverage', 'pixel_accuracy')} for name in METHODS}
               for group in GROUPS}
    group_poses = {group: [item for row in results for item in row['pose_groups'] if item['subset'] == group] for group in ('near', 'far')}
    distances = {group: dict(count=len(items), mean_distance_m=float(np.mean([i['closest_distance_m'] for i in items])),
                             mean_view_angle_deg=float(np.mean([i['angle_deg'] for i in items]))) for group, items in group_poses.items()}
    report = dict(scenes=len(results), heldout_views=sum(row['test_frames'] for row in results), training_frames=32,
                  pose_groups=distances, by_condition=overall)
    (args.output / 'representation_results.json').write_text(json.dumps(report, indent=2))
    plotting(overall, args.output / 'representation_comparison.png')
    print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()
