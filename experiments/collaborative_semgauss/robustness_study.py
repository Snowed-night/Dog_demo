"""在固定 3DGS 上实测第二路相机漂移、配准消融和留出视角语义表现。"""

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image, ImageDraw
from scipy.spatial import cKDTree

from registration_robustness import corrupted_pose, reduce_cloud, register, sample_depth, transform, yaw_angle
from semgauss import View, cuda, fit_linear_probe, label_image, load_geometry, rgb_image


def aliases(name):
    return {'wall-cabinet': 'cabinet', 'base-cabinet': 'cabinet', 'blinds': 'blind',
            'nightstand': 'table', 'bookcase': 'shelf'}.get(name, name)


def class_selection(manifest, protocol, records):
    config = json.loads(Path(manifest['lookup']).read_text())
    candidates = protocol['class_candidates']
    instance_id = {int(k): aliases(v) for k, v in config.items() if int(k) >= 0}
    essential = set()
    tally = {name: 0 for name in candidates}
    support = {name: 0 for name in candidates}
    for frame in manifest['classifier']:
        sensor = np.load(records[frame]['mask'])
        counts = {name: 0 for name in candidates}
        for key, size in zip(*np.unique(sensor, return_counts=True)):
            name = instance_id.get(int(key))
            if name in counts:
                counts[name] += int(size)
        for name, size in counts.items():
            tally[name] += size
            support[name] += size > 1000
    for name in candidates:
        if support[name] >= 2 and tally[name] > 5000:
            essential.add(name)
    labels = [name for name in candidates if name in essential]
    if len(labels) < 3:
        raise ValueError(f'{manifest["scene"]} has insufficient supervised readout classes')
    lookup = np.full(max(instance_id) + 1, -1, dtype=np.int16)
    for key, name in instance_id.items():
        if name in labels:
            lookup[key] = labels.index(name)
    return labels, lookup


def move_record(record, transform_matrix):
    new_pose = transform_matrix @ np.linalg.inv(record['world_to_camera'])
    return dict(record, world_to_camera=np.linalg.inv(new_pose).tolist(), c2w_position=new_pose[:3, 3].tolist())


@torch.no_grad()
def pool(records, teachers, observations, geometry, size, include_uniform=False):
    features = next(iter(teachers.values())).shape[-1]
    n = len(geometry['means'])
    names = ('gated', 'uniform') if include_uniform else ('gated',)
    accum = {name: geometry['means'].new_zeros((n, features + 1)) for name in names}
    for record in records:
        view = View(record, teachers[record['name']], size, size)
        view.project(geometry)
        view.surface_depth(geometry['opacity'])
        xy, z = view.projection[:2]
        position = (2 * (xy + .5) / size - 1)[None, None]
        measured = cuda(observations[view.name])
        channels = torch.cat((view.teacher, measured[..., None], view.alpha[..., None]), dim=-1)
        sample = F.grid_sample(channels.permute(2, 0, 1)[None], position, align_corners=False)[0, :, 0].T
        dz = (z - sample[:, -2]).abs()
        tolerance = .075 + .035 * z.clamp_min(.01)
        in_view = ((position[0, 0].abs() < 1).all(-1) & (sample[:, -1] > .55))
        dense_valid = (sample[:, -2] > .19) & (sample[:, -2] < 8.) & (dz < 2.5 * tolerance)
        depth_weight = in_view * dense_valid * sample[:, -1] * torch.exp(-.5 * (dz / tolerance).square())
        for name, weight in (('gated', depth_weight), ('uniform', in_view.float())):
            if name not in accum:
                continue
            accum[name].index_add_(0, view.indices, torch.cat((sample[:, :features] * weight[:, None], weight[:, None]), dim=-1))
    # 每个来源内部先平均。与 B 合并时，只有有证据的来源参与。
    return {key: torch.where(value[:, -1:] > .05, value[:, :-1] / value[:, -1:].clamp_min(1e-6), 0.)
            for key, value in accum.items()}


def color_table(count):
    # 只用于输出基准可视化，不参与算法与评价。
    values = [(85, 160, 205), (218, 166, 110), (143, 132, 198), (180, 201, 115), (47, 163, 131),
              (230, 115, 109), (120, 181, 234), (169, 116, 171), (193, 104, 131), (209, 182, 90),
              (67, 161, 193), (134, 148, 91), (240, 164, 150), (112, 185, 169), (189, 145, 111),
              (96, 118, 191), (181, 191, 205), (207, 117, 192), (224, 123, 81), (225, 208, 130)]
    return np.array(values[:count], dtype=np.uint8)


def label_preview(label, n):
    mask = (label >= 0) & (label < n)
    rgb = np.full((*label.shape, 3), 24, dtype=np.uint8)
    rgb[mask] = color_table(n)[label[mask]]
    return Image.fromarray(rgb)


@torch.no_grad()
def measure(features, geometry, test, probe, labels, foreground):
    n = len(labels)
    confusion = np.zeros((n, n + 1), np.int64)
    measured_cosine, valid_pixels, total = 0., 0, 0
    representative = None
    for index, (view, target) in enumerate(test):
        raw, alpha = view.raster(features, geometry['opacity'])
        covered = (alpha.reshape(view.height, view.width) > .65) & (raw.norm(dim=-1) > 1.e-4)
        representation = F.normalize(raw, dim=-1)
        classes = (representation @ probe[:-1] + probe[-1]).argmax(-1)
        classes = torch.where(covered, classes, n)
        if index == 0:
            representative = classes.cpu().numpy()
        # 无覆盖像素预测为 unknown，仍计入相应已知类别的假负。
        valid = target >= 0
        code = target[valid] * (n + 1) + classes[valid]
        confusion += torch.bincount(code, minlength=n * (n + 1)).reshape(n, n + 1).cpu().numpy()
        measured_cosine += float((representation * view.teacher).sum(dim=-1)[covered].sum())
        valid_pixels += int(covered.sum())
        total += covered.numel()
    hits = np.diag(confusion[:, :n])
    counts = confusion.sum(1)
    unions = counts + confusion[:, :n].sum(0) - hits
    iou = {name: float(hits[i] / unions[i]) for i, name in enumerate(labels) if counts[i] > 0}
    foreground_iou = [value for name, value in iou.items() if name in foreground]
    if not foreground_iou:
        raise ValueError('The held-out views do not contain any evaluable foreground classes')
    return dict(heldout_foreground_miou=float(np.mean(foreground_iou)),
                heldout_miou=float(np.mean(list(iou.values()))),
                heldout_pixel_accuracy=float(hits.sum() / max(confusion.sum(), 1)),
                feature_coverage=valid_pixels / total,
                feature_cosine_on_covered=measured_cosine / max(valid_pixels, 1), per_class_iou=iou), representative


def collage(path, view, truth, results, labels):
    size = view.width
    fields = [('Held-out RGB', rgb_image(view)), ('Reference labels', label_preview(truth, len(labels)))]
    for name, title in [('uniform', 'Uniform, noisy'), ('depth_gate', 'Depth gating'),
                        ('icp_validated', 'Validated alignment'), ('clean_reference', 'Clean pose reference')]:
        fields.append((title, label_preview(results[name], len(labels))))
    canvas = Image.new('RGB', (size * 3, (size + 22) * 2), '#202733')
    draw = ImageDraw.Draw(canvas)
    for i, (title, panel) in enumerate(fields):
        x, y = i % 3 * size, i // 3 * (size + 22)
        draw.text((x + 5, y + 5), title, fill='white')
        canvas.paste(panel, (x, y + 22))
    canvas.save(path)


def pose_metric(true, deviation):
    changed = transform(true, deviation)
    return dict(camera_center_rmse_m=float(np.sqrt(((changed - true)**2).sum(axis=1).mean())),
                yaw_abs_deg=abs(math.degrees(yaw_angle(deviation))))


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('protocol', 'scene-cache'):
        parser.add_argument(f'--{key}', required=True, type=Path)
    args = parser.parse_args()
    protocol = json.loads(args.protocol.read_text())
    manifest = json.loads((args.scene_cache / 'views.json').read_text())
    records = {view['name']: view for view in manifest['views']}
    # 深度在 protocol_views 中直接打包。View 的可选磁盘深度路径不参与训练。
    for value in records.values():
        value['depth'] = ''
    with np.load(args.scene_cache / 'teacher.npz') as pack:
        teachers = {name: pack[name] for name in pack.files}
    with np.load(args.scene_cache / 'depth.npz') as pack:
        observations = {name: pack[name] for name in pack.files}
    size = protocol['assessment_size']
    labels, lookup = class_selection(manifest, protocol, records)
    foreground = set(labels) - set(protocol['foreground_exclusions'])
    geometry = load_geometry(Path(manifest['rgb_geometry']), protocol['geometry_opacity_min'])
    train = [View(records[name], teachers[name], size, size) for name in manifest['classifier']]
    probe = fit_linear_probe(train, lookup, labels)
    validation = []
    for name in manifest['test']:
        view = View(records[name], teachers[name], size, size)
        view.project(geometry)
        validation.append((view, label_image(view, lookup, labels)))
    a_views = [records[name] for name in manifest['a']]
    b_views = [records[name] for name in manifest['b']]
    solo_views = [records[name] for name in manifest['solo']]
    print(f'{manifest["scene"]}: {len(geometry["means"]):,} Gaussians, {len(labels)} classes', flush=True)
    a = pool(a_views, teachers, observations, geometry, size, include_uniform=True)
    b_clean = pool(b_views, teachers, observations, geometry, size, include_uniform=True)
    solo = pool(solo_views, teachers, observations, geometry, size)['gated']
    single_metric, single_image = measure(F.normalize(solo, dim=-1), geometry, validation, probe, labels, foreground)
    clean_metric, clean_image = measure(F.normalize(a['gated'] + b_clean['gated'], dim=-1),
                                        geometry, validation, probe, labels, foreground)
    fitting_cloud, validating_cloud = [], []
    validation_positions = []
    for index, view in enumerate(b_views):
        points = sample_depth(view, observations[view['name']])
        if index % protocol['registration_validation_view_stride'] == 0:
            validating_cloud.append(points)
            validation_positions.append(view['c2w_position'])
        else:
            fitting_cloud.append(points)
    fitting, validating = (reduce_cloud(np.concatenate(cloud), limit=8000 if i == 0 else 5200)
                           for i, cloud in enumerate((fitting_cloud, validating_cloud)))
    reference = np.concatenate([sample_depth(view, observations[view['name']]) for view in a_views])
    tree = cKDTree(reduce_cloud(reference))
    pivot = np.asarray([v['c2w_position'] for v in b_views]).mean(0)
    validation_positions = np.asarray(validation_positions)
    report = dict(scene=manifest['scene'], labels=labels, gaussian_count=len(geometry['means']),
                  test_views=manifest['test'], partitions={k: manifest[k] for k in ('solo', 'a', 'b', 'classifier')},
                  depth_reference_points=len(tree.data), registration_fit_points=len(fitting),
                  registration_validation_points=len(validating), cases=[])
    for noise in protocol['pose_noise']:
        for seed in noise['seeds']:
            start = time.monotonic()
            degraded = corrupted_pose(noise, seed, pivot)
            registration_start = time.monotonic()
            estimate, accepted_estimate, diagnostics = register(tree, transform(fitting, degraded),
                                                               transform(validating, degraded), transform(pivot[None], degraded)[0],
                                                               protocol['registration'])
            calibration_seconds = time.monotonic() - registration_start
            if noise['name'] == 'clean':
                b_noisy = b_clean
            else:
                b_noisy = pool([move_record(v, degraded) for v in b_views], teachers, observations,
                               geometry, size, include_uniform=True)
            if np.allclose(estimate, np.eye(4)):
                b_corrected = b_noisy['gated']
            else:
                corrected = estimate @ degraded
                b_corrected = pool([move_record(v, corrected) for v in b_views], teachers, observations,
                                   geometry, size)['gated']
            variants = {'uniform': a['uniform'] + b_noisy['uniform'],
                        'depth_gate': a['gated'] + b_noisy['gated'],
                        'icp_unchecked': a['gated'] + b_corrected}
            metrics = {'single_source': single_metric, 'clean_reference': clean_metric}
            previews = {'single_source': single_image, 'clean_reference': clean_image}
            for method, feature in variants.items():
                metrics[method], previews[method] = measure(F.normalize(feature, dim=-1), geometry, validation, probe, labels, foreground)
            selected = 'icp_unchecked' if diagnostics['accepted'] else 'depth_gate'
            metrics['icp_validated'], previews['icp_validated'] = metrics[selected], previews[selected]
            if noise['name'] == 'strong' and seed == noise['seeds'][0]:
                first, target = validation[0]
                collage(args.scene_cache / 'strong_preview.png', first, target.cpu().numpy(), previews, labels)
            report['cases'].append(dict(regime=noise['name'], seed=seed, metrics=metrics,
                                        registration=diagnostics, calibration_seconds=calibration_seconds,
                                        pose_raw=pose_metric(validation_positions, degraded),
                                        pose_icp=pose_metric(validation_positions, estimate @ degraded),
                                        pose_validated=pose_metric(validation_positions, accepted_estimate @ degraded),
                                        seconds=time.monotonic() - start))
            print(f'{manifest["scene"]} {noise["name"]}/{seed}: foreground mIoU '
                  f'{metrics["depth_gate"]["heldout_foreground_miou"]:.3f} -> {metrics["icp_validated"]["heldout_foreground_miou"]:.3f}; '
                  f'accepted={diagnostics["accepted"]}, {time.monotonic() - start:.1f}s', flush=True)
            (args.scene_cache / 'metrics.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    report['complete'] = True
    (args.scene_cache / 'metrics.json').write_text(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
