"""对标定多视角做遮挡感知语义融合、可微渲染训练与留出视角评测。"""

import argparse
import json
import math
import time
from pathlib import Path

import gsplat
import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image, ImageDraw
from plyfile import PlyData


DEVICE = 'cuda'
TILE = 16
PALETTE = np.array([[169, 205, 226], [225, 187, 137], [185, 170, 215], [58, 179, 142],
                    [234, 106, 84], [132, 146, 248], [228, 175, 62], [30, 126, 189],
                    [174, 93, 161], [112, 193, 100], [234, 126, 164], [80, 196, 203]], dtype=np.uint8)


def cuda(values):
    return torch.as_tensor(np.ascontiguousarray(values), dtype=torch.float32, device=DEVICE)


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def load_geometry(path, opacity_min):
    vertices = PlyData.read(path)['vertex'].data
    opacity = cuda(vertices['opacity']).sigmoid().reshape(-1, 1)
    keep = opacity[:, 0] >= opacity_min
    if not keep.any():
        raise ValueError('No 3D Gaussians passed the opacity threshold')

    def fields(names):
        return cuda(np.stack([vertices[name] for name in names], axis=-1))[keep]

    means = fields(['x', 'y', 'z'])
    scales = fields([f'scale_{i}' for i in range(3)]).exp()
    rotations = F.normalize(fields([f'rot_{i}' for i in range(4)]), dim=-1)
    dc = fields([f'f_dc_{i}' for i in range(3)])[:, None, :]
    rest_names = [name for name in vertices.dtype.names if name.startswith('f_rest_')]
    rest_names.sort(key=lambda name: int(name.rsplit('_', 1)[1]))
    if rest_names:
        rest = fields(rest_names).reshape(len(means), 3, -1).transpose(1, 2)
        dc = torch.cat([dc, rest], dim=1)
    return dict(means=means, scales=scales, rotations=rotations, opacity=opacity[keep], sh=dc,
                total_vertices=len(vertices))


class View:
    def __init__(self, record, teacher, height, width):
        self.record = record
        self.name = record['name']
        self.source = record['source']
        self.height, self.width = height, width
        self.w2c = cuda(record['world_to_camera'])
        self.center = cuda(record['c2w_position'])
        fx, fy, cx, cy = record['intrinsics']
        sx, sy = width / record['width'], height / record['height']
        self.intrinsics = (fx * sx, fy * sy, (cx + .5) * sx - .5, (cy + .5) * sy - .5)
        teacher = cuda(teacher).permute(2, 0, 1)[None]
        self.teacher = F.normalize(F.interpolate(teacher, (height, width), mode='bilinear',
                                                align_corners=False)[0].permute(1, 2, 0), dim=-1).contiguous()
        self.projection = None
        self.alpha = None
        self.indices = None

    def project(self, geometry):
        p = gsplat.project_gaussians(geometry['means'], geometry['scales'], 1., geometry['rotations'],
                                     self.w2c, *self.intrinsics, self.height, self.width, TILE)
        # 每帧仅保留实际命中瓦片的高斯，保留原索引供特征 gather 和梯度回传。
        self.indices = (p[5] > 0).nonzero().flatten()
        if self.indices.numel() == 0:
            raise ValueError(f'{self.name}: no Gaussian intersects view')
        self.projection = tuple(p[i][self.indices].contiguous() for i in (0, 1, 2, 3, 5))

    def raster(self, values, opacity):
        vals = values[self.indices].contiguous()
        local_opacity = opacity[self.indices].contiguous()
        planes = []
        # gsplat 0.1.11 的 RGB 内核在此卡上通过了前向和反向校验。
        # 每三个特征通道共享完全一样的可见性和混合权重，拼接等价于多通道渲染。
        for chunk in vals.split(3, dim=-1):
            count = chunk.shape[-1]
            padded = F.pad(chunk, (0, 3 - count)).contiguous()
            image, alpha = gsplat.rasterize_gaussians(
                *self.projection, padded, local_opacity, self.height, self.width,
                TILE, background=padded.new_zeros(3), return_alpha=True,
            )
            planes.append(image[..., :count])
        return torch.cat(planes, dim=-1), alpha

    def surface_depth(self, opacity):
        # 合成的深度与颜色使用相同前到后 alpha 权重，再除以总覆盖率。
        depth = self.projection[1].reshape(-1, 1).expand(-1, 3).contiguous()
        accumulation, alpha = gsplat.rasterize_gaussians(
            *self.projection, depth, opacity[self.indices].contiguous(), self.height, self.width,
            TILE, background=depth.new_zeros(3), return_alpha=True,
        )
        self.alpha = alpha.reshape(self.height, self.width)
        rendered = accumulation[..., 0] / self.alpha.clamp_min(1e-6)
        real_depth_path = Path(self.record['depth'])
        if not real_depth_path.is_file():
            return rendered
        # 可选实测深度约定为沿光轴的米制 Z。无效测量位置回退渲染深度。
        depth_map = cuda(np.load(real_depth_path))
        if depth_map.ndim != 2:
            raise ValueError(f'Expected H x W depth: {real_depth_path}')
        depth_map = F.interpolate(depth_map[None, None], (self.height, self.width), mode='nearest')[0, 0]
        return torch.where(torch.isfinite(depth_map) & (depth_map > 0), depth_map, rendered)


@torch.no_grad()
def fuse_initial(views, geometry, dim):
    means, opacity = geometry['means'], geometry['opacity']
    sums, weights = {}, {}
    for view in views:
        if view.source not in sums:
            sums[view.source] = means.new_zeros((len(means), dim))
            weights[view.source] = means.new_zeros((len(means), 1))
        surface = view.surface_depth(opacity)
        xy, z = view.projection[:2]
        grid = torch.stack([2 * (xy[:, 0] + .5) / view.width - 1,
                            2 * (xy[:, 1] + .5) / view.height - 1], dim=-1)[None, None]
        channels = torch.cat([view.teacher, surface[..., None], view.alpha[..., None]], dim=-1)
        sampled = F.grid_sample(channels.permute(2, 0, 1)[None], grid, align_corners=False)[0, :, 0].T
        delta = (z - sampled[:, -2]).abs()
        tolerance = .075 + .035 * z.clamp_min(.01)
        visibility = ((grid[0, 0].abs() < 1).all(-1) & (sampled[:, -1] > .55) & (delta < 2.5 * tolerance))
        weight = (visibility * sampled[:, -1] * torch.exp(-.5 * (delta / tolerance).square()))[:, None]
        sums[view.source].index_add_(0, view.indices, sampled[:, :dim] * weight)
        weights[view.source].index_add_(0, view.indices, weight)
    fused = means.new_zeros((len(means), dim))
    source_count = means.new_zeros(len(means))
    for source, evidence in sums.items():
        # 每路先做加权平均，再对有观测的来源等权融合，抑制重复视角主导结果。
        present = weights[source][:, 0] > .05
        fused += torch.where(present[:, None], evidence / weights[source].clamp_min(1e-6), 0.)
        source_count += present
    return F.normalize(fused, dim=-1), source_count


def train(views, geometry, initial, steps, name):
    features = torch.nn.Parameter(initial.clone())
    optimizer = torch.optim.Adam([features], lr=.014)
    schedule = np.random.default_rng(1123)
    opacity = geometry['opacity']
    loss_history = []
    for step in range(steps):
        if step % len(views) == 0:
            order = schedule.permutation(len(views))
        view = views[order[step % len(views)]]
        raw, alpha = view.raster(features, opacity)
        alpha = alpha.reshape(view.height, view.width)
        mask = alpha > .7
        if not mask.any():
            raise ValueError(f'{view.name}: insufficient alpha coverage')
        pixel_features = raw[mask] / alpha[mask][:, None].clamp_min(1e-6)
        cosine = F.cosine_similarity(pixel_features, view.teacher[mask], dim=-1, eps=1e-4)
        loss = 1 - cosine.mean() + .3 * F.l1_loss(pixel_features, view.teacher[mask])
        optimizer.zero_grad(set_to_none=True)
        loss.backward()
        optimizer.step()
        if step == 0 or (step + 1) % 40 == 0 or step + 1 == steps:
            loss_history.append(dict(step=step + 1, view=view.name, loss=float(loss.detach())))
            print(f'{name} {step + 1}/{steps} loss={loss_history[-1]["loss"]:.4f}', flush=True)
    return features.detach(), loss_history


def label_image(view, instance_lookup, labels):
    path = Path(view.record['mask'])
    mask = np.load(path)
    if mask.ndim != 2:
        raise ValueError(f'Expected H x W integer instance IDs: {path}')
    mask = np.asarray(Image.fromarray(mask.astype(np.int32)).resize((view.width, view.height), Image.Resampling.NEAREST))
    valid = (mask >= 0) & (mask < len(instance_lookup))
    categories = np.full(mask.shape, -1, dtype=np.int16)
    categories[valid] = instance_lookup[mask[valid]]
    return torch.from_numpy(categories).to(DEVICE).long()


@torch.no_grad()
def build_prototypes(views, instance_lookup, labels):
    estimates = [[] for _ in labels]
    for view in views:
        target = label_image(view, instance_lookup, labels)
        for category, samples in enumerate(estimates):
            mask = target == category
            if int(mask.sum()) >= 32:
                samples.append(F.normalize(view.teacher[mask].mean(0), dim=0))
    for label, samples in zip(labels, estimates):
        if not samples:
            raise ValueError(f'No training examples for class {label}')
    return torch.stack([F.normalize(torch.stack(samples).mean(0), dim=0) for samples in estimates])


@torch.no_grad()
def fit_linear_probe(views, instance_lookup, labels):
    # 保持高斯训练无类别标签。只用训练视角的教师特征和标签拟合共享线性读出。
    inputs, targets = [], []
    for view in views:
        target = label_image(view, instance_lookup, labels).flatten()[::8]
        valid = target >= 0
        inputs.append(view.teacher.flatten(0, 1)[::8][valid])
        targets.append(target[valid])
    target = torch.cat(targets)
    features = torch.cat(inputs)
    features = torch.cat([features, torch.ones_like(features[:, :1])], dim=-1)
    frequency = torch.bincount(target, minlength=len(labels)).float()
    weights = frequency.clamp_min(1).pow(-.5)[target]
    weights /= weights.mean()
    weighted = features * weights[:, None]
    reg = torch.eye(features.shape[-1], device=DEVICE) * (1e-3 * len(target))
    reg[-1, -1] = 0
    return torch.linalg.solve(features.T @ weighted + reg,
                              weighted.T @ F.one_hot(target, len(labels)).float())


def rgb_image(view, size=None):
    with Image.open(view.record['image']) as image:
        return image.convert('RGB').resize(size or (view.width, view.height), Image.Resampling.LANCZOS)


def color_labels(category, n_classes):
    category = category.cpu().numpy()
    color = np.full((*category.shape, 3), 28, dtype=np.uint8)
    valid = (category >= 0) & (category < n_classes)
    color[valid] = PALETTE[category[valid]]
    return Image.fromarray(color)


def preview(path, panels, labels, view_name):
    width, height = panels[0][1].size
    canvas = Image.new('RGB', (3 * width, 2 * (height + 26) + 84), '#151922')
    draw = ImageDraw.Draw(canvas)
    draw.text((10, 9), f'Collaborative SemGauss  /  Replica {view_name}', fill='white')
    for index, (title, image) in enumerate(panels):
        x, row = (index % 3) * width, index // 3
        y = 30 + row * (height + 26)
        draw.text((x + 8, y + 5), title, fill='white')
        canvas.paste(image, (x, y + 22))
    for index, label in enumerate(labels):
        x, y = 12 + (index % 6) * (canvas.width // 6), canvas.height - 44 + (index // 6) * 19
        draw.rectangle((x, y + 2, x + 10, y + 12), fill=tuple(PALETTE[index]))
        draw.text((x + 15, y), label, fill='white')
    canvas.save(path)


def aggregate(sums, labels):
    metrics = {}
    for name, values in sums.items():
        matrix = values['conf']
        intersections = np.diag(matrix[:, :len(labels)])
        unions = matrix.sum(1) + matrix[:, :len(labels)].sum(0) - intersections
        active = matrix.sum(1) > 0
        per_class = {label: float(intersections[i] / unions[i]) for i, label in enumerate(labels) if active[i]}
        metrics[name] = dict(
            feature_cosine=values['cos'] / max(values['covered'], 1),
            feature_cosine_common_pixels=values['common_cos'] / max(values['common_count'], 1),
            feature_coverage=values['covered'] / values['pixels'],
            miou=float(np.mean(list(per_class.values()))) if per_class else None,
            pixel_accuracy=float(intersections.sum() / max(matrix.sum(), 1)),
            iou_by_class=per_class,
        )
    return metrics


@torch.no_grad()
def evaluate(views, geometry, variants, prototypes, instance_lookup, labels, output, probe):
    n = len(labels)
    sums = {name: dict(conf=np.zeros((n, n + 1), np.int64), cos=0., covered=0, pixels=0,
                       common_cos=0., common_count=0) for name in variants}
    psnrs, rows = [], []
    teacher_conf = np.zeros((n, n + 1), np.int64)
    query_index = labels.index('table') if 'table' in labels else 0
    for index, view in enumerate(views):
        target = label_image(view, instance_lookup, labels)
        rgba = np.asarray(rgb_image(view), dtype=np.float32) / 255
        directions = F.normalize(geometry['means'] - view.center, dim=-1)
        degree = int(math.sqrt(geometry['sh'].shape[1])) - 1
        rgb = (gsplat.spherical_harmonics(degree, directions, geometry['sh']) + .5).clamp_min(0)
        rendering = view.raster(rgb.contiguous(), geometry['opacity'])[0].clamp(0, 1)
        psnr = float(-10 * ((rendering - cuda(rgba)).square().mean().clamp_min(1e-10)).log10())
        psnrs.append(psnr)
        predictions, masks, similarities, query_scores = {}, {}, {}, {}
        for name, features in variants.items():
            raw, alpha = view.raster(features, geometry['opacity'])
            covered = (alpha.reshape(view.height, view.width) > .7) & (raw.norm(dim=-1) > 1e-4)
            normalized = F.normalize(raw, dim=-1)
            score = normalized @ prototypes.T
            categories = score if probe is None else normalized @ probe[:-1] + probe[-1]
            predictions[name] = torch.where(covered, categories.argmax(-1), n)
            masks[name] = covered
            similarities[name] = (normalized * view.teacher).sum(-1)
            if name == 'collaborative_refined':
                query_scores[name] = torch.where(covered, score[..., query_index], -1.)
        common = torch.stack(list(masks.values())).all(0)
        valid = target >= 0
        teacher_scores = view.teacher @ prototypes.T if probe is None else view.teacher @ probe[:-1] + probe[-1]
        teacher_codes = target[valid] * (n + 1) + teacher_scores.argmax(-1)[valid]
        teacher_conf += torch.bincount(teacher_codes, minlength=n * (n + 1)).reshape(n, n + 1).cpu().numpy()
        row = dict(view=view.name, rgb_psnr_db=psnr, labeled_pixels=int(valid.sum()))
        for name, prediction in predictions.items():
            stats, mask, cos = sums[name], masks[name], similarities[name]
            codes = target[valid] * (n + 1) + prediction[valid]
            matrix = torch.bincount(codes, minlength=n * (n + 1)).reshape(n, n + 1).cpu().numpy()
            stats['conf'] += matrix
            stats['cos'] += float(cos[mask].sum())
            stats['covered'] += int(mask.sum())
            stats['pixels'] += mask.numel()
            stats['common_cos'] += float(cos[common].sum())
            stats['common_count'] += int(common.sum())
            row[name] = dict(feature_cosine=float(cos[mask].mean()) if mask.any() else None,
                             evaluated_pixel_accuracy=float(np.diag(matrix[:, :n]).sum() / max(matrix.sum(), 1)))
        rows.append(row)
        source = rgb_image(view)
        render_image = Image.fromarray((rendering.cpu().numpy() * 255).round().astype(np.uint8))
        heat = ((query_scores['collaborative_refined'].clamp(0, 1) - .25).clamp(0, .75) / .75).cpu().numpy()
        overlay = np.asarray(source, dtype=np.float32) * (1 - .7 * heat[..., None]) + np.array([255, 90, 22]) * .7 * heat[..., None]
        preview(output / f'{index + 1:02d}_{view.name}.png', [
            ('Held-out RGB', source), ('3DGS RGB', render_image), ('Replica ground truth', color_labels(target, n)),
            ('Single source, refined', color_labels(predictions['single_refined'], n)),
            ('Two sources, refined', color_labels(predictions['collaborative_refined'], n)),
            (f'Visual query: {labels[query_index]}', Image.fromarray(overlay.round().astype(np.uint8))),
        ], labels, view.name)
    teacher_stats = dict(conf=teacher_conf, cos=1., covered=1, pixels=1, common_cos=1., common_count=1)
    teacher_result = aggregate({'teacher': teacher_stats}, labels)['teacher']
    teacher_result = {key: teacher_result[key] for key in ('miou', 'pixel_accuracy', 'iou_by_class')}
    return aggregate(sums, labels), rows, float(np.mean(psnrs)), teacher_result


@torch.no_grad()
def export_map(output, geometry, features, evidence, prototypes, labels):
    normalized = F.normalize(features, dim=-1)
    scores = normalized @ prototypes.T
    xyz = geometry['means'].cpu().numpy()
    score, category = scores.max(-1)
    colors = PALETTE[category.cpu().numpy()].copy()
    colors[evidence.cpu().numpy() == 0] = [70, 70, 70]
    np.savez_compressed(output / 'semantic_gaussians.npz', xyz=xyz,
                        scales=geometry['scales'].cpu().numpy(), rotations=geometry['rotations'].cpu().numpy(),
                        opacity=geometry['opacity'].cpu().numpy(), features=features.half().cpu().numpy(),
                        prototypes=prototypes.cpu().numpy(), labels=np.asarray(labels),
                        source_count=evidence.cpu().numpy(), class_index=category.cpu().numpy(),
                        cosine_score=score.cpu().numpy())
    # 仅提供评估可读的 PLY 预览，完整语义特征在 NPZ 中。
    from plyfile import PlyElement
    vertices = np.empty(len(xyz), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                        ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    for i, key in enumerate(('x', 'y', 'z')):
        vertices[key] = xyz[:, i]
    for i, key in enumerate(('red', 'green', 'blue')):
        vertices[key] = colors[:, i]
    PlyData([PlyElement.describe(vertices, 'vertex')], text=False).write(output / 'semantic_points.ply')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--geometry', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--steps', type=int, default=160)
    parser.add_argument('--size', type=int, default=256)
    parser.add_argument('--opacity-min', type=float, default=.015)
    parser.add_argument('--decoder', choices=('prototype', 'linear'), default='prototype')
    parser.add_argument('--classes', default='wall,floor,ceiling,table,chair,sofa,bed,door,window,cabinet,desk,indoor-plant')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    torch.manual_seed(1123)
    manifest = read_json(args.cache / 'views.json')
    scene = Path(manifest['scene'])
    geometry = load_geometry(args.geometry, args.opacity_min)
    labels = [label.strip() for label in args.classes.split(',') if label.strip()]
    if not 1 <= len(labels) <= len(PALETTE) or len(set(labels)) != len(labels):
        raise ValueError('Supply up to 12 distinct semantic class names')
    lookup = {int(key): val for key, val in read_json(scene / 'object_class_lookup.json').items() if int(key) >= 0}
    instance_lookup = np.full(max(lookup) + 1, -1, dtype=np.int16)
    for key, value in lookup.items():
        if value in labels:
            instance_lookup[key] = labels.index(value)
    all_views = {}
    height = max(1, round(args.size * manifest['input_height'] / manifest['input_width']))
    with np.load(args.cache / 'teacher.npz') as teachers:
        for record in manifest['a'] + manifest['b'] + manifest['held_out']:
            view = View(record, teachers[record['name']], height, args.size)
            view.project(geometry)
            all_views[view.name] = view
    train_views = [all_views[v['name']] for v in manifest['a'] + manifest['b']]
    held_out = [all_views[v['name']] for v in manifest['held_out']]
    print(f'Geometry: {len(geometry["means"]):,} Gaussians; {len(held_out)} held-out views', flush=True)
    prototypes = build_prototypes(train_views, instance_lookup, labels)
    probe = fit_linear_probe(train_views, instance_lookup, labels) if args.decoder == 'linear' else None
    variants, evidence, histories = {}, {}, {}
    for name in ('single', 'collaborative'):
        views = [all_views[view_name] for view_name in manifest[name]]
        initial, evidence[name] = fuse_initial(views, geometry, manifest['feature_dim'])
        variants[f'{name}_initial'] = initial
        variants[f'{name}_refined'], histories[name] = train(views, geometry, initial, args.steps, name)
    scores, rows, rgb_psnr, teacher_score = evaluate(held_out, geometry, variants, prototypes, instance_lookup,
                                                     labels, args.output, probe)
    export_map(args.output, geometry, variants['collaborative_refined'], evidence['collaborative'], prototypes, labels)
    if probe is not None:
        np.save(args.output / 'semantic_linear_probe.npy', probe.cpu().numpy())
    metrics = dict(scene=scene.name, geometry=str(args.geometry), grouping=manifest['grouping'],
                   feature_dim=manifest['feature_dim'], gaussians=len(geometry['means']),
                   gaussians_before_filter=geometry['total_vertices'], opacity_min=args.opacity_min,
                   train_views={name: manifest[name] for name in ('single', 'collaborative')},
                   test_views=[view.name for view in held_out], render_width=args.size, render_height=height,
                   dino_teacher_size=[manifest['input_width'], manifest['input_height']],
                   depth_source='measured_z_with_3dgs_fallback' if any(Path(v.record['depth']).is_file() for v in train_views)
                   else '3dgs_expected_depth', classes=labels, refinement_steps=args.steps,
                   geometry_psnr_db=rgb_psnr, decoder=args.decoder, teacher_2d=teacher_score,
                   results=scores, per_view=rows, loss_history=histories,
                   backprojection_support={name: dict(at_least_one=float((count > 0).float().mean()),
                                                       at_least_two=float((count > 1).float().mean()))
                                           for name, count in evidence.items()},
                   wall_time_seconds=round(time.monotonic() - start, 2), gpu=torch.cuda.get_device_name())
    (args.output / 'metrics.json').write_text(json.dumps(metrics, indent=2, allow_nan=False), encoding='utf-8')
    print(json.dumps(dict(rgb_psnr=rgb_psnr, scores=scores, seconds=metrics['wall_time_seconds']), indent=2), flush=True)


if __name__ == '__main__':
    main()
