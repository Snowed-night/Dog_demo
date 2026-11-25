"""评估机身 RGB-D 相机的多帧识别，并从地图副本清除选中实例的语义。"""

import argparse
import json
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image
from scipy.spatial import cKDTree

from camera_manifest import read_capture_views
from prepare import extract


MIN_PIXELS = 300
EXCLUDED = {'wall', 'floor', 'ceiling'}


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def write(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding='utf-8')


@torch.inference_mode()
def image_features(views, weights, pca_path, prototypes):
    height, width = views[0]['height'], views[0]['width']
    vectors = extract(views, weights, (height, width), Path('third_party'))
    with np.load(pca_path) as pca:
        average = torch.from_numpy(pca['mean']).cuda()
        basis = torch.from_numpy(pca['basis']).cuda()
    prototypes = torch.from_numpy(prototypes).cuda()
    for view in views:
        compressed = F.normalize((vectors[view['name']].cuda() - average) @ basis, dim=-1)
        image = F.interpolate(compressed.permute(2, 0, 1)[None], (height, width), mode='bilinear',
                              align_corners=False)[0].permute(1, 2, 0)
        yield (F.normalize(image, dim=-1) @ prototypes.T).cpu().numpy()


def observed_surface(mask, depth, record, stride=1):
    row, col = np.nonzero(mask & (depth > .1) & (depth < 8) & np.isfinite(depth))
    row, col = row[::stride], col[::stride]
    z = depth[row, col]
    fx, fy, cx, cy = record['intrinsics']
    xyz = np.stack(((col - cx) * z / fx, (row - cy) * z / fy, z), axis=1)
    camera_to_world = np.linalg.inv(record['world_to_camera'])
    return xyz @ camera_to_world[:3, :3].T + camera_to_world[:3, 3], z


def locate(mask, depth, record):
    points, z = observed_surface(mask, depth, record)
    if len(points) < 50:
        return None
    low, high = np.percentile(z, [15, 85])
    return np.median(points[(z >= low) & (z <= high)], axis=0)


def associate(scores, depth, view, labels, tracks, frame):
    winners = scores.argmax(-1)
    strength = scores.max(-1)
    gap = strength - np.partition(scores, -2, axis=-1)[..., -2]
    instances = np.zeros(depth.shape, np.uint16)
    assigned = set()
    for category, name in enumerate(labels):
        if name in EXCLUDED:
            continue
        semantic = (winners == category) & (strength >= .32) & (gap >= .018)
        semantic = cv2.morphologyEx(semantic.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        count, components, stats, _ = cv2.connectedComponentsWithStats(semantic, connectivity=8)
        for part in sorted(range(1, count), key=lambda i: -stats[i, cv2.CC_STAT_AREA]):
            if stats[part, cv2.CC_STAT_AREA] < MIN_PIXELS:
                continue
            mask = components == part
            position = locate(mask, depth, view)
            if position is None:
                continue
            options = [(float(np.linalg.norm(t['center'] - position)), t) for t in tracks.values()
                       if t['label'] == name and t['id'] not in assigned]
            if options and min(x[0] for x in options) < .52:
                track = min(options, key=lambda x: x[0])[1]
            else:
                identifier = len(tracks) + 1
                track = tracks[identifier] = dict(id=identifier, label=name, category=category,
                                                   center=position, frames=[], points=[])
            track['frames'].append(frame)
            track['points'].append(position)
            track['center'] = np.median(track['points'][-12:], axis=0)
            assigned.add(track['id'])
            instances[mask] = track['id']
    return instances


def different_views(indices, views):
    for i, index in enumerate(indices):
        first = np.asarray(views[index]['camera_to_world'])
        for other in indices[i + 1:]:
            second = np.asarray(views[other]['camera_to_world'])
            displacement = np.linalg.norm(first[:3, 3] - second[:3, 3])
            forward_dot = float(first[:3, 2] @ second[:3, 2])
            if displacement >= .12 or forward_dot <= .9848:
                return True
    return False


def evaluate(predicted, tracks, truth, names, labels, views, threshold):
    eligible, excluded = defaultdict(list), defaultdict(list)
    overlaps = defaultdict(list)
    for frame, gt in enumerate(truth):
        ids, counts = np.unique(gt, return_counts=True)
        output = predicted[frame]
        for identifier, total in zip(ids, counts):
            label = names.get(int(identifier))
            if total < MIN_PIXELS or label is None or label in EXCLUDED:
                continue
            if label not in labels:
                excluded[int(identifier)].append(frame)
                continue
            eligible[int(identifier)].append(frame)
            inside = output[gt == identifier]
            for track_id, common in zip(*np.unique(inside, return_counts=True)):
                if track_id == 0 or tracks[int(track_id)]['label'] != label:
                    continue
                union = total + np.count_nonzero(output == track_id) - common
                if common / union >= threshold:
                    overlaps[(int(identifier), int(track_id))].append((frame, float(common / union)))
    eligible = {key: ix for key, ix in eligible.items() if different_views(ix, views)}
    outside = {key: ix for key, ix in excluded.items() if different_views(ix, views)}
    pairs = []
    for (identifier, track_id), matches in overlaps.items():
        frames = [frame for frame, _ in matches]
        if identifier in eligible and different_views(frames, views):
            pairs.append(dict(object_id=identifier, track_id=track_id, label=names[identifier], frames=frames,
                              mean_iou=float(np.mean([iou for _, iou in matches]))))
    selected, taken_objects, taken_tracks = [], set(), set()
    for pair in sorted(pairs, key=lambda p: (len(p['frames']), p['mean_iou']), reverse=True):
        if pair['object_id'] in taken_objects or pair['track_id'] in taken_tracks:
            continue
        taken_objects.add(pair['object_id'])
        taken_tracks.add(pair['track_id'])
        selected.append(pair)
    return dict(correct_objects=len(selected), eligible_objects=len(eligible), matched=selected,
                eligible=[dict(object_id=key, label=names[key], frames=len(ix)) for key, ix in eligible.items()],
                out_of_vocabulary=[dict(object_id=key, label=names[key], frames=len(ix)) for key, ix in outside.items()])


def clear_map(scene, matches, tracks, predicted, depth, views):
    # GT 用于核对被选中的预测 ID。删除范围只由预测掩膜、深度和地图语义决定。
    xyz = scene['xyz']
    unit_features = scene['features'].astype(np.float32)
    unit_features /= np.maximum(np.linalg.norm(unit_features, axis=-1, keepdims=True), 1e-6)
    compatibility = unit_features @ scene['prototypes'].T
    categories = compatibility.argmax(-1)
    edited = []
    union = np.zeros(len(xyz), dtype=bool)
    for match in matches:
        track_id = match['track_id']
        track = tracks[track_id]
        cls = track['category']
        candidates = np.flatnonzero((categories == cls) & (compatibility[:, cls] >= .35))
        coords = xyz[candidates]
        votes = np.zeros(len(candidates), dtype=np.int16)
        prior = np.linalg.norm(coords - track['center'], axis=1) <= 1.65
        surfaces = []
        for frame in track['frames']:
            record = views[frame]
            surface, _ = observed_surface(predicted[frame] == track_id, depth[frame], record, stride=12)
            surfaces.append(surface[np.linalg.norm(surface - track['center'], axis=1) <= 1.65])
            pose = np.asarray(record['world_to_camera'])
            camera = coords @ pose[:3, :3].T + pose[:3, 3]
            z = camera[:, 2]
            fx, fy, cx, cy = record['intrinsics']
            safe_z = np.maximum(z, .1)
            u = np.rint(fx * camera[:, 0] / safe_z + cx).astype(int)
            v = np.rint(fy * camera[:, 1] / safe_z + cy).astype(int)
            good = np.flatnonzero(prior & (z > .1) & (u >= 0) & (v >= 0)
                                  & (u < record['width']) & (v < record['height']))
            observed_z = depth[frame, v[good], u[good]]
            hit = ((predicted[frame, v[good], u[good]] == track_id) & (observed_z > .1)
                   & (np.abs(z[good] - observed_z) <= .12 + .045 * observed_z))
            votes[good[hit]] += 1
        verified = votes >= 2
        surface = np.concatenate(surfaces)
        if verified.any() and len(surface) >= 100:
            # 高斯椭球可能跨过像素掩膜边界。只在多帧表面的局部范围内扩展同类高斯，
            # 球面距离约束避免把附近不同深度的同类物体整个复制到清除列表。
            minimum, maximum = np.quantile(surface, [.01, .99], axis=0)
            region = prior & ((coords >= minimum - .25) & (coords <= maximum + .25)).all(-1)
            nearby = np.flatnonzero(region)
            proximity, _ = cKDTree(surface).query(coords[nearby])
            radii = scene['scales'][candidates[nearby]].max(axis=1).clip(0, .07)
            verified[nearby[proximity <= .20 + radii]] = True
        indices = candidates[verified]
        union[indices] = True
        edited.append(dict(object_id=match['object_id'], track_id=track_id, label=track['label'],
                           category=cls, gaussians=len(indices), matched_frames=match['frames']))
    scene['features'][union] = 0
    for field in ('source_count', 'cosine_score'):
        if field in scene:
            scene[field][union] = 0
    if 'class_index' in scene:
        scene['class_index'][union] = -1
    scene['cleared_semantics'] = union
    return edited, int(union.sum())


def run(args):
    views = read_capture_views(args.capture)
    names = {row['id']: row['class_name'] for row in read(args.lookup)['objects']}
    with np.load(args.capture / 'rgbd_ground_truth.npz') as capture:
        depth, truth = capture['depth'], capture['instances']
    with np.load(args.semantic_map) as contents:
        scene = {key: contents[key] for key in contents.files}
    labels = scene['labels'].tolist()
    with np.load(args.projection) as projection:
        scores, valid = projection['scores'], projection['valid']
    prediction = {mode: [] for mode in ('camera_only', 'camera_map')}
    tracks = {mode: {} for mode in prediction}
    snapshots = []
    for frame, image in enumerate(image_features(views, args.weights, args.pca, scene['prototypes'])):
        # 只在地图表面与当前实测深度一致处读取地图分数。
        combined = np.where(valid[frame, ..., None], .55 * image + .45 * scores[frame].astype(np.float32), image)
        for mode, value in [('camera_only', image), ('camera_map', combined)]:
            result = associate(value, depth[frame], views[frame], labels, tracks[mode], frame)
            prediction[mode].append(result)
        snapshots.append(combined.argmax(-1).astype(np.int8))
    prediction = {name: np.stack(value) for name, value in prediction.items()}
    results = {mode: {f'iou_{threshold}': evaluate(value, tracks[mode], truth, names, labels, views, threshold)
                      for threshold in (.30, .50)} for mode, value in prediction.items()}
    args.output.mkdir(parents=True, exist_ok=True)
    report = dict(frames=len(views), min_visible_pixels=MIN_PIXELS, labels=labels,
                  map_valid_fraction=float(valid.mean()), results=results)
    if not args.recognition_only:
        # 同一个预测 ID 须在两个不同视角同时满足类别和 IoU 条件，可进入语义编辑测试。
        matches = results['camera_map']['iou_0.5']['matched']
        edits, total = clear_map(scene, matches, tracks['camera_map'], prediction['camera_map'], depth, views)
        np.savez_compressed(args.output / 'map_semantics_cleared.npz', **scene)
        np.savez_compressed(args.output / 'camera_predictions.npz', instances=prediction['camera_map'], labels=snapshots)
        report.update(edits=edits, gaussians_cleared=total)
        print(f'Applied {len(edits)} instance edits to {total:,} Gaussians', flush=True)
    write(args.output / 'recognition.json', report)
    for mode, values in results.items():
        for iou, result in values.items():
            print(mode, iou, result['correct_objects'], '/', result['eligible_objects'],
                  [(m['object_id'], m['label']) for m in result['matched']], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('capture', 'semantic-map', 'projection', 'lookup', 'weights', 'pca', 'output'):
        parser.add_argument(f'--{name}', type=Path, required=True)
    parser.add_argument('--recognition-only', action='store_true')
    run(parser.parse_args())


if __name__ == '__main__':
    main()
