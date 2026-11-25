"""共享水平位姿配准与独立深度验证，配准过程只接收带噪点云。"""

import math

import numpy as np
from scipy.spatial import cKDTree


def transform(points, pose):
    return points @ pose[:3, :3].T + pose[:3, 3]


def yaw_angle(matrix):
    return math.atan2(matrix[0, 2], matrix[0, 0])


def horizontal_pose(yaw, xz_shift, pivot):
    c, s = math.cos(yaw), math.sin(yaw)
    result = np.eye(4)
    result[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    result[:3, 3] = pivot - result[:3, :3] @ pivot + [xz_shift[0], 0, xz_shift[1]]
    return result


def corrupted_pose(noise, seed, pivot):
    rng = np.random.default_rng(seed)
    movement = rng.uniform(-np.pi, np.pi)
    yaw_direction = 1 if rng.integers(0, 2) else -1
    shift = noise['translation_m'] * np.array([math.cos(movement), math.sin(movement)])
    return horizontal_pose(math.radians(yaw_direction * noise['yaw_deg']), shift, pivot)


def sample_depth(view, observation, stride=5):
    size = observation.shape[0]
    fx, fy, cx, cy = view['intrinsics']
    sx, sy = size / view['width'], size / view['height']
    cx, cy = (cx + .5) * sx - .5, (cy + .5) * sy - .5
    yy, xx = np.mgrid[2:size:stride, 2:size:stride]
    z = observation[yy, xx]
    good = (z > .20) & (z < 8.) & np.isfinite(z)
    z = z[good]
    points = np.column_stack(((xx[good] - cx) * z / (fx * sx), (yy[good] - cy) * z / (fy * sy), z))
    return transform(points, np.linalg.inv(view['world_to_camera']))


def reduce_cloud(points, voxel=.040, limit=27000):
    _, indexes = np.unique(np.floor(points / voxel).astype(np.int64), axis=0, return_index=True)
    if len(indexes) > limit:
        indexes = indexes[np.linspace(0, len(indexes) - 1, limit).astype(int)]
    return points[indexes]


def solve_step(source, target):
    a, b = source[:, [0, 2]], target[:, [0, 2]]
    from_center, to_center = a.mean(0), b.mean(0)
    u, _, v = np.linalg.svd((a - from_center).T @ (b - to_center))
    row_rotation = u @ v
    if np.linalg.det(row_rotation) < 0:
        u[:, -1] *= -1
        row_rotation = u @ v
    offset = to_center - from_center @ row_rotation
    matrix = np.eye(4)
    matrix[np.ix_([0, 2], [0, 2])] = row_rotation.T
    matrix[[0, 2], 3] = offset
    return matrix


def residual(tree, points, trimming):
    distance, _ = tree.query(points, workers=2)
    n = max(1, int(len(distance) * trimming))
    trimmed = np.partition(distance, n - 1)[:n]
    return float(np.sqrt(np.mean(trimmed**2)))


def register(tree, fitting, validating, pivot, config):
    # 多初值控制局部最小值。只在配准帧上选修正量，用不同位姿的深度帧决定是否采用。
    identity = np.eye(4)
    best, baseline = identity, residual(tree, fitting, config['distance_trim'])
    best_score = baseline
    n = max(3, int(len(fitting) * config['distance_trim']))
    for start in config['yaw_starts_deg']:
        estimate = horizontal_pose(math.radians(start), (0., 0.), pivot)
        for _ in range(config['iterations']):
            moved = transform(fitting, estimate)
            distances, indices = tree.query(moved, workers=2)
            subset = np.argpartition(distances, n - 1)[:n]
            step = solve_step(moved[subset], tree.data[indices[subset]])
            estimate = step @ estimate
            shift = np.linalg.norm(transform(pivot[None], estimate)[0] - pivot)
            if shift > config['max_shift_m'] or abs(math.degrees(yaw_angle(estimate))) > config['max_abs_yaw_deg']:
                break
            score = residual(tree, transform(fitting, estimate), config['distance_trim'])
            if score < best_score:
                best, best_score = estimate, score
            if abs(yaw_angle(step)) < .00035 and np.linalg.norm(step[:3, 3]) < .0014:
                break
    before = residual(tree, validating, config['distance_trim'])
    after = residual(tree, transform(validating, best), config['distance_trim'])
    gain = before - after
    accepted = gain >= config['validation_min_absolute_gain_m'] and gain >= config['validation_min_relative_gain'] * before
    diagnostics = dict(accepted=accepted, fit_before_m=baseline, fit_after_m=best_score,
                       validation_before_m=before, validation_after_m=after,
                       estimated_yaw_deg=math.degrees(yaw_angle(best)),
                       estimated_shift_at_reference_m=float(np.linalg.norm(transform(pivot[None], best)[0] - pivot)))
    return best, best if accepted else identity, diagnostics
