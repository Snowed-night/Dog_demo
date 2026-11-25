"""从中文物品指令到语义地图查询、机载复查和物理取物的完整演示。"""

import argparse
import heapq
import json
import math
from pathlib import Path

import cv2
import mujoco
import numpy as np
import torch
from PIL import Image

from dog_fetch_demo import Fetch, START
from home_showcase_scene import DOOR_X, FLOOR_BOUNDS, ROOM_NAMES, room_for, scenic_model


OBJECTS = {
    'bottle': dict(name='水瓶', terms=('水瓶', '瓶装水', '瓶子'), colors=[(83, 117)], reference=.017),
    'cup': dict(name='水杯', terms=('水杯', '杯子'), colors=[(55, 81)], reference=.025),
    'apple': dict(name='苹果', terms=('苹果',), colors=[(0, 8), (171, 179)], reference=.029),
    'banana': dict(name='香蕉', terms=('香蕉',), colors=[(17, 36)], reference=.014),
}


COMMAND = '去厨房拿水瓶，然后带回来。'


def parse_command(text):
    rooms = [key for key, label in ROOM_NAMES.items() if label in text]
    nouns = [key for key, spec in OBJECTS.items() if any(noun in text for noun in spec['terms'])]
    if len(rooms) != 1 or len(nouns) != 1:
        raise ValueError('请指定一个房间和一种物品')
    return rooms[0], nouns[0]


def detect_rgbd(rgb, depth, center, axes, fovy, kind, room=None, specs=OBJECTS):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    spec = specs[kind]
    mask = np.zeros(depth.shape, np.uint8)
    saturation = 115 if kind == 'bottle' else 145
    for lower, upper in spec['colors']:
        mask |= cv2.inRange(hsv, np.array([lower, saturation, 55]), np.array([upper, 255, 255]))
    num, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    height, width = depth.shape
    f = height / (2 * math.tan(math.radians(fovy / 2)))
    for part in sorted(range(1, num), key=lambda i: -stats[i, cv2.CC_STAT_AREA]):
        if not 14 <= stats[part, cv2.CC_STAT_AREA] <= spec.get('fraction_limit', .26) * height * width:
            continue
        row, col = np.where((labels == part) & (depth > .045) & (depth < 2.8) & np.isfinite(depth))
        if len(row) < 14:
            continue
        z = depth[row, col]
        camera = np.c_[(col - (width - 1) / 2) * z / f, -(row - (height - 1) / 2) * z / f, -z]
        points = camera @ axes.T + center
        position = np.median(points, axis=0)
        if not .365 < position[2] < .88 or (room is not None and room_for(position) != room):
            continue
        sightline = position[:2] - center[:2]
        position[:2] += spec['reference'] * sightline / max(1e-6, np.linalg.norm(sightline))
        # 仅从实测像素回投表面，不读取场景物品位姿。
        return dict(position=position, bbox=[int(col.min()), int(row.min()), int(col.max()), int(row.max())],
                    pixels=len(row), points=points[::7], colors=rgb[row[::7], col[::7]])
    return None


def capture(renderer, model, data, camera_name):
    camera = model.camera(camera_name)
    renderer.update_scene(data, camera=camera_name)
    rgb = renderer.render().copy()
    renderer.enable_depth_rendering()
    try:
        depth = renderer.render().copy()
    finally:
        renderer.disable_depth_rendering()
    return rgb, depth, data.cam_xpos[camera.id].copy(), data.cam_xmat[camera.id].reshape(3, 3).copy(), float(camera.fovy[0])


class FloorMap:
    def __init__(self, model):
        self.step = .05
        self.xmin, xmax, self.ymin, ymax = FLOOR_BOUNDS
        self.xmax, self.ymax = xmax, ymax
        yy, xx = np.mgrid[self.ymin:ymax:self.step, self.xmin:xmax:self.step]
        self.floor = np.ones(xx.shape, dtype=bool)
        for index in range(model.ngeom):
            item = model.geom(index)
            if item.bodyid[0] != 0 or item.type[0] != mujoco.mjtGeom.mjGEOM_BOX or not item.contype[0]:
                continue
            x, y, z = item.pos
            sx, sy, sz = item.size
            if z - sz >= .37 or z + sz <= .025:
                continue
            self.floor &= ~((np.abs(xx - x) < sx + .22) & (np.abs(yy - y) < sy + .22))

    def nearest(self, xy):
        cells = np.argwhere(self.floor)
        projected = np.asarray([self.point(tuple(p)) for p in cells])
        return tuple(cells[np.argmin(np.linalg.norm(projected - xy, axis=1))])

    def point(self, cell):
        return np.array([self.xmin + cell[1] * self.step, self.ymin + cell[0] * self.step])

    def valid(self, xy):
        x = round((xy[0] - self.xmin) / self.step)
        y = round((xy[1] - self.ymin) / self.step)
        return 0 <= y < self.floor.shape[0] and 0 <= x < self.floor.shape[1] and self.floor[y, x]

    def line_clear(self, start, end):
        n = max(2, int(np.linalg.norm(end - start) / .022))
        return all(self.valid(xy) for xy in np.linspace(start, end, n))

    def path(self, start, dest):
        a, b = self.nearest(start), self.nearest(dest)
        back, costs, queue = {}, {a: 0.}, [(0., a)]
        while queue:
            _, current = heapq.heappop(queue)
            if current == b:
                break
            for dy, dx in ((-1, 0), (0, -1), (0, 1), (1, 0), (-1, -1), (1, -1), (-1, 1), (1, 1)):
                y, x = current[0] + dy, current[1] + dx
                if not (0 <= y < self.floor.shape[0] and 0 <= x < self.floor.shape[1] and self.floor[y, x]):
                    continue
                if dy and dx and not (self.floor[current[0], x] and self.floor[y, current[1]]):
                    continue
                cost = costs[current] + math.hypot(dx, dy)
                next_cell = (y, x)
                if cost < costs.get(next_cell, np.inf):
                    costs[next_cell], back[next_cell] = cost, current
                    heapq.heappush(queue, (cost + math.hypot(y - b[0], x - b[1]), next_cell))
        if b not in costs:
            raise RuntimeError('The map has no safe route to the requested object')
        chain = [b]
        while chain[-1] != a:
            chain.append(back[chain[-1]])
        trace = [start] + [self.point(cell) for cell in reversed(chain)]
        if self.valid(dest):
            trace[-1] = dest.copy()
        result, anchor = [trace[0]], 0
        while anchor < len(trace) - 1:
            next_index = len(trace) - 1
            while next_index > anchor + 1 and not self.line_clear(trace[anchor], trace[next_index]):
                next_index -= 1
            result.append(trace[next_index])
            anchor = next_index
        return np.asarray(result)


def build_inventory(model, data, renderer, output):
    observations = {}
    output.joinpath('survey').mkdir(exist_ok=True)
    for room in ROOM_NAMES:
        for i in range(3):
            name = f'survey_{room}_{i}'
            rgbd = capture(renderer, model, data, name)
            Image.fromarray(rgbd[0]).save(output / 'survey' / f'{name}.jpg', quality=93)
            for kind in OBJECTS:
                result = detect_rgbd(*rgbd, kind, room)
                if result:
                    observations.setdefault((room, kind), []).append((name, result))
    objects = []
    cloud, rgb, classes = [], [], []
    for (room, kind), detections in observations.items():
        if len(detections) < 2:
            continue
        centers = np.asarray([result['position'] for _, result in detections])
        distances = np.linalg.norm(centers[:, None, :] - centers[None], axis=-1)
        reference = (distances <= .11).sum(axis=1).argmax()
        cluster = np.flatnonzero(distances[reference] <= .11)
        if len(cluster) < 2:
            continue
        center = np.median(centers[cluster], axis=0)
        compact = np.concatenate([detections[i][1]['points'] for i in cluster])
        colors = np.concatenate([detections[i][1]['colors'] for i in cluster])
        _, representatives = np.unique(np.floor(compact / .014).astype(int), axis=0, return_index=True)
        cloud.append(compact[representatives])
        rgb.append(colors[representatives])
        identifier = len(objects)
        classes.append(np.full(len(representatives), identifier, np.int16))
        objects.append(dict(id=identifier, room=room, label=kind, center=center.tolist(), support_views=len(cluster),
                            survey_frames=[detections[i][0] for i in cluster], mapped_surfels=len(representatives)))
    if not objects:
        raise RuntimeError('The RGB-D survey found no objects with two-view support')
    means = np.concatenate(cloud)
    np.savez_compressed(output / 'semantic_surfels.npz', means=means.astype('float32'),
                        scale=np.full(means.shape, .011, np.float32), opacity=np.full(len(means), .65, np.float32),
                        rgb=np.concatenate(rgb), object_id=np.concatenate(classes))
    return objects


class Showcase(Fetch):
    def __init__(self, args, model=None):
        args.video = False
        if model is None:
            model = scenic_model(args.a1, args.output / 'scene_assets')
        super().__init__(args, model)
        self.snapshots, self.planned_paths, self.rechecks = [], [], []
        self.floor = FloorMap(self.model)
        self.map_data = None

    def tick(self, velocity=None, target=None):
        super().tick(velocity, target)
        # 保存物理仿真的实际状态供双视角重放，视频渲染独立于轨迹控制。
        self.snapshots.append((float(self.data.time), self.data.qpos.copy(), self.phase))

    def wait(self, seconds):
        for _ in range(round(seconds / .02)):
            self.tick()

    def goto_via_map(self, destination, heading=0., **kwargs):
        route = self.floor.path(self.robot.xy, destination)
        self.planned_paths.append(route.tolist())
        for i, target in enumerate(route[1:]):
            last = i == len(route) - 2
            upcoming = heading if last else math.atan2(*(route[i + 2] - target)[::-1])
            self.go(target, upcoming, **kwargs)

    def run(self):
        objects = build_inventory(self.model, self.data, self.renderer, self.args.output)
        room, label = parse_command(self.args.command)
        matches = [item for item in objects if item['room'] == room and item['label'] == label]
        if len(matches) != 1:
            raise RuntimeError(f'Expected one map candidate, found {len(matches)} for {room}/{label}')
        requested = matches[0]
        alternate_queries = {}
        for phrase in ('去客厅拿苹果', '去客厅拿香蕉', '去厨房拿水杯'):
            zone, noun = parse_command(phrase)
            alternate_queries[phrase] = [item['id'] for item in objects if item['room'] == zone and item['label'] == noun]
        self.map_data = dict(objects=objects, requested=requested, command=self.args.command, alternate_queries=alternate_queries,
                             floor_bounds=FLOOR_BOUNDS, partition_x=DOOR_X, planned_paths=self.planned_paths,
                             live_rechecks=self.rechecks, map_method='multi-view RGB-D color-classified survey')
        if label != 'bottle':
            raise RuntimeError('本轮物理夹取参数适配水瓶，其他物体支持地图检索')
        self.stage('MAP_READY', mapped_objects=len(objects))
        self.wait(.65)
        self.stage('MAP_QUERY', requested_object=requested)
        self.wait(.70)
        target = np.asarray(requested['center'])
        # 观察点相对目标从房门一侧选出，需位于目的房间的可行走区域。
        look_from = np.array([max(DOOR_X + .115, target[0] - .94), np.clip(target[1], -.13, .13)])
        dock = target[:2] - np.array([.308, 0.])
        self.stage('EXPLORE_ROOM', observation_goal_xy=look_from.tolist(), planned_dock_xy=dock.tolist())
        self.goto_via_map(look_from, position_tolerance=.095, speed_limit=.35)
        observed = None
        for offset in (0., .22, -.22):
            if offset:
                self.go(self.robot.xy, offset, timeout=6., position_tolerance=.17, keep_heading=True, yaw_limit=.40)
            self.wait(.24)
            candidate = detect_rgbd(*capture(self.renderer, self.model, self.data, 'nose_rgbd'), label, room)
            good = bool(candidate and np.linalg.norm(candidate['position'] - target) <= .16)
            self.rechecks.append(dict(time_s=float(self.data.time), camera_xy=self.robot.xy.tolist(), verified=good,
                                      position=candidate['position'].tolist() if candidate else None,
                                      bbox=candidate['bbox'] if candidate else None))
            if good:
                observed = candidate
                break
        if observed is not None:
            self.stage('ROOM_CONFIRM', observed_xyz=observed['position'].tolist(), pixel_box=observed['bbox'])
            self.wait(.40)
        self.stage('APPROACH_OBJECT')
        # 用最近一次实测位置略调停靠点，找不到时继续到地图预测的近场观察点。
        if observed is not None:
            dock = .5 * (dock + observed['position'][:2] - [.308, 0.])
        self.goto_via_map(dock, position_tolerance=.078)
        self.stage('SEARCH_OBJECT')
        samples = []
        for _ in range(5):
            measurement = self.detect_cap()
            if measurement is not None and np.linalg.norm(measurement[0] - target) < .12:
                samples.append(measurement)
            self.wait(.12)
        if len(samples) < 3:
            raise RuntimeError('The mounted RGB-D camera could not verify the selected map object')
        close = np.median([sample[0] for sample in samples], axis=0)
        initial_cap = self.data.geom('bottle_cap').xpos.copy()
        self.stage('ALIGN_OBJECT', rgbd_target_xyz=close.tolist(), detected_frames=len(samples),
                   vision_error_for_audit_m=float(np.linalg.norm(close - initial_cap)))
        self.pick_carry_place(close)
        self.wait(1.)

    def finish(self, failure):
        if self.map_data:
            (self.args.output / 'semantic_inventory.json').write_text(
                json.dumps(self.map_data, ensure_ascii=False, indent=2), encoding='utf-8')
        if self.snapshots:
            ticks, states, phases = zip(*self.snapshots)
            np.savez_compressed(self.args.output / 'physics_replay.npz', time=ticks, qpos=states, phase=phases)
        super().finish(failure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('a1', 'policy', 'output'):
        parser.add_argument(f'--{name}', type=Path, required=True)
    parser.add_argument('--command', default=COMMAND)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(2)
    trial = Showcase(args)
    failure = None
    try:
        trial.run()
    except Exception as problem:
        failure = str(problem)
        print(f'FAILED {trial.phase}: {problem}', flush=True)
    finally:
        trial.finish(failure)
    return int(failure is not None)


if __name__ == '__main__':
    raise SystemExit(main())
