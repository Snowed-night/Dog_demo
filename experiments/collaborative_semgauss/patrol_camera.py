"""让装有固定 RGB-D 相机的 A1 沿多站点路线巡视 Replica 室内。"""

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
import torch
from scipy import ndimage

from sim_navigation import A1, CAMERA_VFOV_DEG, STEP, SceneGrid, angle, build_model, shortest_paths, smooth_path


def route(navigation, station_count):
    """按可达性、站点净空和到已访站点的距离选点，不使用物体标注。"""
    labels, _ = ndimage.label(navigation.safe)
    counts = np.bincount(labels.ravel())
    counts[0] = 0
    component = labels == counts.argmax()
    r, c = np.where(component & (navigation.clearance >= .40))
    xy = navigation.world_xy(r, c)
    if not len(xy):
        raise ValueError('No safe camera stations in the scene')
    start = int(np.argmin(np.linalg.norm(xy - np.array([-1.57, -5.49]), axis=1)))
    stations = [start]
    legs = []
    for _ in range(station_count - 1):
        last = stations[-1]
        distance, parent = shortest_paths(navigation, (int(r[last]), int(c[last])))
        cost = distance[r, c]
        visited_distance = np.linalg.norm(xy[:, None, :] - xy[stations][None], axis=-1).min(axis=1)
        eligible = np.flatnonzero((cost >= 3.2) & (cost <= 6.2) & (visited_distance > 1.65))
        if not len(eligible):
            break
        score = visited_distance[eligible] + .30 * navigation.clearance[r[eligible], c[eligible]]
        score -= .14 * np.abs(cost[eligible] - 4.9)
        selected = int(eligible[np.argmax(score)])
        current = int(r[selected]), int(c[selected])
        start_cell = int(r[last]), int(c[last])
        cells = [current]
        while current != start_cell:
            current = tuple(parent[current])
            cells.append(current)
        raw = np.asarray([navigation.world_xy(*coord) for coord in cells[::-1]])
        legs.append(smooth_path(raw, navigation))
        stations.append(selected)
    if not legs:
        raise ValueError('Planner did not find a route that adds camera coverage')
    return xy[stations], legs


def preview(navigation, output, planned, points, stations):
    cell = np.array([navigation.cell(p) for p in np.vstack([planned, points])])
    low = (cell.min(0) - 9).clip(0)
    high = np.minimum(cell.max(0) + 10, navigation.walkable.shape)
    masked = navigation.walkable[low[0]:high[0], low[1]:high[1]]
    base = np.full((*masked.shape, 3), (54, 52, 45), np.uint8)
    base[masked] = (219, 225, 226)
    scale = min(8, 660 / max(masked.shape))
    canvas = cv2.resize(base, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)

    def pixel(point):
        y, x = navigation.cell(point)
        return round((x - low[1] + .5) * scale), round((y - low[0] + .5) * scale)

    for route_points, color, width in [(planned, (129, 143, 151), 2), (points, (209, 141, 31), 3)]:
        cv2.polylines(canvas, [np.asarray([pixel(p) for p in route_points], np.int32)], False, color, width, cv2.LINE_AA)
    for i, point in enumerate(stations):
        u, v = pixel(point)
        cv2.circle(canvas, (u, v), 9, (38, 100, 224), -1)
        cv2.putText(canvas, str(i + 1), (u - 4, v + 5), cv2.FONT_HERSHEY_SIMPLEX, .45, (255, 255, 255), 1)
    canvas = cv2.copyMakeBorder(canvas, 33, 18, 10, 10, cv2.BORDER_CONSTANT, value=(40, 34, 28))
    cv2.putText(canvas, 'A1 camera patrol   /   plan + actual path', (10, 22), cv2.FONT_HERSHEY_SIMPLEX,
                .48, (250, 250, 255), 1, cv2.LINE_AA)
    cv2.imwrite(str(output), canvas)


class Patrol:
    def __init__(self, args, navigation, stations, legs):
        self.args, self.grid, self.stations, self.legs = args, navigation, stations, legs
        self.planned = np.vstack([legs[0]] + [leg[1:] for leg in legs[1:]])
        task = dict(path=self.planned, target=np.r_[stations[-1], 0.])
        self.model = build_model(args.a1.resolve(), navigation, task)
        start_heading = math.atan2(*(legs[0][1] - legs[0][0])[::-1])
        self.a1 = A1(self.model, args.policy, stations[0], start_heading)
        self.camera = self.model.camera('forward_rgbd').id
        self.records, self.trace, self.events = [], [], []
        self.next_record = 0.
        self.visited = 1
        self.outside = 0

    def capture(self):
        pose = np.eye(4)
        pose[:3, :3] = self.a1.data.cam_xmat[self.camera].reshape(3, 3)
        pose[:3, 3] = self.a1.data.cam_xpos[self.camera]
        self.records.append((float(self.a1.data.time), pose))

    def tick(self, command):
        self.a1.advance(command)
        r, c = self.grid.cell(self.a1.xy)
        height, width = self.grid.walkable.shape
        self.outside += not (0 <= r < height and 0 <= c < width and self.grid.walkable[r, c])
        if self.a1.rot[2, 2] < .65 or self.a1.data.qpos[2] < .16:
            raise RuntimeError('A1 lost balance')
        self.trace.append([float(self.a1.data.time), *self.a1.xy, self.a1.yaw])
        if self.a1.data.time >= self.next_record:
            self.capture()
            self.next_record += self.args.interval

    def turn(self, yaw):
        for _ in range(round(8 / STEP)):
            remaining = angle(yaw - self.a1.yaw)
            if abs(remaining) < .16:
                for _ in range(15):
                    self.tick(np.zeros(3))
                return
            self.tick(np.array([0., 0., np.clip(1.6 * remaining, -.53, .53)]))

    def go(self, leg):
        index = 1
        nominal_distance = np.linalg.norm(np.diff(leg, axis=0), axis=1).sum()
        for _ in range(round((nominal_distance / .13 + 14) / STEP)):
            target = leg[index]
            delta = target - self.a1.xy
            distance = np.linalg.norm(delta)
            if distance < (.19 if index == len(leg) - 1 else .14):
                if index == len(leg) - 1:
                    for _ in range(18):
                        self.tick(np.zeros(3))
                    return
                index += 1
                continue
            error = angle(math.atan2(delta[1], delta[0]) - self.a1.yaw)
            row, col = self.grid.cell(self.a1.xy)
            margin = self.grid.clearance[row, col]
            speed = min(.35 if margin > .40 else .23, max(.15, .95 * distance))
            forward = speed * math.cos(error) if abs(error) < .61 else 0.
            self.tick(np.array([forward, 0., np.clip(1.55 * error, -.68, .68)]))
        raise RuntimeError(f'Stalled before patrol station {self.visited + 1}; waypoint {index}, remaining {distance:.2f} m')

    def event(self):
        record = dict(station=self.visited, time_s=float(self.a1.data.time), xy=self.a1.xy.tolist())
        self.events.append(record)
        print(json.dumps(record), flush=True)

    def run(self):
        for _ in range(52):
            self.tick(np.zeros(3))
        self.event()
        for index, leg in enumerate(self.legs):
            self.go(leg)
            self.visited += 1
            self.event()
            # 在站点向两侧观察，新增视角仍来自机身实际转动。
            yaw = self.a1.yaw
            self.turn(yaw + .74)
            self.turn(yaw - .67)
            if index + 1 == len(self.legs):
                self.turn(yaw)

    def finish(self, failure):
        self.capture()
        trace = np.asarray(self.trace)
        np.savez_compressed(self.args.output / 'camera_poses.npz', timestamp=[x[0] for x in self.records],
                            camera_to_sim=[x[1] for x in self.records], floor_y=self.grid.floor_y,
                            vfov_deg=CAMERA_VFOV_DEG)
        np.savetxt(self.args.output / 'trajectory.csv', trace, fmt='%.5f', delimiter=',', comments='', header='time,x,y,yaw')
        preview(self.grid, self.args.output / 'route.png', self.planned, trace[:, 1:3], self.stations)
        report = dict(success=failure is None and self.a1.contacts == 0 and self.outside == 0,
                      failure=failure, planned_stations=len(self.stations), visited_stations=self.visited,
                      seconds=float(self.a1.data.time), recorded_camera_frames=len(self.records),
                      traveled_m=float(np.linalg.norm(np.diff(trace[:, 1:3], axis=0), axis=1).sum()),
                      obstacle_contact_steps=self.a1.contacts, out_of_navmesh_steps=self.outside,
                      planned_route=self.planned.tolist(), station_events=self.events)
        (self.args.output / 'patrol.json').write_text(json.dumps(report, indent=2))
        print(json.dumps({key: value for key, value in report.items() if key != 'planned_route'}, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('grid', 'a1', 'policy', 'output'):
        parser.add_argument(f'--{key}', type=Path, required=True)
    parser.add_argument('--stations', type=int, default=5)
    parser.add_argument('--interval', type=float, default=.82)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(2)
    navigation = SceneGrid(args.grid)
    stations, legs = route(navigation, args.stations)
    patrol = Patrol(args, navigation, stations, legs)
    failure = None
    try:
        patrol.run()
    except RuntimeError as exc:
        failure = str(exc)
    patrol.finish(failure)
    return int(failure is not None)


if __name__ == '__main__':
    raise SystemExit(main())
