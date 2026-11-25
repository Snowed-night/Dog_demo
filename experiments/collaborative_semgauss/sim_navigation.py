"""用语义高斯地图检索家具，规划停靠位姿并驱动 A1 在 MuJoCo 中行走。"""

import argparse
import heapq
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import mujoco
import numpy as np
import torch
from scipy import ndimage

from query_map import query


STEP = .02
CAMERA_VFOV_DEG = 67.380135
NOMINAL = np.array([-.15, .55, -1.5, .15, .55, -1.5, -.15, .7, -1.5, .15, .7, -1.5])
JOINTS = [f'{leg}_{joint}_joint' for leg in ('FL', 'FR', 'RL', 'RR') for joint in ('hip', 'thigh', 'calf')]
MOVES = [(dz, dx, math.hypot(dz, dx)) for dz in (-1, 0, 1) for dx in (-1, 0, 1) if dz or dx]


def angle(value):
    return (value + np.pi) % (2 * np.pi) - np.pi


class SceneGrid:
    def __init__(self, path):
        with np.load(path) as scene:
            self.walkable = scene['walkable'].astype(bool)
            self.resolution = float(scene['resolution'])
            self.lower = scene['lower']
            self.floor_y = float(scene['floor_y'])
        self.clearance = ndimage.distance_transform_edt(self.walkable) * self.resolution
        self.safe = self.clearance >= .29

    def world_xy(self, rows, cols):
        return np.stack((self.lower[0] + (np.asarray(cols) + .5) * self.resolution,
                         -self.lower[2] - (np.asarray(rows) + .5) * self.resolution), axis=-1)

    def cell(self, xy):
        return (int(np.floor((-xy[1] - self.lower[2]) / self.resolution)),
                int(np.floor((xy[0] - self.lower[0]) / self.resolution)))

    def sim_position(self, replica_xyz):
        x, y, z = replica_xyz
        return np.array([x, -z, y - self.floor_y])

    def line(self, first, last, mask):
        count = max(2, int(np.ceil(np.linalg.norm(np.asarray(last) - first) / (self.resolution / 3))))
        for point in np.linspace(first, last, count):
            row, col = self.cell(point)
            if not (0 <= row < mask.shape[0] and 0 <= col < mask.shape[1] and mask[row, col]):
                return False
        return True


def shortest_paths(grid, goal):
    # 从停靠点反向搜索，每个网格保存距离和下一格。斜走时检查两侧净空。
    distance = np.full(grid.safe.shape, np.inf)
    parent = np.full((*grid.safe.shape, 2), -1, dtype=np.int32)
    distance[goal] = 0
    frontier = [(0., *goal)]
    height, width = grid.safe.shape
    while frontier:
        cost, row, col = heapq.heappop(frontier)
        if cost > distance[row, col]:
            continue
        for dy, dx, length in MOVES:
            y, x = row + dy, col + dx
            if not (0 <= y < height and 0 <= x < width and grid.safe[y, x]):
                continue
            if dy and dx and not (grid.safe[y, col] and grid.safe[row, x]):
                continue
            new_cost = cost + grid.resolution * length * (1 + .09 / grid.clearance[y, x])
            if new_cost < distance[y, x]:
                distance[y, x] = new_cost
                parent[y, x] = (row, col)
                heapq.heappush(frontier, (new_cost, y, x))
    return distance, parent


def smooth_path(path, grid):
    smooth = [path[0]]
    index = 0
    while index < len(path) - 1:
        look = len(path) - 1
        while look > index + 1 and not grid.line(path[index], path[look], grid.safe):
            look -= 1
        smooth.append(path[look])
        index = look
    return np.asarray(smooth)


def plan(navigation, semantic_map, label):
    # 物体中心来自地图实时检索。规划只读取语义结果和几何可行走区域。
    result = query(semantic_map, label, .65, .15)
    if not result['candidates']:
        raise RuntimeError(f'No 3D cluster for {label}')
    rows, cols = np.where(navigation.safe)
    xy = navigation.world_xy(rows, cols)
    for rank, candidate in enumerate(result['candidates'], start=1):
        target = navigation.sim_position(candidate['center_xyz'])
        range_to_target = np.linalg.norm(xy - target[:2], axis=1)
        ids = np.flatnonzero((range_to_target >= .58) & (range_to_target <= 1.22)
                            & (navigation.clearance[rows, cols] >= .34))
        sort_key = (np.abs(range_to_target[ids] - .83) - .33 * navigation.clearance[rows[ids], cols[ids]])
        for goal_id in ids[np.argsort(sort_key)][:80]:
            goal = int(rows[goal_id]), int(cols[goal_id])
            stop = xy[goal_id]
            to_target = target[:2] - stop
            direction = to_target / np.linalg.norm(to_target)
            # 终点需要朝向家具并保留前方净空。目标本身允许在不可行走区域。
            if not navigation.line(stop, stop + .35 * direction, navigation.walkable):
                continue
            distance, parent = shortest_paths(navigation, goal)
            start_ids = np.flatnonzero((distance[rows, cols] > 3.8) & (distance[rows, cols] < 6.0)
                                       & (navigation.clearance[rows, cols] >= .32))
            if not len(start_ids):
                continue
            start_score = np.abs(distance[rows[start_ids], cols[start_ids]] - 4.8)
            ordered = start_ids[np.argsort(start_score)]
            # 自动选一个和目标不同区的起点，偏好直线被墙或家具挡住的候选。
            start_id = next((i for i in ordered[:80]
                             if not navigation.line(xy[i], stop, navigation.walkable)), ordered[0])
            current = int(rows[start_id]), int(cols[start_id])
            cells = [current]
            while current != goal:
                current = tuple(parent[current])
                cells.append(current)
            path = np.array([navigation.world_xy(r, c) for r, c in cells])
            return dict(path=smooth_path(path, navigation), target=target, rank=rank, candidate=candidate,
                        heading=math.atan2(to_target[1], to_target[0]), center_to_goal_m=float(np.linalg.norm(to_target)))
    raise RuntimeError(f'No reachable stop for {label} candidates')


def obstacle_rectangles(mask, lower, upper):
    # 合并正好同宽的栅格障碍条，减少 MuJoCo 静态碰撞体数量。
    active = {}
    for row in range(lower[0], upper[0] + 1):
        if row < upper[0]:
            blocked = (~mask[row, lower[1]:upper[1]]).astype(np.int8)
            starts, = np.where(np.diff(blocked, prepend=0) > 0)
            ends, = np.where(np.diff(blocked, append=0) < 0)
            runs = {(int(a + lower[1]), int(b + lower[1] + 1)) for a, b in zip(starts, ends)}
        else:
            runs = set()
        for a, b in set(active) - runs:
            yield active.pop((a, b)), row, a, b
        for run in runs:
            active.setdefault(run, row)


def build_model(asset, navigation=None, task=None):
    xml = ET.parse(asset)
    root = xml.getroot()
    root.find('compiler').set('meshdir', str(asset.parent / 'assets'))
    root.find('compiler').set('texturedir', str(asset.parent / 'assets'))
    root.find('option').set('timestep', '.002')
    # 用原策略的关节 PD 计算电机力矩，网格障碍和地面接触由物理引擎求解。
    root.remove(root.find('actuator'))
    motors = ET.SubElement(root, 'actuator')
    for name in JOINTS:
        ET.SubElement(motors, 'motor', joint=name, gear='1', ctrlrange='-33.5 33.5')
    keyframes = root.find('keyframe')
    if keyframes is not None:
        root.remove(keyframes)
    body = root.find('worldbody')
    # 相机固定在 A1 机身，使用关节仿真后的真实机体滚转、俯仰和偏航。
    ET.SubElement(body.find("body[@name='trunk']"), 'camera', name='forward_rgbd',
                  pos='.19 0 .22', xyaxes='0 -1 0 -.156434 0 .987688', fovy=str(CAMERA_VFOV_DEG))
    ET.SubElement(body, 'geom', name='floor', type='plane', size='18 18 .1', rgba='.64 .69 .72 1', friction='1 .01 .001')
    ET.SubElement(body, 'light', pos='0 0 8', dir='0 0 -1', directional='true')
    if task:
        points = np.vstack([task['path'], task['target'][None, :2]])
        cells = np.array([navigation.cell(point) for point in points])
        radius = int(math.ceil(1.15 / navigation.resolution))
        lower = (cells.min(0) - radius).clip(0)
        upper = np.minimum(cells.max(0) + radius + 1, navigation.walkable.shape)
        # NavMesh 边界已经按原采集代理半径内缩。为物理碰撞代理补回一格，
        # 导航仍按原网格加机身净空规划，避免将 NavMesh 内缩重复当成实体墙。
        collision_free = ndimage.binary_dilation(navigation.walkable, iterations=1)
        for index, (first, last, left, right) in enumerate(obstacle_rectangles(collision_free, lower, upper)):
            center = navigation.world_xy((first + last - 1) / 2, (left + right - 1) / 2)
            pos = f'{center[0]} {center[1]} .24'
            size = f'{(right - left) * navigation.resolution / 2} {(last - first) * navigation.resolution / 2} .24'
            ET.SubElement(body, 'geom', name=f'blocked{index}', type='box', pos=pos, size=size,
                          rgba='.39 .45 .53 1', friction='1 .01 .001')
        for point, label, color in [(task['path'][-1], 'goal', '.16 .75 .42 1'),
                                    (task['target'][:2], 'semantic_marker', '.95 .6 .14 1')]:
            ET.SubElement(body, 'geom', name=label, type='cylinder', pos=f'{point[0]} {point[1]} .008',
                          size='.13 .008', contype='0', conaffinity='0', rgba=color)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))


class A1:
    def __init__(self, model, policy, xy, yaw):
        self.model = model
        self.data = mujoco.MjData(model)
        self.policy = torch.jit.load(str(policy), map_location='cpu').eval()
        self.position_indices = np.array([model.joint(name).qposadr[0] for name in JOINTS])
        self.velocity_indices = np.array([model.joint(name).dofadr[0] for name in JOINTS])
        self.trunk = model.body('trunk').id
        self.data.qpos[:7] = [*xy, .325, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.data.qpos[self.position_indices] = NOMINAL
        self.action = np.zeros(12)
        self.history = np.zeros((5, 45), dtype=np.float32)
        self.contacts = 0
        self.contaminated = set()
        self.blocked = {i for i in range(model.ngeom) if model.geom(i).name.startswith('blocked')}
        mujoco.mj_forward(model, self.data)

    @property
    def xy(self):
        return self.data.qpos[:2].copy()

    @property
    def rot(self):
        return self.data.xmat[self.trunk].reshape(3, 3)

    @property
    def yaw(self):
        return math.atan2(self.rot[1, 0], self.rot[0, 0])

    @torch.no_grad()
    def advance(self, command):
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY, self.trunk, velocity, 1)
        observation = np.concatenate((.25 * velocity[:3], -self.rot[2], command * [2., 2., .25],
                                      self.data.qpos[self.position_indices] - NOMINAL,
                                      .05 * self.data.qvel[self.velocity_indices], self.action))
        self.history[:-1] = self.history[1:]
        self.history[-1] = observation
        self.action = self.policy.act_inference(torch.from_numpy(self.history.reshape(1, -1)))[0].numpy()
        joint_target = NOMINAL + .25 * self.action
        for _ in range(round(STEP / self.model.opt.timestep)):
            # 腿部电机在前 12 个槽位，后续槽位可由上层机械臂独立控制。
            self.data.ctrl[:len(JOINTS)] = np.clip(80 * (joint_target - self.data.qpos[self.position_indices])
                                       - self.data.qvel[self.velocity_indices], -33.5, 33.5)
            mujoco.mj_step(self.model, self.data)
            touched = {g for contact in self.data.contact for g in (contact.geom1, contact.geom2) if g in self.blocked}
            if touched:
                self.contacts += 1
                self.contaminated.update(touched)


def follow(robot, index, path, heading):
    position = robot.xy
    while index < len(path) - 1 and np.linalg.norm(path[index] - position) < .18:
        index += 1
    delta = path[index] - position
    distance = np.linalg.norm(delta)
    if index == len(path) - 1 and distance < .34:
        yaw_error = angle(heading - robot.yaw)
        desired = np.zeros(2)
        if distance > .16:
            desired = .9 * np.array([np.cos(robot.yaw) * delta[0] + np.sin(robot.yaw) * delta[1],
                                     -np.sin(robot.yaw) * delta[0] + np.cos(robot.yaw) * delta[1]])
        return index, np.array([*desired, np.clip(1.25 * yaw_error, -.62, .62) if abs(yaw_error) > .21 else 0.])
    yaw_error = angle(math.atan2(delta[1], delta[0]) - robot.yaw)
    forward = min(.37, max(.14, 1.05 * distance)) * max(0., math.cos(yaw_error)) if abs(yaw_error) < .65 else 0.
    return index, np.array([forward, 0., np.clip(1.55 * yaw_error, -.85, .85)])


def topdown(navigation, task, trace, size):
    route = task['path']
    points = np.vstack((route, task['target'][None, :2]))
    cells = np.array([navigation.cell(point) for point in points])
    r0, c0 = (cells.min(0) - 11).clip(0)
    r1, c1 = np.minimum(cells.max(0) + 12, navigation.walkable.shape)
    image = np.zeros((r1 - r0, c1 - c0, 3), np.uint8)
    image[:] = (52, 56, 70)
    image[navigation.walkable[r0:r1, c0:c1]] = (135, 145, 155)
    image[navigation.safe[r0:r1, c0:c1]] = (216, 222, 226)
    height, width = size
    scale = min((width - 32) / image.shape[1], (height - 60) / image.shape[0])
    nw, nh = round(image.shape[1] * scale), round(image.shape[0] * scale)
    x0, y0 = (width - nw) // 2, 42
    canvas = np.full((height, width, 3), (26, 30, 39), dtype=np.uint8)
    canvas[y0:y0 + nh, x0:x0 + nw] = cv2.resize(image, (nw, nh), interpolation=cv2.INTER_NEAREST)

    def pixel(point):
        row, col = navigation.cell(point)
        return round(x0 + (col - c0 + .5) * scale), round(y0 + (row - r0 + .5) * scale)

    cv2.polylines(canvas, [np.array([pixel(p) for p in route], np.int32)], False, (106, 118, 127), 2, cv2.LINE_AA)
    if len(trace) > 1:
        cv2.polylines(canvas, [np.array([pixel(p) for p in trace], np.int32)], False, (40, 173, 241), 3, cv2.LINE_AA)
    for point, color in [(route[0], (175, 147, 230)), (route[-1], (63, 219, 145)),
                         (task['target'][:2], (255, 170, 54))]:
        cv2.circle(canvas, pixel(point), 7, color, -1, cv2.LINE_AA)
    if trace:
        cv2.circle(canvas, pixel(trace[-1]), 4, (255, 255, 255), -1, cv2.LINE_AA)
    cv2.putText(canvas, 'SEMANTIC GOAL + PLANNED ROUTE', (13, 24), cv2.FONT_HERSHEY_SIMPLEX, .45, (240, 245, 250), 1, cv2.LINE_AA)
    cv2.putText(canvas, 'Orange target   Green stop', (13, height - 13), cv2.FONT_HERSHEY_SIMPLEX, .40, (240, 245, 250), 1, cv2.LINE_AA)
    return canvas


def run(args):
    navigation = SceneGrid(args.grid)
    task = plan(navigation, args.semantic_map, args.label)
    route = task['path']
    dx, dy = route[1] - route[0]
    yaw = math.atan2(dy, dx)
    model = build_model(args.a1.resolve(), navigation, task)
    a1 = A1(model, args.policy, route[0], yaw)
    args.output.mkdir(parents=True, exist_ok=True)
    print(f'Target {args.label} rank={task["rank"]} center={task["target"]}; route={route.tolist()}', flush=True)
    renderer = mujoco.Renderer(model, height=448, width=640)
    frame_rate = 20
    movie = cv2.VideoWriter(str(args.output / 'simulation_raw.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), frame_rate, (1032, 448))
    if not movie.isOpened():
        raise RuntimeError('Cannot open MP4 video writer')
    camera = mujoco.MjvCamera()
    camera.azimuth = 115
    camera.elevation = -49
    camera.distance = 3.15
    trace, samples = [], []
    camera_poses, camera_times = [], []
    camera_id = model.camera('forward_rgbd').id
    index, hold, outside = 1, 0, 0
    first_contact = None
    success, fall = False, False
    try:
        for step in range(round(args.seconds / STEP)):
            index, command = follow(a1, index, route, task['heading'])
            if step * STEP < 1.1:
                command[:] = 0
            if hold and np.linalg.norm(a1.xy - route[-1]) <= .24 and abs(angle(task['heading'] - a1.yaw)) <= .24:
                command[:] = 0
            a1.advance(command)
            row, col = navigation.cell(a1.xy)
            outside += not (0 <= row < navigation.walkable.shape[0] and 0 <= col < navigation.walkable.shape[1]
                            and navigation.walkable[row, col])
            if a1.contacts and first_contact is None:
                first_contact = dict(t=float(a1.data.time), xy=a1.xy.tolist())
            distance = float(np.linalg.norm(a1.xy - route[-1]))
            yaw_error = abs(angle(task['heading'] - a1.yaw))
            fall = bool(a1.data.qpos[2] < .16 or a1.rot[2, 2] < .65)
            stable = (distance <= .24 and yaw_error <= .24 and not np.any(command)
                      and np.linalg.norm(a1.data.qvel[:2]) < .12)
            hold = hold + 1 if stable else 0
            success = hold >= round(1.1 / STEP)
            if args.record_camera and (step % 20 == 0 or fall or success):
                pose = np.eye(4)
                pose[:3, :3] = a1.data.cam_xmat[camera_id].reshape(3, 3)
                pose[:3, 3] = a1.data.cam_xpos[camera_id]
                camera_poses.append(pose)
                camera_times.append(a1.data.time)
            trace.append(a1.xy)
            samples.append([a1.data.time, *a1.xy, a1.data.qpos[2], a1.yaw, *command, distance, yaw_error])
            if int(step * STEP * frame_rate) != int((step - 1) * STEP * frame_rate) or fall or success:
                camera.lookat[:] = [*a1.xy, .22]
                renderer.update_scene(a1.data, camera=camera)
                frame = renderer.render().copy()
                map_image = topdown(navigation, task, trace[::4], (448, 392))
                combined = np.hstack((frame, map_image))
                phase = 'ARRIVED' if success else 'FALL' if fall else 'FOLLOWING ROUTE'
                cv2.rectangle(combined, (0, 0), (640, 46), (27, 31, 40), -1)
                cv2.putText(combined, f'A1 / find {args.label.upper()} / {phase}', (12, 20), cv2.FONT_HERSHEY_SIMPLEX,
                            .51, (250, 250, 251), 1, cv2.LINE_AA)
                cv2.putText(combined, f'{a1.data.time:5.1f} s    stop error {distance:.2f} m', (12, 38),
                            cv2.FONT_HERSHEY_SIMPLEX, .44, (215, 224, 236), 1, cv2.LINE_AA)
                movie.write(cv2.cvtColor(combined, cv2.COLOR_RGB2BGR))
                if fall or success:
                    for _ in range(20):
                        movie.write(cv2.cvtColor(combined, cv2.COLOR_RGB2BGR))
            if fall or success:
                break
    finally:
        renderer.close()
        movie.release()
    np.savetxt(args.output / 'trajectory.csv', np.asarray(samples), delimiter=',', fmt='%.5f', comments='',
               header='time,x,y,z,yaw,command_x,command_y,command_yaw,goal_error_m,heading_error_rad')
    if args.record_camera:
        np.savez_compressed(args.output / 'camera_poses.npz', camera_to_sim=camera_poses,
                            timestamp=camera_times, vfov_deg=CAMERA_VFOV_DEG, floor_y=navigation.floor_y)
    cv2.imwrite(str(args.output / 'route.png'), cv2.cvtColor(topdown(navigation, task, trace[::3], (620, 660)), cv2.COLOR_RGB2BGR))
    report = dict(label=args.label, semantic_rank=task['rank'], semantic_candidate=task['candidate'],
                  candidate_xyz_sim=task['target'].tolist(), goal_xy=route[-1].tolist(), start_xy=route[0].tolist(),
                  path=route.tolist(), final_xy=a1.xy.tolist(), final_heading_rad=a1.yaw, goal_heading_rad=task['heading'],
                  goal_error_m=distance, heading_error_rad=yaw_error, center_to_goal_m=task['center_to_goal_m'],
                  sim_seconds=float(a1.data.time), traveled_m=float(np.linalg.norm(np.diff(trace, axis=0), axis=1).sum()),
                  final_speed_mps=float(np.linalg.norm(a1.data.qvel[:2])),
                  arrived=success, fall=fall, obstacle_contact_steps=a1.contacts,
                  first_obstacle_contact=first_contact, out_of_navmesh_steps=outside,
                  obstacle_objects_contacted=len(a1.contaminated),
                  obstacle_names=sorted(model.geom(g).name for g in a1.contaminated),
                  success=success and a1.contacts == 0 and outside == 0)
    (args.output / 'mission.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('grid', 'semantic-map', 'a1', 'policy', 'output'):
        parser.add_argument(f'--{name}', type=Path, required=True)
    parser.add_argument('--label', default='sofa')
    parser.add_argument('--seconds', type=float, default=55.)
    parser.add_argument('--record-camera', action='store_true')
    args = parser.parse_args()
    torch.set_num_threads(2)
    run(args)


if __name__ == '__main__':
    main()
