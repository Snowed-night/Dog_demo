"""从语音下令和空白栅格开始，自主建图、避障、取瓶、返航及放置。"""

import argparse
import json
import math
from pathlib import Path

import mujoco
import numpy as np
import torch
from PIL import Image, ImageDraw

from dog_fetch_demo import Fetch, STEP, angle
from home_showcase import capture, detect_rgbd
from online_fetch_scene import CART_X, DROP, HOME, scene
from online_slam import BEARINGS, RANGE, RAYS, RESOLUTION, OnlineMap, rotation


VOICES = {
    'SCAN': '开始扫描房间，建立地图。',
    'AVOID': '前方有移动障碍，我先停车让行。',
    'CLEAR': '通道畅通，继续前进。',
    'FOUND': '看到水瓶，正在靠近桌前。',
    'GRASP': '正在夹取水瓶。',
    'NAV_TO_HOME': '已拿到水瓶，沿地图里的路线返回。',
    'DONE': '水瓶已放回指定位置。',
}


def voice_events(command, events):
    result = [{'event': 'REQUEST', 'text': command, 'video_time_s': 0.}]
    avoidance = [e['time_s'] for e in events if e['phase'] == 'AVOID']
    start_announced = False
    previous_obstacle = -np.inf
    for event in events:
        phase, time = event['phase'], event['time_s']
        if phase not in VOICES or (phase == 'SCAN' and start_announced):
            continue
        if phase == 'AVOID':
            consecutive = time - previous_obstacle < 5.
            previous_obstacle = time
            if consecutive:
                continue
        if phase == 'CLEAR' and any(0 <= upcoming - time < 3. for upcoming in avoidance):
            continue
        result.append(dict(event=phase, text=VOICES[phase], video_time_s=time))
        start_announced |= phase == 'SCAN'
    return result


class OnlineFetch(Fetch):
    start_xy = HOME
    drop_xy = DROP

    def __init__(self, args):
        super().__init__(args, scene(args.a1, args.output / 'scene_assets'))
        self.slam = OnlineMap(self.start_xy)
        self.cart_id = int(self.model.body('online_cart').mocapid[0])
        self.cart_started = None
        self.cart_estimate = None
        self.obstacle_wait = 0.
        self.obstacles = 0
        self.paused_phase = None
        self.clear_ticks = 0
        self.static_contacts = 0
        self.cart_contacts = 0
        self.static_ranges = np.full(len(BEARINGS), RANGE)
        self.static_group = np.array([0, 1, 0, 0, 0, 0], np.uint8)
        self.dynamic_group = np.array([0, 0, 0, 0, 0, 1], np.uint8)
        self.scans_and_states = []
        self.physics = []
        self.plans = []
        self.pose_errors = []
        self.start_map = None
        self.objects = {'bottle': [], 'cup': []}
        self.current_detection = None
        self.last_scan = -.3
        self.last_vision = -.7
        self.exploring = False
        self.target = None
        self.outbound_distance = None

    def measure(self, group, height, yaw):
        # 模拟水平激光的量测。仿真真值只用于放置传感器光线，返回值不含场景坐标。
        directions = np.c_[RAYS @ rotation(yaw).T, np.zeros(len(RAYS))]
        origin = np.r_[self.robot.xy, height]
        hits = np.empty(len(RAYS), np.int32)
        distance = np.empty(len(RAYS), np.float64)
        mujoco.mj_multiRay(self.model, self.data, origin, directions.ravel(), group, 1, -1, hits, distance, len(RAYS), RANGE)
        return np.where(distance < 0, RANGE, np.minimum(distance, RANGE))

    def range_update(self):
        yaw = self.robot.yaw
        self.static_ranges = np.minimum(self.measure(self.static_group, .27, yaw),
                                        self.measure(self.static_group, .451, yaw))
        self.slam.integrate(self.static_ranges)
        dynamic = self.measure(self.dynamic_group, .30, yaw)
        valid = dynamic < RANGE - .001
        if valid.sum() >= 3:
            surface = np.median(RAYS[valid] * dynamic[valid, None], axis=0)
            center = surface * (1 + .23 / max(.2, np.linalg.norm(surface)))
            self.cart_estimate = self.slam.pose[:2] + rotation(self.slam.pose[2]) @ center
        else:
            self.cart_estimate = None
        self.pose_errors.append([self.data.time, np.linalg.norm(self.robot.xy - self.slam.pose[:2]),
                                 np.linalg.norm(self.robot.xy - self.slam.odom[:2])])
        scan_image = np.where(self.slam.seen, np.where(self.slam.evidence >= 4, 2, 1), 0).astype(np.uint8)
        self.scans_and_states.append((float(self.data.time), self.data.qpos.copy(), self.data.mocap_pos.copy(),
                                      self.slam.pose.copy(), self.slam.odom.copy(), scan_image, self.phase))

    def move_cart(self):
        if self.exploring and self.cart_started is None and self.robot.xy[0] > -3.02:
            self.cart_started = float(self.data.time)
        if self.cart_started is None:
            return
        elapsed = self.data.time - self.cart_started
        if elapsed < 1.15:
            y = -1.45 + elapsed / 1.15 * 1.78
        elif elapsed < 4.5:
            y = .33
        else:
            y = .33 - min(1., (elapsed - 4.5) / 1.3) * 1.78
        self.data.mocap_pos[self.cart_id] = [CART_X, y, 0.]

    def tick(self, velocity=None, target=None):
        self.move_cart()
        super().tick(velocity, target)
        if self.step_index % 2 == 0:
            self.physics.append((float(self.data.time), self.data.qpos.copy(), self.data.mocap_pos.copy()))
        # 模拟增量里程计和航向陀螺。地图和规划只读取估计量，另存真值用于评估。
        planar_speed = rotation(self.robot.yaw).T @ self.data.qvel[:2]
        forward = self.robot.rot[:, 0]
        heading_velocity = np.cross(self.robot.rot @ self.data.qvel[3:6], forward)
        yaw_speed = (forward[0] * heading_velocity[1] - forward[1] * heading_velocity[0]) / np.dot(forward[:2], forward[:2])
        self.slam.predict(STEP * planar_speed * [1.009, .994], STEP * (yaw_speed + .0005))
        for pair in self.robot_contacts():
            self.cart_contacts += 'cart_box' in pair
            if any(name.startswith(('wall_', 'obstacle_')) for name in pair):
                if self.static_contacts == 0:
                    print(f'First static contact: {sorted(pair)} at {self.data.time:.2f} s', flush=True)
                self.static_contacts += 1
        if self.data.time - self.last_scan >= .239:
            self.last_scan = float(self.data.time)
            self.range_update()
        if self.exploring and self.data.time - self.last_vision >= .59:
            self.last_vision = float(self.data.time)
            self.observe()

    def rgbd_in_map(self):
        rgb, depth, center, axes, fovy = capture(self.renderer, self.model, self.data, 'nose_rgbd')
        # 机身位姿的 XY 与航向由 SLAM 提供。相机在机身上的相对位置和俯仰参与反投影。
        optical_to_map = np.eye(3)
        optical_to_map[:2, :2] = rotation(self.slam.pose[2] - self.robot.yaw)
        center[:2] = self.slam.pose[:2] + optical_to_map[:2, :2] @ (center[:2] - self.robot.xy)
        return rgb, depth, center, optical_to_map @ axes, fovy

    def observe(self):
        frame = self.rgbd_in_map()
        for label, views in self.objects.items():
            item = detect_rgbd(*frame, label)
            if item is None:
                continue
            position = self.slam.pose[:2].copy()
            if any(np.linalg.norm(position - old['base']) < .14 for old in views):
                continue
            item = dict(item, base=position, time_s=float(self.data.time))
            views.append(item)
            cluster = [old for old in views if np.linalg.norm(old['position'] - item['position']) < .16]
            if label == 'bottle' and len(cluster) >= 2:
                self.target = np.median([old['position'] for old in cluster], axis=0)
                self.current_detection = dict(label=label, position=self.target.tolist(), bbox=item['bbox'],
                                              time_s=item['time_s'], views=len(cluster), base=position.tolist())
                marked = Image.fromarray(frame[0])
                ImageDraw.Draw(marked).rectangle(item['bbox'], outline='#39e3a4', width=3)
                marked.save(self.args.output / 'water_bottle_first_detection.jpg', quality=94)

    def wait(self, seconds):
        for _ in range(round(seconds / STEP)):
            self.tick()

    def cart_on_path(self, heading):
        if self.cart_estimate is None:
            return False
        forward, lateral = rotation(heading).T @ (self.cart_estimate - self.slam.pose[:2])
        return .03 < forward < 1.12 and abs(lateral) < .65

    def drive(self, goal, heading=None, *, tolerance=.12, speed=.38, timeout=18., precision=False, carrying=False):
        still = 0
        held = 0
        for _ in range(round(timeout / STEP)):
            delta = goal - self.slam.pose[:2]
            distance = float(np.linalg.norm(delta))
            yaw = self.slam.pose[2]
            motion_heading = math.atan2(delta[1], delta[0])
            align_here = heading is not None and (precision or distance < .28)
            desired = heading if align_here else motion_heading
            blocked = distance > tolerance and self.cart_on_path(motion_heading)
            if blocked:
                self.clear_ticks = 0
                if self.paused_phase is None:
                    self.paused_phase = self.phase
                    self.obstacles += 1
                    self.stage('AVOID', scan_obstacle_xy=self.cart_estimate.tolist())
            if self.paused_phase is not None:
                self.clear_ticks += not blocked
                if self.clear_ticks >= 26:
                    self.stage('CLEAR')
                    self.stage(self.paused_phase)
                    self.paused_phase = None
                else:
                    self.obstacle_wait += STEP
                    self.tick()
                    held += 1
                    if held >= round(8. / STEP):
                        return None
                    continue
            if heading is None and distance < tolerance + (.03 if still else 0.):
                return distance, 0.
            error = angle(desired - yaw)
            if distance < tolerance + (.035 if still else 0.) and abs(error) < (.25 if still else .16):
                still += 1
                self.tick()
                if still >= 19:
                    return distance, abs(error)
                continue
            still = 0
            turn = np.clip(1.65 * error, -.55 if carrying else -.83, .55 if carrying else .83)
            command = np.array([0., 0., turn if abs(error) > .12 else 0.])
            if distance >= tolerance and abs(error) < .57:
                travel = (rotation(yaw).T @ delta / distance) if align_here else np.array([max(.40, math.cos(error)), 0.])
                minimum = .28 if precision and carrying and travel[0] < -.6 else .135
                velocity = min(speed, max(minimum, 1.25 * distance))
                command[:2] = velocity * travel
                local = angle(motion_heading - yaw)
                stripe = np.abs(np.arctan2(np.sin(BEARINGS - local), np.cos(BEARINGS - local))) <= .43
                stop_distance = .19 if precision else .30
                if float(self.static_ranges[stripe].min()) < stop_distance:
                    command[:2] = 0.
            self.tick(command)
        return None

    def goto(self, goal, heading=None, *, speed=.36, carrying=False):
        for _ in range(7):
            path = self.slam.route(goal, clearance=.28)
            if path is None:
                self.wait(.30)
                continue
            self.plans.append(dict(time_s=float(self.data.time), phase=self.phase, points=path.tolist()))
            if len(path) == 1:
                return self.drive(goal, heading, tolerance=.072, precision=heading is not None, speed=.19, carrying=carrying)
            for i, waypoint in enumerate(path[1:], 1):
                last = i == len(path) - 1
                result = self.drive(waypoint, heading if last else None, tolerance=.074 if last else .105,
                                    speed=speed, carrying=carrying, timeout=10.)
                if result is None:
                    break
                if last:
                    return result
        raise RuntimeError(f'Observed free-space route blocked before {goal.tolist()} at {self.slam.pose.tolist()}')

    def explore(self):
        for attempt in range(45):
            if self.target is not None:
                return
            path = self.slam.route(direction=.52)
            if path is None or len(path) < 2:
                self.drive(self.slam.pose[:2].copy(), angle(self.slam.pose[2] + 1.15),
                           precision=True, tolerance=.25, timeout=5.)
                continue
            self.plans.append(dict(time_s=float(self.data.time), phase=self.phase, points=path.tolist()))
            start = self.slam.pose[:2].copy()
            for waypoint in path[1:]:
                result = self.drive(waypoint, speed=.42, timeout=10.5)
                if result is None or self.target is not None or np.linalg.norm(start - self.slam.pose[:2]) > 1.04:
                    break
            if attempt % 3 == 2 and self.target is None:
                self.drive(self.slam.pose[:2].copy(), angle(self.slam.pose[2] + .42),
                           precision=True, tolerance=.24, timeout=4.5)
            print(f'frontier {attempt + 1}: pose={self.slam.pose.round(2).tolist()}, seen={self.slam.seen.sum()}', flush=True)
        raise RuntimeError('Frontier exploration ended without two consistent RGB-D views of the bottle')

    def approach(self):
        direction = self.target[:2] - self.slam.pose[:2]
        facing = math.atan2(direction[1], direction[0])
        for heading in sorted((0., math.pi / 2, -math.pi / 2, math.pi), key=lambda h: abs(angle(h - facing))):
            forward = rotation(heading)[:, 0]
            staging = self.target[:2] - .68 * forward
            dock = self.target[:2] - .315 * forward
            if self.slam.route(staging, clearance=.28) is not None:
                break
        else:
            raise RuntimeError('Bottle detected but no free standoff point by the table was observed')
        self.stage('NAV_TO_TABLE', dock_xy=dock.tolist(), heading=heading)
        self.goto(staging, heading)
        candidate = detect_rgbd(*self.rgbd_in_map(), 'bottle')
        if candidate and np.linalg.norm(candidate['position'] - self.target) < .15:
            dock = candidate['position'][:2] - .315 * forward
        if self.drive(dock, heading, tolerance=.051, speed=.215, precision=True, timeout=12.) is None:
            raise RuntimeError('RGB-D docking did not converge')
        self.dock_yaw = heading

    def return_with_bottle(self):
        forward = rotation(self.dock_yaw)[:, 0]
        reverse = self.slam.pose[:2] - .51 * forward
        if self.drive(reverse, self.dock_yaw, tolerance=.106, speed=.37, precision=True, carrying=True, timeout=30.) is None:
            raise RuntimeError('Retreat from the pickup table did not converge')
        self.outbound_distance = self.path_length()
        self.stage('NAV_TO_HOME')
        self.wait(1.3)
        self.goto(self.start_xy + [.52, 0.], np.pi, speed=.32, carrying=True)
        alignment = self.drive(self.start_xy, np.pi, tolerance=.052, speed=.21, precision=True, carrying=True)
        if alignment is None:
            raise RuntimeError('Return docking at the placement station did not converge')
        return alignment

    def path_length(self):
        points = np.asarray(self.trace)[:, 1:3]
        return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())

    def run(self):
        self.stage('COMMAND', voice=self.args.command)
        self.start_map = np.zeros_like(self.slam.evidence)
        self.scans_and_states.append((0., self.data.qpos.copy(), self.data.mocap_pos.copy(),
                                      self.slam.pose.copy(), self.slam.odom.copy(), self.start_map, self.phase))
        # 录像与现场任务都从未知栅格开始。语音下令阶段不提前采图。
        self.last_scan, self.last_vision = 2.5, 2.5
        self.wait(2.6)
        self.stage('SCAN')
        self.exploring = True
        self.wait(1.5)
        self.explore()
        self.exploring = False
        self.stage('FOUND', detection=self.current_detection)
        self.wait(.75)
        self.approach()
        self.stage('SEARCH_OBJECT')
        captures = []
        for _ in range(5):
            sample = self.detect_cap()
            if sample is not None:
                captures.append(sample[0])
            self.wait(.12)
        if len(captures) < 3:
            raise RuntimeError('The near-field RGB-D camera did not verify the water bottle')
        measured = np.median(captures, axis=0)
        self.stage('ALIGN_OBJECT', detected_frames=len(captures), motion_pose=self.slam.pose.tolist())
        self.pick_carry_place(measured)
        if self.static_contacts or self.cart_contacts:
            raise RuntimeError(f'Environment contacts: {self.static_contacts} static, {self.cart_contacts} cart')
        self.wait(2.2)

    def finish(self, failure):
        time, qpos, mocap, pose, odom, grid, phase = zip(*self.scans_and_states)
        physical_time, physical_qpos, physical_mocap = zip(*self.physics)
        np.savez_compressed(self.args.output / 'online_replay.npz', time=time, qpos=qpos, mocap=mocap, pose=pose, odom=odom,
                            grid=grid, phase=phase, origin=self.slam.origin, resolution=RESOLUTION,
                            physics_time=physical_time, physics_qpos=physical_qpos, physics_mocap=physical_mocap)
        points, colors, labels = [], [], []
        for label, views in self.objects.items():
            for view in views:
                points.extend(view['points'])
                colors.extend(view['colors'])
                labels.extend([label] * len(view['points']))
        if points:
            points = np.asarray(points, np.float32)
            _, indices = np.unique(np.floor(points / .012).astype(int), axis=0, return_index=True)
            np.savez_compressed(self.args.output / 'online_semantic_gaussians.npz', means=points[indices],
                                scale=np.full((len(indices), 3), .012, np.float32),
                                opacity=np.full(len(indices), .65, np.float32), rgb=np.asarray(colors)[indices],
                                label=np.asarray(labels)[indices])
        super().finish(failure)
        path = self.args.output / 'fetch_mission.json'
        report = json.loads(path.read_text(encoding='utf-8'))
        errors = np.asarray(self.pose_errors)
        report.update(voice_input=self.args.voice, initial_known_cells=0, mapped_cells=int(self.slam.seen.sum()),
                      scans=self.slam.scans, scan_matches_with_correction=self.slam.matches,
                      position_rmse_m=np.sqrt(np.mean(errors[:, 1] ** 2)) if len(errors) else None,
                      odometry_rmse_m=np.sqrt(np.mean(errors[:, 2] ** 2)) if len(errors) else None,
                      outbound_m=self.outbound_distance, dynamic_stops=self.obstacles,
                      dynamic_stop_s=round(self.obstacle_wait, 2), static_contact_records=self.static_contacts,
                      dynamic_contact_records=self.cart_contacts, bottle_detection=self.current_detection,
                      object_observations={label: len(views) for label, views in self.objects.items()}, plans=self.plans)
        path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
        voice = voice_events(self.args.command, self.events)
        (self.args.output / 'voice_events.json').write_text(json.dumps(voice, ensure_ascii=False, indent=2), encoding='utf-8')
        print(json.dumps({key: value for key, value in report.items() if key not in ('events', 'plans')},
                         ensure_ascii=False, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('a1', 'policy', 'output'):
        parser.add_argument(f'--{name}', type=Path, required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--command-file', type=Path, help='由 recognize_fetch_voice.ps1 生成的转写 JSON')
    source.add_argument('--command', help='使用文本进行调试')
    args = parser.parse_args()
    args.voice = json.loads(args.command_file.read_text(encoding='utf-8-sig')) if args.command_file else {
        'text': args.command, 'source': 'text'}
    args.command = args.voice['text']
    if not any(word in args.command for word in ('水瓶', '瓶水', '瓶装水')) or '水杯' in args.command:
        parser.error('本轮物理抓取支持水瓶。水杯会参与视觉识别和建图。')
    args.output.mkdir(parents=True, exist_ok=True)
    args.video = False
    torch.set_num_threads(2)
    trial = OnlineFetch(args)
    failure = None
    try:
        trial.run()
    except Exception as exc:
        failure = str(exc)
        print(f'FAILED {trial.phase}: {failure}', flush=True)
    finally:
        trial.finish(failure)
    return int(failure is not None)


if __name__ == '__main__':
    raise SystemExit(main())
