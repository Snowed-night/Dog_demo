"""Dog_demo 全流程的 MuJoCo 取瓶实验，包含物理夹持、返航和放置核验。"""

import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import mujoco
import numpy as np
import torch

from sim_navigation import A1, JOINTS, STEP, angle


START = np.array([-1.72, .0])
TABLE_DOCK = np.array([.012, .0])
PICK_XY = np.array([.323, .012])
DROP_XY = np.array([-2.069, .0])
TOP = .466
CAP_HEIGHT = .144
CAP_RADIUS = .022
UPPER_LINK, LOWER_LINK, TOOL = .175, .155, .128
ARM_JOINTS = ('arm_yaw', 'arm_shoulder', 'arm_elbow', 'arm_wrist')
FINGERS = ('finger_l', 'finger_r')
# 抬高并侧折夹爪，退出相机视野，同时让首次接近位于桌面上方。
ARM_PARK = np.array([.85, -2.084, 1.627, .457])


def coords(values):
    return ' '.join(f'{v:.6f}' for v in values)


def geom(body, name, shape, color, **attributes):
    return ET.SubElement(body, 'geom', name=name, type=shape, rgba=color, **attributes)


def table(world, prefix, center, size, top, color):
    x, y = center
    sx, sy = size
    geom(world, f'{prefix}_surface', 'box', color, pos=coords([x, y, top - .017]),
         size=coords([sx, sy, .017]), friction='1.15 .018 .003')
    for i, (dx, dy) in enumerate([(sx - .046, sy - .045), (sx - .046, -sy + .045),
                                  (-sx + .046, sy - .045), (-sx + .046, -sy + .045)]):
        geom(world, f'{prefix}_leg{i}', 'box', '.19 .22 .26 1', pos=coords([x + dx, y + dy, (top - .034) / 2]),
             size=coords([.022, .022, (top - .034) / 2]))


def build_model(asset, customize=None):
    root = ET.parse(asset).getroot()
    compiler = root.find('compiler')
    for key in ('meshdir', 'texturedir'):
        compiler.set(key, str(asset.parent / 'assets'))
    root.find('option').attrib.update(timestep='.002', integrator='implicitfast', cone='elliptic', iterations='80')
    visual = root.find('visual')
    if visual is None:
        visual = ET.SubElement(root, 'visual')
    framebuffer = visual.find('global')
    if framebuffer is None:
        framebuffer = ET.SubElement(visual, 'global')
    framebuffer.attrib.update(offwidth='768', offheight='432')
    root.remove(root.find('actuator'))
    keyframe = root.find('keyframe')
    if keyframe is not None:
        root.remove(keyframe)
    motors = ET.SubElement(root, 'actuator')
    for joint in JOINTS:
        ET.SubElement(motors, 'motor', joint=joint, ctrlrange='-33.5 33.5')
    assets = root.find('asset')
    ET.SubElement(assets, 'texture', name='room_grid', type='2d', builtin='checker',
                  width='256', height='256', rgb1='.50 .55 .61', rgb2='.60 .65 .69')
    ET.SubElement(assets, 'material', name='room_floor', texture='room_grid', texrepeat='6 4', reflectance='.03')
    world = root.find('worldbody')
    geom(world, 'ground', 'plane', '.68 .72 .77 1', size='4 3 .1', material='room_floor', friction='1 .01 .001')
    geom(world, 'back_wall', 'box', '.78 .83 .84 1', pos='-.40 1.25 .45', size='2.5 .045 .45')
    geom(world, 'end_wall', 'box', '.77 .83 .83 1', pos='1.10 .25 .45', size='.045 1.02 .45')
    ET.SubElement(world, 'light', pos='-1.2 -1.8 4.5', dir='.12 .28 -1', directional='true', diffuse='.83 .83 .83')
    table(world, 'pickup', [.516, 0], [.279, .40], TOP, '.55 .35 .21 1')
    table(world, 'drop', [-2.236, 0], [.298, .35], TOP, '.27 .39 .34 1')
    geom(world, 'drop_mark', 'box', '.28 .83 .48 .75', pos=coords([*DROP_XY, TOP + .001]), size='.11 .11 .001',
         contype='0', conaffinity='0')

    # 场景中为无约束自由瓶体。质量、地面和手指接触由 MuJoCo 求解。
    bottle = ET.SubElement(world, 'body', name='bottle', pos=coords([*PICK_XY, TOP + .001]))
    ET.SubElement(bottle, 'freejoint', name='bottle_free')
    geom(bottle, 'bottle_body', 'cylinder', '.91 .86 .63 1', pos='0 0 .059', size='.032 .059', mass='.048',
         friction='1.2 .015 .004', condim='4')
    geom(bottle, 'bottle_shoulder', 'cylinder', '.89 .82 .50 1', pos='0 0 .119', size='.026 .010', mass='.006')
    geom(bottle, 'bottle_cap', 'cylinder', '.03 .54 .94 1', pos=coords([0, 0, CAP_HEIGHT]),
         size=coords([CAP_RADIUS, .017]), mass='.008', friction='2.1 .045 .012', condim='6')

    trunk = world.find("body[@name='trunk']")
    ET.SubElement(trunk, 'camera', name='nose_rgbd', pos='.15 0 .24', xyaxes='0 -1 0 -.13917 0 .990268', fovy='65')
    arm = ET.SubElement(trunk, 'body', name='arm_mount', pos='.040 0 .067')
    ET.SubElement(arm, 'joint', name='arm_yaw', axis='0 0 1', range='-1.9 1.9', damping='.2', armature='.002')
    geom(arm, 'arm_pedestal', 'cylinder', '.67 .73 .79 1', size='.036 .014', mass='.15', contype='0', conaffinity='0')
    shoulder = ET.SubElement(arm, 'body', name='arm_upper')
    elbow = ET.SubElement(shoulder, 'body', name='arm_forearm', pos=coords([UPPER_LINK, 0, 0]))
    wrist = ET.SubElement(elbow, 'body', name='arm_tool', pos=coords([LOWER_LINK, 0, 0]))
    for link, name, length, mass in [(shoulder, 'arm_shoulder', UPPER_LINK, .16),
                                      (elbow, 'arm_elbow', LOWER_LINK, .13), (wrist, 'arm_wrist', .076, .11)]:
        ET.SubElement(link, 'joint', name=name, axis='0 1 0', range='-2.75 2.75', damping='.18', armature='.001')
        geom(link, name + '_link', 'capsule', '.75 .81 .85 1', fromto=coords([0, 0, 0, length, 0, 0]),
             size='.019', mass=str(mass), contype='0', conaffinity='0')
    geom(wrist, 'palm', 'box', '.25 .31 .40 1', pos='.073 0 0', size='.022 .044 .014', mass='.046',
         contype='0', conaffinity='0')
    ET.SubElement(wrist, 'site', name='grasp_center', pos=coords([TOOL, 0, 0]), size='.003', rgba='.1 1 .3 0')
    for name, side in zip(FINGERS, (1, -1)):
        digit = ET.SubElement(wrist, 'body', name=name + '_link', pos=coords([.078, side * .047, 0]))
        ET.SubElement(digit, 'joint', name=name, type='slide', axis=coords([0, -side, 0]),
                      range='0 .038', damping='1.8', armature='.001')
        geom(digit, name + '_pad', 'box', '.21 .26 .34 1', pos=coords([TOOL - .078, 0, 0]),
             size='.030 .010 .017', mass='.024', friction='2.3 .05 .015', condim='6')
    for name, kp in zip(ARM_JOINTS, (38, 48, 42, 33)):
        ET.SubElement(motors, 'position', joint=name, kp=str(kp), kv='2.8', forcerange='-9 9')
    for name in FINGERS:
        ET.SubElement(motors, 'position', joint=name, kp='330', kv='4', forcerange='-5.5 5.5', ctrlrange='0 .038')
    if customize is not None:
        customize(root)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))


class Fetch:
    target_body_name = 'bottle'
    target_geom_prefix = 'bottle_'
    start_xy = START
    drop_xy = DROP_XY

    def __init__(self, args, model=None):
        self.args = args
        self.model = build_model(args.a1.resolve()) if model is None else model
        self.robot = A1(self.model, args.policy, self.start_xy, 0.)
        self.data = self.robot.data
        root = self.model.body('trunk').id
        robot_bodies = np.zeros(self.model.nbody, dtype=bool)
        for body_id in range(1, self.model.nbody):
            robot_bodies[body_id] = body_id == root or robot_bodies[self.model.body_parentid[body_id]]
        self.robot_geoms = robot_bodies[self.model.geom_bodyid]
        self.arm_slots = np.array([self.model.joint(name).qposadr[0] for name in ARM_JOINTS])
        self.data.qpos[self.arm_slots] = ARM_PARK
        self.data.ctrl[12:16] = ARM_PARK
        self.arm_target = ARM_PARK.copy()
        self.finger_target = 0.
        mujoco.mj_forward(self.model, self.data)
        self.renderer = mujoco.Renderer(self.model, height=432, width=768)
        self.video = None
        if args.video:
            self.video = cv2.VideoWriter(str(args.output / 'fetch_raw.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 20, (1152, 492))
            if not self.video.isOpened():
                raise ValueError('Could not open trial video')
        self.phase = 'INIT'
        self.events = []
        self.trace = []
        self.pinch_ticks = 0
        self.carry_pinch_ticks = 0
        self.environment_contacts = 0
        self.step_index = 0
        self.camera = self.model.camera('nose_rgbd').id
        self.free_view = mujoco.MjvCamera()
        self.free_view.azimuth, self.free_view.elevation, self.free_view.distance = -86, -36, 2.6

    @property
    def bottle(self):
        return self.data.body(self.target_body_name).xpos.copy()

    def stage(self, phase, **data):
        self.phase = phase
        event = dict(phase=phase, time_s=round(float(self.data.time), 3), robot_xy=self.robot.xy.tolist(),
                     bottle_xyz=self.bottle.tolist(), **data)
        self.events.append(event)
        print(json.dumps(event, ensure_ascii=False), flush=True)

    def contacts(self):
        return [{self.model.geom(c.geom1).name, self.model.geom(c.geom2).name} for c in self.data.contact]

    def robot_contacts(self):
        # 区分机器人碰撞和场景中其他物体与台面的正常接触。
        return [{self.model.geom(c.geom1).name, self.model.geom(c.geom2).name} for c in self.data.contact
                if self.robot_geoms[c.geom1] or self.robot_geoms[c.geom2]]

    def tick(self, velocity=None, target=None):
        if target is not None:
            self.ik(target)
        self.data.ctrl[12:16] = self.arm_target
        self.data.ctrl[16:18] = self.finger_target
        self.robot.advance(np.zeros(3) if velocity is None else velocity)
        touching = self.contacts()
        pinch = all(any(name + '_pad' in pair and any(item.startswith(self.target_geom_prefix) for item in pair)
                        for pair in touching) for name in FINGERS)
        self.pinch_ticks += pinch
        if self.phase in ('LIFT', 'RETREAT', 'NAV_TO_HOME', 'PLACE'):
            self.carry_pinch_ticks += pinch
        boundaries = ('pickup_', 'drop_', 'back_wall', 'end_wall')
        self.environment_contacts += any(
            any(name.startswith(boundaries) for name in pair)
            and not any(name.startswith(self.target_geom_prefix) for name in pair) for pair in self.robot_contacts()
        )
        if self.robot.rot[2, 2] < .65 or self.data.qpos[2] < .15:
            raise RuntimeError('A1 lost balance')
        self.trace.append([self.data.time, *self.robot.xy, self.robot.yaw, *self.bottle,
                           *self.data.site('grasp_center').xpos, float(pinch), float(self.finger_target)])
        if self.video and int(self.step_index * .4) != int((self.step_index - 1) * .4):
            self.frame()
        self.step_index += 1

    def frame(self):
        xy = self.robot.xy
        self.free_view.lookat[:] = [xy[0] + .09, xy[1], .34]
        if self.phase in ('ALIGN_OBJECT', 'PRE_GRASP', 'GRASP', 'LIFT', 'PLACE', 'VERIFY', 'DONE'):
            self.free_view.distance = 1.72
        else:
            self.free_view.distance = 2.65
        self.renderer.update_scene(self.data, camera=self.free_view)
        third_person = self.renderer.render().copy()
        self.renderer.update_scene(self.data, camera='nose_rgbd')
        camera_rgb = self.renderer.render().copy()
        canvas = np.full((492, 1152, 3), (25, 32, 44), np.uint8)
        canvas[49:481, :768] = third_person
        canvas[49:265, 768:] = cv2.resize(camera_rgb, (384, 216), interpolation=cv2.INTER_AREA)
        for text, origin, size in [(f'DOG DEMO   /   {self.phase}', (15, 32), .76),
                                    ('BODY-MOUNTED RGB CAMERA', (785, 32), .51),
                                    (f'Simulation time  {self.data.time:5.1f} s', (790, 304), .55),
                                    (f'Bottle height    {self.bottle[2]:5.2f} m', (790, 337), .55),
                                    (f'Gripper          {"closing / hold" if self.finger_target else "open"}', (790, 370), .53)]:
            cv2.putText(canvas, text, origin, cv2.FONT_HERSHEY_SIMPLEX, size, (239, 246, 252), 1, cv2.LINE_AA)
        self.video.write(cv2.cvtColor(canvas, cv2.COLOR_RGB2BGR))

    def go(self, goal, heading, timeout=18., position_tolerance=.075, keep_heading=False,
           speed_limit=.38, yaw_limit=.88):
        stable = 0
        for _ in range(round(timeout / STEP)):
            delta = goal - self.robot.xy
            distance = np.linalg.norm(delta)
            close = keep_heading or distance < .34
            desired_heading = heading if close else math.atan2(delta[1], delta[0])
            yaw_error = angle(desired_heading - self.robot.yaw)
            # 已进入停靠容差后使用较宽的保持界，避免小幅站姿抖动反复唤醒步态。
            if distance < position_tolerance + (.035 if stable else 0.) and abs(yaw_error) < (.26 if stable else .20):
                stable += 1
                self.tick()
                if stable >= 30:
                    return float(distance), float(abs(yaw_error))
                continue
            stable = 0
            speed = min(speed_limit, max(.14, 1.25 * distance))
            local = self.robot.rot[:, :2].T @ np.r_[delta / max(distance, 1e-6), 0.]
            command = np.array([0., 0., np.clip(1.55 * yaw_error, -yaw_limit, yaw_limit) if abs(yaw_error) > .13 else 0.])
            if close and distance >= position_tolerance and abs(yaw_error) < .55:
                command[:2] = speed * local
            elif not close and abs(yaw_error) < .72:
                command[0] = speed * max(.32, math.cos(yaw_error))
            self.tick(command)
        raise RuntimeError(f'{self.phase} timed out: distance={distance:.3f} m, yaw={yaw_error:.3f} rad')

    def detect_cap(self):
        # 从机身相机的实际像素和度量深度估计瓶盖中心，不读被抓物体的仿真位姿。
        self.renderer.update_scene(self.data, camera='nose_rgbd')
        rgb = self.renderer.render().copy()
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        mask = cv2.inRange(hsv, np.array([82, 108, 52]), np.array([117, 255, 255]))
        count, parts, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if count < 2:
            return None
        best = 1 + stats[1:, cv2.CC_STAT_AREA].argmax()
        if stats[best, cv2.CC_STAT_AREA] < 25:
            return None
        self.renderer.enable_depth_rendering()
        try:
            depth = self.renderer.render().copy()
        finally:
            self.renderer.disable_depth_rendering()
        v, u = np.nonzero((parts == best) & (depth > .04) & (depth < 1.5))
        if len(v) < 25:
            return None
        h, w = depth.shape
        focal = h / (2 * math.tan(math.radians(65 / 2)))
        z = depth[v, u]
        optical = np.c_[(u - (w - 1) / 2) * z / focal, -(v - (h - 1) / 2) * z / focal, -z]
        origin = self.data.cam_xpos[self.camera].copy()
        point = np.median(optical @ self.data.cam_xmat[self.camera].reshape(3, 3).T + origin, axis=0)
        direction = point[:2] - origin[:2]
        point[:2] += .017 * direction / max(np.linalg.norm(direction), 1e-6)
        cv2.rectangle(rgb, (int(u.min()), int(v.min())), (int(u.max()), int(v.max())), (38, 228, 130), 2)
        cv2.imwrite(str(self.args.output / 'bottle_detection.png'), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        return point, int(len(v))

    def ik(self, target):
        # 逆解将世界目标映射至转台坐标，保持夹爪前向近水平。
        mount = self.data.body('arm_mount').xpos
        x, y, z = (target - mount) @ self.robot.rot
        aim = math.atan2(y, x)
        reach = math.hypot(x, y) - TOOL
        elbow = -math.acos(float(np.clip((reach * reach + z * z - UPPER_LINK**2 - LOWER_LINK**2)
                                        / (2 * UPPER_LINK * LOWER_LINK), -.999, .999)))
        shoulder = math.atan2(z, reach) - math.atan2(LOWER_LINK * math.sin(elbow), UPPER_LINK + LOWER_LINK * math.cos(elbow))
        self.arm_target = np.clip([aim, -shoulder, -elbow, shoulder + elbow], [-1.9, -2.75, -2.75, -2.75],
                                  [1.9, 2.75, 2.75, 2.75])

    def move_arm(self, target, seconds, settle=.30):
        start = self.data.site('grasp_center').xpos.copy()
        ticks = max(1, round(seconds / STEP))
        for i in range(ticks):
            t = (i + 1) / ticks
            self.tick(target=start + (target - start) * (t * t * (3 - 2 * t)))
        for _ in range(round(settle / STEP)):
            self.tick(target=target)
        return float(np.linalg.norm(self.data.site('grasp_center').xpos - target))

    def run(self):
        self.stage('INIT')
        for _ in range(60):
            self.tick()
        self.stage('NAV_TO_TABLE')
        dock_error, dock_yaw = self.go(TABLE_DOCK, 0.)
        self.stage('SEARCH_OBJECT', dock_error_m=dock_error, dock_yaw_rad=dock_yaw)
        samples = []
        for _ in range(5):
            measurement = self.detect_cap()
            if measurement:
                samples.append(measurement)
            for _ in range(6):
                self.tick()
        if len(samples) < 3:
            raise RuntimeError('RGB-D camera did not detect the bottle cap in three frames')
        target = np.median([m[0] for m in samples], axis=0)
        initial_cap = self.data.geom('bottle_cap').xpos.copy()
        self.stage('ALIGN_OBJECT', rgbd_target_xyz=target.tolist(), detected_frames=len(samples),
                   mean_mask_pixels=float(np.mean([m[1] for m in samples])),
                   vision_error_for_audit_m=float(np.linalg.norm(target - initial_cap)))
        self.pick_carry_place(target)

    def pick_carry_place(self, target):
        forward = target[:2] - self.robot.xy
        forward /= np.linalg.norm(forward)
        pre = target - np.r_[.065 * forward, 0.]
        self.stage('PRE_GRASP')
        self.move_arm(pre, 1.0, .25)
        error = self.move_arm(target, .62, .30)
        self.stage('GRASP', gripper_alignment_error_m=error)
        before_pinch = self.pinch_ticks
        self.finger_target = .032
        for _ in range(46):
            self.tick(target=target)
        if self.pinch_ticks - before_pinch < 10:
            raise RuntimeError(f'Did not confirm two-sided cap contact ({self.pinch_ticks - before_pinch} ticks)')

        self.stage('LIFT', confirmed_grasp_ticks=self.pinch_ticks - before_pinch)
        # 同时向回收拢，保证夹持物离桌且不挡住转身空间。
        carry = target + np.r_[-.100 * forward, .100]
        lift_error = self.move_arm(carry, 1.05, .55)
        lift_height = float(self.bottle[2] - TOP)
        if lift_height < .065:
            raise RuntimeError(f'Bottle did not lift clear of table ({lift_height:.3f} m)')
        transport_start = len(self.trace) - 1
        self.stage('RETREAT', lift_height_m=lift_height, carry_pose_error_m=lift_error)
        home_error, home_yaw = self.return_with_bottle()
        min_transport_height = min(row[6] for row in self.trace[transport_start:])
        if min_transport_height < TOP + .025 or np.linalg.norm(self.data.geom('bottle_cap').xpos - self.data.site('grasp_center').xpos) > .07:
            raise RuntimeError('Bottle was lost during return travel')
        self.stage('PLACE', home_dock_error_m=home_error, home_dock_yaw_rad=home_yaw,
                   minimum_transport_height_m=float(min_transport_height))
        place = np.r_[self.drop_xy, TOP + CAP_HEIGHT + .010]
        self.move_arm(place + np.array([0, 0, .040]), .9)
        place_error = self.move_arm(place, .60, .18)
        self.finger_target = 0.
        for _ in range(30):
            self.tick(target=place)
        self.move_arm(place + np.array([.075, 0, .070]), .65)
        self.stage('VERIFY', place_end_effector_error_m=place_error)
        for _ in range(20):
            self.tick()
        settle_positions, supported = [], []
        for _ in range(50):
            self.tick()
            settle_positions.append(self.bottle)
            supported.append({'drop_surface', 'bottle_body'} in self.contacts())
        drop_error = float(np.linalg.norm(self.bottle[:2] - self.drop_xy))
        upright = float(self.data.body('bottle').xmat.reshape(3, 3)[2, 2])
        # 接触会产生瞬态速度脉冲。以整秒内的位移范围、支承比例和瓶体姿态检验静止放置。
        drift = float(np.linalg.norm(np.ptp(settle_positions, axis=0)))
        support_fraction = float(np.mean(supported))
        if drop_error > .105 or upright < .92 or drift > .003 or support_fraction < .90 or not supported[-1]:
            raise RuntimeError(f'Bottle placement failed: error={drop_error:.3f}, upright={upright:.3f}, drift={drift:.4f}, support={support_fraction:.1%}')
        if self.environment_contacts:
            raise RuntimeError(f'{self.environment_contacts} robot contacts with tables or walls')
        self.stage('DONE', drop_error_m=drop_error, upright_cosine=upright, settle_motion_bound_m=drift,
                   pad_support_fraction=support_fraction)
        if self.video:
            for _ in range(22):
                self.frame()

    def return_with_bottle(self):
        self.go(np.array([-.58, .0]), 0., 12., .095, keep_heading=True)
        self.stage('TURN_HOME')
        self.go(self.robot.xy, np.pi, 14., .34, keep_heading=True, speed_limit=.20, yaw_limit=.48)
        self.stage('NAV_TO_HOME')
        return self.go(self.start_xy, np.pi, 18., .082, speed_limit=.30, yaw_limit=.55)

    def finish(self, failure):
        if self.video:
            self.video.release()
        self.renderer.close()
        np.savetxt(self.args.output / 'fetch_trace.csv', self.trace, delimiter=',', fmt='%.5f', comments='',
                   header='time,robot_x,robot_y,robot_yaw,bottle_x,bottle_y,bottle_z,tool_x,tool_y,tool_z,two_pad_contact,finger_target')
        positions = np.asarray(self.trace)[:, 1:3] if self.trace else np.empty((0, 2))
        report = dict(success=self.phase == 'DONE' and failure is None,
                      failure=failure, phase=self.phase, sim_seconds=float(self.data.time), events=self.events,
                      physical_pinch_ticks=self.pinch_ticks, carry_pinch_ticks=self.carry_pinch_ticks,
                      robot_environment_contact_ticks=self.environment_contacts, bottle_final_xyz=self.bottle.tolist(),
                      traveled_m=float(np.linalg.norm(np.diff(positions, axis=0), axis=1).sum()),
                      equality_constraints=int(self.model.neq),
                      pickup_position_xyz=[*PICK_XY, TOP], placement_center_xy=self.drop_xy.tolist(),
                      camera_detector='HSV cap + metric depth', grasp='two actuated jaw pads, unbound rigid-body bottle')
        (self.args.output / 'fetch_mission.json').write_text(json.dumps(report, indent=2), encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('a1', 'policy', 'output'):
        parser.add_argument(f'--{name}', type=Path, required=True)
    parser.add_argument('--video', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(2)
    trial = Fetch(args)
    failure = None
    try:
        trial.run()
    except Exception as error:
        failure = str(error)
        print(f'FAILED {trial.phase}: {error}', flush=True)
    finally:
        trial.finish(failure)
    return int(failure is not None)


if __name__ == '__main__':
    raise SystemExit(main())
