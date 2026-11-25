"""执行开门并取香蕉的中文指令，保存从接触到交付的物理轨迹。"""

import argparse
import json
import math
from pathlib import Path

import numpy as np
import torch

from banana_door_scene import BANANA_RADIUS, BANANA_XY, DOOR_OPEN, ROOMS, banana_model
from dog_fetch_demo import ARM_PARK, DROP_XY, START, TOP
from home_showcase import Showcase, build_inventory, capture, detect_rgbd
from home_showcase_scene import DOOR_X, FLOOR_BOUNDS


COMMAND = '打开客厅门，拿香蕉回来。'
BUTTON_SPEC = {'button': dict(colors=[(136, 169)], reference=.007)}


class BananaDelivery(Showcase):
    target_body_name = 'banana_object'
    target_geom_prefix = 'banana_grip_'

    def __init__(self, args):
        model = banana_model(args.a1, args.output / 'scene_assets')
        super().__init__(args, model)
        self.motor = self.model.actuator('living_door_motor').id
        self.hinge_slot = int(self.model.joint('living_door_hinge').qposadr[0])
        self.button_slot = int(self.model.joint('button_slide').qposadr[0])
        self.door_goal = 0.
        self.door_contacts = 0
        self.first_door_contact = None
        self.press_record = None

    @property
    def door_angle(self):
        return float(self.data.qpos[self.hinge_slot])

    @property
    def button_depth(self):
        return float(self.data.qpos[self.button_slot])

    def tick(self, velocity=None, target=None):
        self.data.ctrl[self.motor] = self.door_goal
        super().tick(velocity, target)
        door_pairs = [pair for pair in self.contacts() if 'door_leaf' in pair]
        if door_pairs:
            self.door_contacts += 1
            if self.first_door_contact is None:
                self.first_door_contact = dict(phase=self.phase, time_s=float(self.data.time), pairs=[sorted(p) for p in door_pairs])

    def stage(self, phase, **data):
        self.phase = phase
        event = dict(phase=phase, time_s=round(float(self.data.time), 3), robot_xy=self.robot.xy.tolist(),
                     object_xyz=self.bottle.tolist(), door_angle_deg=math.degrees(self.door_angle), **data)
        self.events.append(event)
        print(json.dumps(event, ensure_ascii=False), flush=True)

    def map_button(self):
        measurements = []
        for index in range(3):
            rgbd = capture(self.renderer, self.model, self.data, f'survey_switch_{index}')
            detected = detect_rgbd(*rgbd, 'button', room='living', specs=BUTTON_SPEC)
            if detected:
                measurements.append(detected['position'])
        if len(measurements) < 2:
            raise RuntimeError('The survey could not locate the physical door button')
        return np.median(measurements, axis=0), len(measurements)

    def park_arm(self):
        start = self.data.qpos[self.arm_slots].copy()
        for index in range(55):
            u = (index + 1) / 55
            self.arm_target = start + (ARM_PARK - start) * u * u * (3 - 2 * u)
            self.tick()
        self.finger_target = 0.

    def open_door(self, button):
        dock = button[:2] - [.205, -.27]
        heading = math.atan2(*(button[:2] - dock)[::-1])
        self.stage('APPROACH_DOOR', button_center=button.tolist())
        self.goto_via_map(dock, heading, position_tolerance=.069, speed_limit=.31, yaw_limit=.57)
        self.stage('DOOR_ALIGN')
        self.finger_target = .032
        pre = button - [.105, 0., 0.]
        self.move_arm(pre + [0., 0., .045], 1.0, .10)
        self.move_arm(pre, .50, .20)
        self.stage('DOOR_PRESS')
        end = button + [.035, 0., 0.]
        for i in range(80):
            goal = pre + (end - pre) * min(1., (i + 1) / 56)
            self.tick(target=goal)
            touching = any('access_button_face' in pair and any(item in pair for item in ('finger_l_pad', 'finger_r_pad'))
                           for pair in self.contacts())
            if self.button_depth >= .009 and touching:
                self.press_record = dict(time_s=float(self.data.time), button_travel_m=self.button_depth,
                                         pad_contact=True, closed_angle_deg=math.degrees(self.door_angle))
                break
        if not self.press_record:
            raise RuntimeError(f'Button was not physically triggered; travel {self.button_depth:.4f} m')
        self.door_goal = DOOR_OPEN
        self.stage('DOOR_OPEN', button_travel_m=self.press_record['button_travel_m'], contact_trigger=True)
        self.move_arm(pre, .43, .14)
        self.park_arm()
        for _ in range(125):
            self.tick()
            if self.door_angle >= 1.44:
                self.stage('PASS_DOOR', clearance_angle_deg=math.degrees(self.door_angle))
                return
        raise RuntimeError(f'Door could not open for passage: {math.degrees(self.door_angle):.1f} degrees')

    def banana_at_camera(self):
        return detect_rgbd(*capture(self.renderer, self.model, self.data, 'nose_rgbd'), 'banana', 'kitchen')

    def pick_banana(self, world_target, mapped_center):
        # 先在桌面上方对位，再垂直下降，避免指尖从侧面顶动香蕉。
        target = world_target.copy()
        target[2] = max(TOP + .029, target[2] - .012)
        pickup_heading = self.robot.yaw
        grasp_offset = np.clip(mapped_center[:2] - target[:2], -.105, .105)
        forward = target[:2] - self.robot.xy
        forward /= np.linalg.norm(forward)
        self.stage('PRE_GRASP')
        self.move_arm(target + np.r_[-.055 * forward, .075], .90, .22)
        self.move_arm(target + [0, 0, .065], .48, .20)
        align_error = self.move_arm(target, .66, .30)
        self.stage('GRASP', tool_error_m=align_error)
        open_height = float(self.bottle[2])
        before = self.pinch_ticks
        self.finger_target = .032
        for _ in range(48):
            self.tick(target=target)
        if self.pinch_ticks - before < 12:
            raise RuntimeError(f'Banana was not physically pinched on both sides ({self.pinch_ticks - before} ticks)')
        self.stage('LIFT', confirmed_grasp_ticks=self.pinch_ticks - before)
        raised = target + np.r_[-.08 * forward, .125]
        self.move_arm(raised, 1.04, .44)
        lift = float(self.bottle[2] - open_height)
        if lift < .065:
            raise RuntimeError(f'Banana failed to lift more than 6.5 cm: {lift:.3f} m')
        start_transport = len(self.trace) - 1
        self.stage('RETREAT', lift_height_m=lift)
        # 香蕉比瓶子长。夹着它先倒退出门洞，留出转身时的横向扫掠净空。
        self.go(np.array([DOOR_X - .45, .0]), 0., 36., .095, keep_heading=True)
        self.stage('TURN_HOME')
        self.go(self.robot.xy, np.pi, 14., .34, keep_heading=True, speed_limit=.20, yaw_limit=.48)
        self.stage('NAV_TO_HOME')
        self.go(START, np.pi, 18., .082, speed_limit=.30, yaw_limit=.55)
        minimum = min(row[6] for row in self.trace[start_transport:])
        if minimum < TOP + .065:
            raise RuntimeError(f'Banana dropped while moving; minimum height {minimum:.3f} m')
        self.stage('PLACE', minimum_carried_height_m=minimum)
        angle_change = self.robot.yaw - pickup_heading
        rotated_offset = np.array([[math.cos(angle_change), -math.sin(angle_change)],
                                   [math.sin(angle_change), math.cos(angle_change)]]) @ grasp_offset
        place = np.r_[DROP_XY - rotated_offset, TOP + BANANA_RADIUS + .014]
        self.move_arm(place + [0., 0., .07], .95)
        self.move_arm(place, .69, .16)
        self.finger_target = 0.
        self.wait(.55)
        self.move_arm(place + [.084, 0, .083], .62)
        self.stage('VERIFY')
        self.wait(.36)
        finals, supports = [], []
        for _ in range(48):
            self.tick()
            finals.append(self.bottle)
            supports.append(any('drop_surface' in pair and any(s.startswith(self.target_geom_prefix) for s in pair)
                                for pair in self.contacts()))
        distance = float(np.linalg.norm(self.bottle[:2] - DROP_XY))
        movement = float(np.linalg.norm(np.ptp(finals, axis=0)))
        if distance > .106 or movement > .004 or np.mean(supports) < .87:
            raise RuntimeError(f'Placement did not stabilize: error={distance:.3f}, motion={movement:.3f}, support={np.mean(supports):.2f}')
        if self.environment_contacts or self.door_contacts:
            raise RuntimeError(f'Unexpected environmental contacts: {self.environment_contacts}, door: {self.door_contacts}')
        self.stage('DONE', placement_error_m=distance, support_fraction=float(np.mean(supports)),
                   settle_motion_m=movement, door_contact_ticks=self.door_contacts)
        self.wait(1.)

    def run(self):
        items = build_inventory(self.model, self.data, self.renderer, self.args.output)
        button, support = self.map_button()
        if '客厅' not in self.args.command or '香蕉' not in self.args.command or '门' not in self.args.command:
            raise ValueError('这个场景支持开客厅门并取香蕉的指令')
        matches = [item for item in items if item['room'] == 'kitchen' and item['label'] == 'banana']
        if len(matches) != 1:
            raise RuntimeError('The semantic map did not identify a unique banana in the lounge')
        target = np.asarray(matches[0]['center'])
        self.map_data = dict(objects=items, requested=matches[0], command=self.args.command, floor_bounds=FLOOR_BOUNDS,
                             partition_x=DOOR_X, room_names=ROOMS, scene_variant='banana_door',
                             planned_paths=self.planned_paths, live_rechecks=self.rechecks,
                             control_button=dict(center=button.tolist(), support_views=support),
                             map_method='multi-view RGB-D survey plus physical access-button localization')
        self.stage('MAP_READY', mapped_objects=len(items))
        self.wait(.64)
        self.stage('MAP_QUERY', requested_object=matches[0])
        self.wait(.68)
        self.open_door(button)
        view = np.array([max(DOOR_X + .14, target[0] - .91), np.clip(target[1], -.12, .12)])
        self.goto_via_map(view, position_tolerance=.091, speed_limit=.33)
        result = self.banana_at_camera()
        verified = bool(result and np.linalg.norm(result['position'] - target) <= .17)
        self.rechecks.append(dict(time_s=float(self.data.time), verified=verified,
                                  candidate=result['position'].tolist() if result else None))
        if verified:
            self.stage('ROOM_CONFIRM', observed_xyz=result['position'].tolist())
            self.wait(.30)
        dock = target[:2] - [.308, 0.]
        self.stage('APPROACH_OBJECT', planned_dock_xy=dock.tolist())
        self.goto_via_map(dock, position_tolerance=.075)
        self.stage('SEARCH_OBJECT')
        samples = []
        for _ in range(5):
            observation = self.banana_at_camera()
            if observation and np.linalg.norm(observation['position'] - target) <= .13:
                samples.append(observation['position'])
            self.wait(.12)
        if len(samples) < 3:
            raise RuntimeError('The mounted camera could not confirm the banana at the pickup table')
        observed = np.median(samples, axis=0)
        self.stage('ALIGN_OBJECT', detected_frames=len(samples), rgbd_target_xyz=observed.tolist())
        self.pick_banana(observed, target)

    def finish(self, failure):
        if self.map_data is not None:
            self.map_data['door_press'] = self.press_record
        super().finish(failure)
        report = self.args.output / 'fetch_mission.json'
        result = json.loads(report.read_text(encoding='utf-8'))
        result['object_final_xyz'] = result.pop('bottle_final_xyz')
        result.update(door_press=self.press_record, door_end_angle_deg=math.degrees(self.door_angle),
                      door_leaf_contact_ticks=self.door_contacts, first_door_contact=self.first_door_contact,
                      target_label='banana',
                      pickup_position_xyz=[*BANANA_XY, TOP], camera_detector='RGB-D yellow banana surface',
                      grasp='unbound curved banana with two-sided jaw contact')
        report.write_text(json.dumps(result, indent=2), encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('a1', 'policy', 'output'):
        parser.add_argument(f'--{name}', type=Path, required=True)
    parser.add_argument('--command', default=COMMAND)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(2)
    trial = BananaDelivery(args)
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
