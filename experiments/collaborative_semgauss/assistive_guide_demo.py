"""执行语义找座位、临时障碍停车和随行节奏控制，保存状态与播报事件。"""

import argparse
import json
import math
from pathlib import Path

import mujoco
import numpy as np
import torch

from assistive_guide_scene import CART_HALF_LENGTH, CART_HALF_WIDTH, CART_X, LEASH_LENGTH, SOFA_FRONT, SOFA_SPEC, USER_START, guide_model
from assistive_links import AssistiveLinks
from dog_fetch_demo import ARM_JOINTS, ARM_PARK, START
from home_showcase import FloorMap, capture, detect_rgbd
from home_showcase_scene import FLOOR_BOUNDS
from sim_navigation import A1, STEP, angle


REQUEST = '带我到客厅沙发旁。'
VOICE = {
    'REQUEST': '带我到客厅沙发旁。',
    'GUIDE': '已找到客厅沙发，请握好牵引绳。',
    'OBSTACLE': '前方有障碍，请先停下。',
    'PATH_CLEAR': '通道已清空，可以继续。',
    'WAIT_USER': '我停在这里，等您跟上。',
    'RESUME': '已经跟上，我们继续。',
    'TURN_SOFA': '沙发在左前方，请随牵引绳转向。',
    'ARRIVED': '已到沙发旁，请停下。',
}


def survey(model, data, output):
    gathered = []
    with mujoco.Renderer(model, width=768, height=432) as optics:
        for index in range(3):
            frame = capture(optics, model, data, f'guide_sofa_scan_{index}')
            item = detect_rgbd(*frame, 'sofa', 'kitchen', specs=SOFA_SPEC)
            if item:
                gathered.append(item)
    if len(gathered) < 2:
        raise RuntimeError(f'The RGB-D survey registered only {len(gathered)} sofa views')
    centers = np.asarray([r['position'] for r in gathered])
    center = np.median(centers, axis=0)
    locations = np.concatenate([r['points'] for r in gathered])
    colors = np.concatenate([r['colors'] for r in gathered])
    _, indices = np.unique(np.floor(locations / .016).astype(np.int32), axis=0, return_index=True)
    centers_sampled = locations[indices].astype(np.float32)
    np.savez_compressed(output / 'sofa_semantic_map.npz', means=centers_sampled, rgb=colors[indices],
                        scale=np.full_like(centers_sampled, .012), opacity=np.full(len(indices), .68, np.float32),
                        label=np.full(len(indices), 'sofa'))
    return dict(label='沙发', room='客厅', xyz=center.tolist(), support_views=len(gathered), gaussian_samples=len(indices))


class Guide:
    def __init__(self, args):
        self.args = args
        self.model = guide_model(args.a1, args.output / 'scene_assets')
        self.robot = A1(self.model, args.policy, START, 0.)
        self.data = self.robot.data
        joints = [int(self.model.joint(name).qposadr[0]) for name in ARM_JOINTS]
        self.data.qpos[joints] = ARM_PARK
        self.data.ctrl[12:16] = ARM_PARK
        self.person = int(self.model.body('guide_user').mocapid[0])
        self.cart = int(self.model.body('crossing_cart').mocapid[0])
        self.cart_geom = self.model.geom('cart_bin').id
        mujoco.mj_forward(self.model, self.data)
        self.map = survey(self.model, self.data, args.output)
        xyz = np.asarray(self.map['xyz'])
        self.corner = np.array([xyz[0], .0])
        self.destination = np.array([xyz[0], np.clip(xyz[1] - .455, .355, .49)])
        self.floor = FloorMap(self.model)
        self.outbound = self.floor.path(START, self.corner)
        self.final_leg = self.floor.path(self.corner, self.destination)
        self.trail = [USER_START.copy(), START.copy()]
        self.arc_length = [0., float(np.linalg.norm(START - USER_START))]
        self.user_progress = 0.
        self.user_yaw = 0.
        self.links = AssistiveLinks(self.model, self.data)
        self.leash_signal = False
        self.leash_guided_ticks = 0
        self.cart_started = None
        self.user_pause_started = None
        self.obstacle = False
        self.obstacle_clear = 0
        self.pace_wait = False
        self.pace_wait_ticks = 0
        self.obstacle_wait_ticks = 0
        self.robot_cart_contact_ticks = 0
        self.phases, self.samples, self.replay = [], [], []
        self.arrival_gate = False
        self.reach_active = False
        self.stage = 'REQUEST'
        self.final = {}

    @property
    def user_position(self):
        return self.data.mocap_pos[self.person, :2].copy()

    @property
    def gap(self):
        return self.arc_length[-1] - self.user_progress

    def event(self, tag, **detail):
        entry = dict(event=tag, time_s=float(self.data.time), guide_xy=self.robot.xy.tolist(), user_xy=self.user_position.tolist(),
                     path_gap_m=self.gap, voice=VOICE.get(tag, ''), **detail)
        self.phases.append(entry)
        if tag in VOICE:
            self.stage = tag
        print(json.dumps(entry, ensure_ascii=False), flush=True)

    def cart_position(self):
        t = self.data.time
        if self.reach_active and self.cart_started is None and self.robot.xy[0] > -1.36:
            self.cart_started = float(t)
            self.event('CART_ENTERS')
        if self.cart_started is None:
            return -.88
        elapsed = t - self.cart_started
        if elapsed < .81:
            return -.88 + .88 * (elapsed / .81)
        if elapsed < 2.62:
            return 0.
        return .70 * min(1., (elapsed - 2.62) / 1.10)

    def range_sensor(self):
        # 射线在可见的临时障碍几何上计算测距，从未读取车体在场景中的位置。
        yaw = self.robot.yaw
        direction = np.array([math.cos(yaw), math.sin(yaw)])
        origin = np.r_[self.robot.xy + .16 * direction, .245]
        groups = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
        hit = np.array([-1], dtype=np.int32)
        distances = []
        for offset in np.linspace(-.50, .50, 13):
            aim = yaw + offset
            distance = mujoco.mj_ray(self.model, self.data, origin, np.array([np.cos(aim), np.sin(aim), 0.]),
                                     groups, True, -1, hit)
            if 0 < distance < .86 and abs(distance * math.sin(offset)) <= .30:
                distances.append(distance)
        return min(distances, default=9.)

    def trail_position(self, progress):
        index = min(int(np.searchsorted(self.arc_length, progress, side='right')), len(self.trail) - 1)
        a, b = self.trail[index - 1], self.trail[index]
        blend = (progress - self.arc_length[index - 1]) / (self.arc_length[index] - self.arc_length[index - 1])
        return a + (b - a) * blend

    def track_user(self):
        current = self.robot.xy
        d = float(np.linalg.norm(current - self.trail[-1]))
        if d >= .0017:
            self.trail.append(current)
            self.arc_length.append(self.arc_length[-1] + d)
        if self.reach_active and self.user_pause_started is None and current[0] > -.42:
            self.user_pause_started = float(self.data.time)
            self.event('USER_PAUSES', scripted_pause_s=5.6)
        blocked_user = self.user_pause_started is not None and self.data.time - self.user_pause_started < 5.6
        goal = max(0., self.arc_length[-1] - (.48 if self.arrival_gate else .61))
        span = self.links.span()
        if span >= LEASH_LENGTH - .012:
            self.leash_signal = True
        elif span < LEASH_LENGTH - .13:
            self.leash_signal = False
        # 由左手到胸背带的距离触发随行，位置沿实际行走轨迹推进以免直接拉绳穿墙抄近路。
        speed = .25 if self.leash_signal and not blocked_user else 0.
        before = self.user_progress
        self.user_progress = max(before, min(goal, before + STEP * speed))
        moving = self.user_progress > before + 1.e-7
        self.leash_guided_ticks += moving
        next_position = self.trail_position(self.user_progress)
        if self.arrival_gate:
            # 最终停步时，结合绳索的水平方向和沙发方位完成转身。
            lead = self.data.site_xpos[self.links.harness, :2]
            direction = .60 * lead + .40 * np.asarray(self.map['xyz'][:2]) - next_position
            turn = math.atan2(direction[1], direction[0])
            self.user_yaw += float(np.clip(.08 * angle(turn - self.user_yaw), -.022, .022))
        elif moving:
            # 用前后约半米的路段估计转向，滤除四足步态造成的横向摆动。
            behind = self.trail_position(max(0., self.user_progress - .20))
            ahead = self.trail_position(min(self.arc_length[-1], self.user_progress + .30))
            direction = ahead - behind
            turn = math.atan2(direction[1], direction[0])
            self.user_yaw += float(np.clip(.12 * angle(turn - self.user_yaw), -.035, .035))
        self.data.mocap_pos[self.person, :2] = next_position
        self.data.mocap_quat[self.person] = [math.cos(self.user_yaw / 2), 0., 0., math.sin(self.user_yaw / 2)]

    def tick(self, command):
        cart = self.cart_position()
        self.data.mocap_pos[self.cart] = [CART_X, cart, 0.]
        mujoco.mj_forward(self.model, self.data)
        scope = self.range_sensor() if self.reach_active else 9.
        if scope < .75:
            if not self.obstacle:
                self.event('OBSTACLE', detected_range_m=scope)
            self.obstacle = True
            self.obstacle_clear = 0
        elif self.obstacle:
            self.obstacle_clear += 1
            if self.obstacle_clear >= 11:
                self.obstacle = False
                self.event('PATH_CLEAR')
        if self.args.adaptive and self.reach_active:
            if self.links.span() > .75 and not self.pace_wait:
                self.pace_wait = True
                self.event('WAIT_USER')
            elif self.links.span() < .705 and self.pace_wait:
                self.pace_wait = False
                self.event('RESUME')
        self.pace_wait_ticks += self.pace_wait
        self.obstacle_wait_ticks += self.obstacle
        self.robot.advance(np.zeros(3) if self.obstacle or self.pace_wait else command)
        self.track_user()
        mujoco.mj_forward(self.model, self.data)
        span, cane_clearance = self.links.update(self.user_yaw, self.user_progress)
        self.robot_cart_contact_ticks += any(self.cart_geom in (c.geom1, c.geom2) for c in self.data.contact)
        if self.robot.rot[2, 2] < .65 or self.data.qpos[2] < .16:
            raise RuntimeError('Robot fell in the test scene')
        position = self.user_position
        distance_to_cart = np.maximum(np.abs(position - [CART_X, cart]) - [CART_HALF_LENGTH, CART_HALF_WIDTH], 0.)
        virtual_clearance = float(np.linalg.norm(distance_to_cart) - .17)
        self.samples.append([self.data.time, *self.robot.xy, *position, self.gap, float(np.linalg.norm(self.robot.xy - position)),
                             scope, self.obstacle, self.pace_wait, virtual_clearance, self.robot_cart_contact_ticks,
                             span, cane_clearance])
        self.replay.append((float(self.data.time), self.data.qpos.copy(), self.data.mocap_pos.copy(), self.data.mocap_quat.copy(), self.stage, span))

    def dwell(self, duration):
        for _ in range(round(duration / STEP)):
            self.tick(np.zeros(3))

    def go(self, xy, heading):
        stable = 0
        for _ in range(round(31 / STEP)):
            delta = xy - self.robot.xy
            distance = np.linalg.norm(delta)
            target_yaw = heading if distance < .27 else math.atan2(delta[1], delta[0])
            error = angle(target_yaw - self.robot.yaw)
            if distance < (.13 if stable else .10) and abs(error) < .20:
                stable += 1
                self.tick(np.zeros(3))
                if stable >= 20 and not self.obstacle and not self.pace_wait:
                    return
                continue
            stable = 0
            speed = min(.33, max(.14, distance * 1.12))
            local = self.robot.rot[:, :2].T @ np.r_[delta / max(distance, 1e-6), 0.]
            command = np.array([0., 0., np.clip(1.5 * error, -.59, .59) if abs(error) > .14 else 0.])
            if distance < .27 and abs(error) < .54:
                command[:2] = speed * local
            elif distance >= .27 and abs(error) < .65:
                command[0] = speed * max(.28, math.cos(error))
            self.tick(command)
        raise RuntimeError(f'Guide robot timed out before {xy.tolist()}')

    def run(self):
        self.event('REQUEST')
        self.dwell(2.15)
        self.event('GUIDE', target=self.map)
        self.reach_active = True
        for index, target in enumerate(self.outbound[1:]):
            heading = 0. if index == len(self.outbound) - 2 else math.atan2(*(self.outbound[index + 2] - target)[::-1])
            self.go(target, heading)
        self.event('TURN_SOFA')
        for target in self.final_leg[1:]:
            self.go(target, math.pi / 2)
        robot_arrival_t = float(self.data.time)
        self.arrival_gate = True
        self.event('ROBOT_AT_SOFA')
        for _ in range(140):
            self.tick(np.zeros(3))
            user = self.user_position
            to_sofa = np.asarray(self.map['xyz'][:2]) - user
            facing_sofa = abs(angle(math.atan2(to_sofa[1], to_sofa[0]) - self.user_yaw)) < .65
            if (self.links.span() <= LEASH_LENGTH and 0 <= SOFA_FRONT - user[1] <= .72
                    and abs(to_sofa[0]) < .42 and facing_sofa):
                break
        else:
            raise RuntimeError('Simulated user did not reach the seating approach area')
        self.final = dict(guide_arrival_s=robot_arrival_t, joint_arrival_s=float(self.data.time), user_xy=self.user_position.tolist(),
                          user_distance_to_sofa_front_m=float(SOFA_FRONT - self.user_position[1]),
                          final_path_gap_m=self.gap)
        self.event('ARRIVED', user_distance_to_sofa_front_m=self.final['user_distance_to_sofa_front_m'])
        self.reach_active = False
        self.dwell(2.55)

    def finish(self, failure):
        times, values, mocap, angles, phases, leash_span = zip(*self.replay)
        np.savez_compressed(self.args.output / 'guide_replay.npz', times=times, qpos=values,
                            mocap_pos=mocap, mocap_quat=angles, phases=phases, leash_span=leash_span)
        history = np.asarray(self.samples)
        np.savetxt(self.args.output / 'follow_trace.csv', history, delimiter=',', fmt='%.5f', comments='',
                   header='time,guide_x,guide_y,user_x,user_y,arc_gap,straight_gap,range,obstacle_hold,wait_user,virtual_cart_clearance,cart_contact_ticks,leash_span,cane_robot_clearance')
        report = dict(success=failure is None and self.robot_cart_contact_ticks == 0, failure=failure, adaptive=self.args.adaptive,
                      command=REQUEST, semantic_target=self.map, outbound=self.outbound.tolist(), final_leg=self.final_leg.tolist(),
                      floor_bounds=FLOOR_BOUNDS, max_path_gap_m=float(history[:, 5].max()),
                      max_straight_gap_m=float(history[:, 6].max()), human_wait_seconds=self.pace_wait_ticks * STEP,
                      obstacle_stop_seconds=self.obstacle_wait_ticks * STEP, robot_cart_contact_ticks=self.robot_cart_contact_ticks,
                      virtual_user_min_cart_clearance_m=float(history[:, 10].min()), leash_guided_seconds=self.leash_guided_ticks * STEP,
                      max_leash_span_m=float(history[:, 12].max()), min_cane_robot_clearance_m=float(history[:, 13].min()),
                      clearance_tests=len(self.samples), events=self.phases, **self.final)
        (self.args.output / 'guide_result.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
        print(json.dumps({k: v for k, v in report.items() if k not in ('events', 'outbound', 'final_leg')}, ensure_ascii=False, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('a1', 'policy', 'output'):
        parser.add_argument(f'--{name}', type=Path, required=True)
    parser.add_argument('--adaptive', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(2)
    guide = Guide(args)
    failure = None
    try:
        guide.run()
    except Exception as exc:
        failure = str(exc)
        print(f'FAILED: {failure}', flush=True)
    finally:
        guide.finish(failure)
    return int(failure is not None or guide.robot_cart_contact_ticks > 0)


if __name__ == '__main__':
    raise SystemExit(main())
