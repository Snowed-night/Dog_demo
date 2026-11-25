"""渲染引导任务，并导出与控制事件对齐的离线语音时间点。"""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from assistive_guide_scene import LEASH_LENGTH, guide_model
from home_showcase_scene import DOOR_X
from render_home_showcase import FONT, movie_writer, position_camera


TITLES = {
    'REQUEST': '语音请求 · 从地图找出目标', 'GUIDE': '开始引导', 'OBSTACLE': '检测到占道手推车 · 停车',
    'PATH_CLEAR': '确认通道清空后继续', 'WAIT_USER': '牵引绳拉紧 · 停下等候',
    'RESUME': '使用者跟上 · 恢复引导', 'TURN_SOFA': '转向沙发前方区域', 'ARRIVED': '使用者已到沙发旁',
}
WHITE = (245, 247, 250, 255)
MUTED = (176, 198, 213, 255)
PANEL = (16, 28, 39, 230)
USER = (103, 168, 255, 255)
ROBOT = (117, 228, 168, 255)
ATTENTION = (255, 178, 112, 255)


class Overlay:
    def __init__(self, report, width):
        self.report = report
        self.scale = width / 1920
        self.font = {size: ImageFont.truetype(FONT, round(size * self.scale), index=2) for size in (20, 24, 28, 32, 38)}

    def pos(self, points):
        return tuple(round(p * self.scale) for p in points)

    def write(self, draw, x, y, text, size=24, color=WHITE):
        draw.text(self.pos((x, y)), text, fill=color, font=self.font[size])

    def panel(self, draw, box):
        draw.rounded_rectangle(self.pos(box), radius=round(self.scale * 15), fill=PANEL)

    def map_panel(self, draw, guide, user, cart, status):
        self.panel(draw, (1415, 38, 1883, 332))
        self.write(draw, 1441, 47, '语义目标与引导位置', 24)
        x0, x1, y0, y1 = 1441, 1858, 97, 270
        x_min, x_max, y_min, y_max = self.report['floor_bounds']

        def coord(p):
            return (x0 + (p[0] - x_min) / (x_max - x_min) * (x1 - x0),
                    y1 - (p[1] - y_min) / (y_max - y_min) * (y1 - y0))

        wall = coord([DOOR_X, 0])[0]
        draw.rectangle(self.pos((x0, y0, wall, y1)), fill=(120, 99, 68, 64), outline=(104, 133, 154, 212))
        draw.rectangle(self.pos((wall, y0, x1, y1)), fill=(71, 120, 118, 68), outline=(104, 133, 154, 212))
        self.write(draw, x0 + 12, y0 + 4, '玄关', 20, MUTED)
        self.write(draw, x1 - 58, y0 + 4, '客厅', 20, MUTED)
        route = self.report['outbound'] + self.report['final_leg'][1:]
        draw.line([self.pos(coord(p)) for p in route], fill=(178, 209, 226, 190), width=max(1, round(3 * self.scale)))
        sofa_x, sofa_y = coord(self.report['semantic_target']['xyz'])
        draw.ellipse(self.pos((sofa_x - 5, sofa_y - 5, sofa_x + 5, sofa_y + 5)), fill='#E9BC73')
        self.write(draw, sofa_x + 12, sofa_y - 9, '沙发', 20, (239, 208, 162, 255))
        for p, color in [(guide, ROBOT), (user, USER)]:
            x, y = coord(p)
            draw.ellipse(self.pos((x - 6, y - 6, x + 6, y + 6)), fill=color, outline=WHITE, width=1)
        if status == 'OBSTACLE':
            x, y = coord(cart)
            draw.rectangle(self.pos((x - 8, y - 8, x + 8, y + 8)), fill=ATTENTION)
        self.write(draw, x0, 286, '● 机器狗', 20, ROBOT)
        self.write(draw, x0 + 129, 286, '● 模拟使用者', 20, USER)

    def draw(self, image, status, stamp, robot, user, cart, span):
        draw = ImageDraw.Draw(image, 'RGBA')
        self.panel(draw, (37, 37, 805, 131))
        self.write(draw, 61, 45, '慧行伴侣 · 导盲仿真', 24, MUTED)
        self.write(draw, 61, 79, '带我到客厅沙发旁', 38)
        self.panel(draw, (37, 899, 755, 1035))
        ink = ATTENTION if status in ('OBSTACLE', 'WAIT_USER') else ROBOT
        self.write(draw, 61, 907, TITLES.get(status, '引导进行中'), 28, ink)
        self.write(draw, 61, 945, self.report['voices'].get(status, ''), 38)
        tension = '收紧' if span >= LEASH_LENGTH - .012 else '松弛'
        self.write(draw, 65, 998, f'仿真 {stamp:.1f} 秒     左手牵绳（{tension}）     右手白杖探路', 20, MUTED)
        self.map_panel(draw, robot, user, cart, status)
        return image


def run(args):
    path = args.execution
    report = json.loads((path / 'guide_result.json').read_text(encoding='utf-8'))
    if not report['success'] or not report['adaptive']:
        raise RuntimeError('The video needs a completed adaptive guide run')
    with np.load(path / 'guide_replay.npz') as saved:
        times, poses, mocap, rotations, status = (saved[key] for key in ('times', 'qpos', 'mocap_pos', 'mocap_quat', 'phases'))
        spans = saved['leash_span']
    report['voices'] = {event['event']: event['voice'] for event in report['events'] if event['voice']}
    width, height = args.width, args.width * 9 // 16
    model = guide_model(args.a1, path / 'scene_assets', width, height)
    state = mujoco.MjData(model)
    man = int(model.body('guide_user').mocapid[0])
    trolley = int(model.body('crossing_cart').mocapid[0])
    camera = model.camera('showcase_follow').id
    model.geom_group[model.geom('end_wall').id] = 4
    cutaway = mujoco.MjvOption()
    cutaway.geomgroup[4] = 0
    cutaway.tendongroup[0] = 1
    legs = [(model.geom(f'guide_{side}_leg').id, model.geom(f'guide_{side}_shoe').id) for side in ('left', 'right')]
    original_positions, original_quats = model.geom_pos.copy(), model.geom_quat.copy()
    visual = Overlay(report, width)
    encoder = movie_writer(path / 'guide_silent.mp4', width, height, args.fps)
    track = np.arange(0., times[-1], 1 / args.fps)
    indices = np.minimum(np.searchsorted(times, track), len(times) - 1)
    cue_times = []
    for event in report['events']:
        if event['voice']:
            first = int(np.searchsorted(times[indices], event['time_s']))
            cue_times.append(dict(event=event['event'], text=event['voice'], video_time_s=first / args.fps))
    (path / 'voice_events.json').write_text(json.dumps(cue_times, ensure_ascii=False, indent=2), encoding='utf-8')
    still_times = {'obstacle_stop.jpg': 'OBSTACLE', 'waiting_for_user.jpg': 'WAIT_USER', 'sofa_arrival.jpg': 'ARRIVED',
                   'leash_preview.jpg': 'GUIDE'}
    still_at = {name: next(item['time_s'] + .58 for item in report['events'] if item['event'] == event)
                for name, event in still_times.items() if any(item['event'] == event for item in report['events'])}
    position = np.array([-1.35, -2.28, 2.22])
    focus = np.array([-1.91, .10, .77])
    previous_user = mocap[indices[0], man, :2].copy()
    stride_distance, walking_style = 0., 0.
    saved_frames = set()
    try:
        with mujoco.Renderer(model, width=width, height=height) as renderer:
            for step, idx in enumerate(indices):
                stamp, phase = float(times[idx]), status[idx]
                state.qpos[:] = poses[idx]
                state.mocap_pos[:] = mocap[idx]
                state.mocap_quat[:] = rotations[idx]
                state.time = stamp
                guide = poses[idx, :3]
                user = mocap[idx, man]
                cart = mocap[idx, trolley]
                stride = float(np.linalg.norm(user[:2] - previous_user))
                previous_user = user[:2].copy()
                stride_distance += stride
                walking_style = .8 * walking_style + .2 * min(1., stride * args.fps / .24)
                # 足部摆动仅用于呈现实测随行位置，运动学评测仍使用保存的姿态。
                cycle = 2 * np.pi * stride_distance / .62
                for sign, (leg, shoe) in zip((1, -1), legs):
                    amplitude = walking_style * np.sin(cycle) * sign
                    rotated = np.zeros(4)
                    mujoco.mju_mulQuat(rotated, np.array([np.cos(.15 * amplitude), 0., np.sin(.15 * amplitude), 0.]),
                                       original_quats[leg])
                    model.geom_quat[leg] = rotated
                    model.geom_pos[leg] = original_positions[leg] + [.065 * amplitude, 0., .009 * abs(amplitude)]
                    model.geom_pos[shoe] = original_positions[shoe] + [.114 * amplitude, 0., .044 * max(0., amplitude)]
                midpoint = .62 * guide[:2] + .38 * user[:2]
                target = np.array([midpoint[0] + (.14 if phase == 'OBSTACLE' else .02), midpoint[1] + .07, .73])
                if phase == 'ARRIVED':
                    target[1] += .19
                focus = .87 * focus + .13 * target
                # 在沙发前换到斜侧方，保留白杖与机器狗之间的可见空隙。
                offset = [1.52, -1.56, 1.58] if phase in ('TURN_SOFA', 'ARRIVED') else [.45, -2.03, 1.46]
                position = .90 * position + .10 * (target + offset)
                position_camera(model, camera, position, focus)
                mujoco.mj_forward(model, state)
                renderer.update_scene(state, camera='house_overview' if phase == 'REQUEST' else 'showcase_follow', scene_option=cutaway)
                image = visual.draw(Image.fromarray(renderer.render()), phase, stamp, guide, user, cart, spans[idx])
                for filename, time in still_at.items():
                    if stamp >= time and filename not in saved_frames:
                        image.resize((1280, 720), Image.Resampling.LANCZOS).save(path / filename, quality=94)
                        saved_frames.add(filename)
                encoder.stdin.write(np.asarray(image).tobytes())
                if step % 120 == 0 or step == len(indices) - 1:
                    print(f'Rendered {step + 1}/{len(indices)} frames', flush=True)
    finally:
        encoder.stdin.close()
        status_code = encoder.wait()
    if status_code:
        raise RuntimeError(f'ffmpeg encoder exited with {status_code}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execution', type=Path, required=True)
    parser.add_argument('--a1', type=Path, required=True)
    parser.add_argument('--width', type=int, default=1920)
    parser.add_argument('--fps', type=int, default=24)
    run(parser.parse_args())


if __name__ == '__main__':
    main()
