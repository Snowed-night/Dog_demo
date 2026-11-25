"""从同一条物理回放生成同步的 1080p 机载与跟拍视频。"""

import argparse
import json
import subprocess
from pathlib import Path

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from home_showcase import OBJECTS
from home_showcase_scene import ROOM_NAMES, room_for, scenic_model


STAGES = {
    'MAP_READY': ('语义地图已建立', 1.0),
    'MAP_QUERY': ('按指令锁定厨房水瓶', 1.0),
    'SCENE_CHANGED': ('水瓶被挪动 · 原地图位置已过期', 1.0),
    'MAP_UPDATED': ('机身相机找回水瓶 · 更新地图位置', 1.0),
    'EXPLORE_ROOM': ('规划路线 · 自主进入厨房', 1.52),
    'APPROACH_DOOR': ('根据地图走向开门按钮', 1.36),
    'DOOR_ALIGN': ('机械臂对准开门按钮', 1.0),
    'DOOR_PRESS': ('夹爪按下实体按钮', 1.0),
    'DOOR_OPEN': ('接触触发 · 门正在开启', 1.0),
    'PASS_DOOR': ('确认门开到位 · 穿过门洞', 1.50),
    'ROOM_CONFIRM': ('机身相机复核 · 找到水瓶', 1.0),
    'APPROACH_OBJECT': ('靠近指定物品', 1.22),
    'SEARCH_OBJECT': ('用 RGB-D 定位瓶盖', 1.0),
    'ALIGN_OBJECT': ('确认抓取位置', 1.0),
    'PRE_GRASP': ('机械臂对准瓶盖', 1.0),
    'GRASP': ('夹爪接触并闭合', 1.0),
    'LIFT': ('水瓶已抬离台面', 1.0),
    'RETREAT': ('持瓶退离台面', 2.03),
    'TURN_HOME': ('带载转身', 1.76),
    'NAV_TO_HOME': ('持瓶返回客厅', 1.62),
    'PLACE': ('把水瓶放到交付区', 1.0),
    'VERIFY': ('确认松爪后瓶子站稳', 1.0),
    'DONE': ('水瓶已送达', .78),
}
BANANA_STAGES = {
    'MAP_QUERY': '按指令锁定客厅香蕉', 'ROOM_CONFIRM': '机身相机复核 · 找到香蕉',
    'SEARCH_OBJECT': '用 RGB-D 定位香蕉', 'PRE_GRASP': '夹爪下降对准香蕉',
    'LIFT': '香蕉已抬离台面', 'RETREAT': '持香蕉退离台面', 'NAV_TO_HOME': '持香蕉返回玄关',
    'PLACE': '把香蕉放到交付区', 'VERIFY': '确认松爪后香蕉放稳', 'DONE': '香蕉已送达',
}
DOOR_STAGES = {'APPROACH_DOOR', 'DOOR_ALIGN', 'DOOR_PRESS', 'DOOR_OPEN', 'PASS_DOOR'}
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
ACCENT = (97, 225, 181, 255)
FOREGROUND = (240, 245, 249, 255)
SUBTLE = (178, 204, 216, 255)
SURFACE = (18, 27, 35, 224)


def movie_writer(output, width, height, fps):
    return subprocess.Popen(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y',
                             '-f', 'rawvideo', '-pixel_format', 'rgb24', '-video_size', f'{width}x{height}',
                             '-framerate', str(fps), '-i', '-', '-an',
                             '-c:v', 'libx264', '-threads', '4', '-preset', 'veryfast', '-crf', '25',
                             '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(output)], stdin=subprocess.PIPE)


def playback_indices(times, phases, fps, rates):
    time = times[0]
    while time < times[-1]:
        choice = min(int(np.searchsorted(times, time)), len(times) - 1)
        yield choice
        phase = phases[choice]
        time += rates.get(phase, STAGES.get(phase, ('', 1.0))[1]) / fps


def position_camera(model, index, position, focus):
    # 以明确的世界位置锁定开口侧镜头，避免自由相机的角度约定导致穿墙。
    forward = focus - position
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1.])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, np.column_stack([right, up, -forward]).ravel())
    model.cam_pos[index] = position
    model.cam_quat[index] = quat


class Overlay:
    def __init__(self, width, height, inventory):
        self.inventory = inventory
        self.width, self.height = width, height
        self.rooms = inventory.get('room_names', ROOM_NAMES)
        self.request = inventory['requested']['label']
        self.scale = width / 1920
        self.fonts = {size: ImageFont.truetype(FONT, round(size * self.scale), index=2) for size in (18, 22, 26, 32, 40)}

    def units(self, points):
        return tuple(round(number * self.scale) for number in points)

    def write(self, draw, xy, text, size=26, color=FOREGROUND):
        draw.text(self.units(xy), text, fill=color, font=self.fonts[size])

    def box(self, draw, xy, fill=SURFACE, radius=16, outline=None, width=2):
        draw.rounded_rectangle(self.units(xy), radius=round(radius * self.scale), fill=fill, outline=outline,
                               width=max(1, round(width * self.scale)))

    def mini_map(self, draw, location, phase):
        left, top, right, bottom = 1420, 42, 1880, 324
        self.box(draw, (left, top, right, bottom))
        self.write(draw, (left + 20, top + 10), '语义地图', 26)
        xmin, xmax, ymin, ymax = self.inventory['floor_bounds']
        x0, x1, y0, y1 = left + 24, right - 24, top + 58, bottom - 25

        def project(pos):
            x, y = pos[:2]
            return (x0 + (x - xmin) / (xmax - xmin) * (x1 - x0),
                    y1 - (y - ymin) / (ymax - ymin) * (y1 - y0))

        partition = self.inventory['partition_x']
        split = project((partition, 0))[0]
        draw.rectangle(self.units((x0, y0, split, y1)), fill=(139, 100, 67, 63), outline=(108, 134, 146, 156), width=1)
        draw.rectangle(self.units((split, y0, x1, y1)), fill=(64, 121, 122, 76), outline=(108, 134, 146, 156), width=1)
        self.write(draw, (x0 + 16, y0 + 4), self.rooms['living'], 22, SUBTLE)
        self.write(draw, (x1 - 62, y0 + 4), self.rooms['kitchen'], 22, SUBTLE)
        if phase not in ('MAP_READY', 'MAP_QUERY', 'SCENE_CHANGED'):
            paths = self.inventory['planned_paths'][:1] if phase == 'EXPLORE_ROOM' else self.inventory['planned_paths']
            for route in paths:
                draw.line([self.units(project(pos)) for pos in route], fill=(140, 193, 203, 222), width=max(2, round(3 * self.scale)))
        refresh = self.inventory.get('refresh') if phase not in ('MAP_READY', 'MAP_QUERY', 'SCENE_CHANGED', 'EXPLORE_ROOM') else None
        for item in self.inventory['objects']:
            is_selected = item['id'] == self.inventory['requested']['id'] and phase != 'MAP_READY'
            if is_selected and phase in ('LIFT', 'RETREAT', 'TURN_HOME', 'NAV_TO_HOME', 'PLACE', 'DONE'):
                continue
            center = refresh['new_center'] if is_selected and refresh else item['center']
            x, y = project(center)
            color = ACCENT if is_selected else (215, 211, 180, 244)
            draw.ellipse(self.units((x - 4, y - 4, x + 4, y + 4)), fill=color)
            sx = x + 7 if x < x1 - 54 else x - 53
            sy = y - 4 if item['label'] in ('banana', 'bottle') else y + 6
            self.write(draw, (sx, sy), OBJECTS[item['label']]['name'], 18, color)
            if is_selected and refresh and phase == 'MAP_UPDATED':
                ox, oy = project(refresh['old_center'])
                draw.line((self.units((ox, oy)), self.units((x, y))), fill=(243, 167, 103, 255), width=2)
                draw.ellipse(self.units((ox - 5, oy - 5, ox + 5, oy + 5)), outline=(243, 167, 103, 255), width=2)
                self.write(draw, (ox - 58, oy - 11), '原位置', 18, (243, 167, 103, 255))
        if phase in DOOR_STAGES and 'control_button' in self.inventory:
            x, y = project(self.inventory['control_button']['center'])
            draw.ellipse(self.units((x - 5, y - 5, x + 5, y + 5)), fill=(211, 107, 238, 255))
            self.write(draw, (x + 7, y - 8), '开门按钮', 18)
        x, y = project(location)
        draw.ellipse(self.units((x - 7, y - 7, x + 7, y + 7)), fill=(88, 170, 253, 255), outline=FOREGROUND, width=2)

    def mark_object(self, draw, frame, button):
        # 只在实际回放 RGB 上重新分割目标区域来画框，不使用物体真值坐标。
        small = cv2.resize(frame, (576, 324))
        hsv = cv2.cvtColor(small, cv2.COLOR_RGB2HSV)
        ranges = [(136, 169)] if button else OBJECTS[self.request]['colors']
        mask = np.zeros(small.shape[:2], dtype=np.uint8)
        for lower, upper in ranges:
            mask |= cv2.inRange(hsv, (lower, 122 if self.request == 'bottle' else 152, 60), (upper, 255, 255))
        count, _, stat, _ = cv2.connectedComponentsWithStats(mask, 8)
        if count < 2:
            return
        candidates = [node for node in stat[1:] if 8 <= node[cv2.CC_STAT_AREA] < .18 * mask.size]
        if not candidates:
            return
        node = max(candidates, key=lambda item: item[cv2.CC_STAT_AREA])
        x, y, w, h, area = node.tolist()
        k = 1920 / 576
        a, b, c, d = (x - 3) * k, (y - 3) * k, (x + w + 3) * k, (y + h + 3) * k
        self.box(draw, (a, b, c, d), fill=None, radius=5, outline=ACCENT, width=4)
        tag_y = max(134, b - 40)
        tag_x = max(20, min(1680, a))
        self.box(draw, (tag_x, tag_y, tag_x + 229, tag_y + 35), SURFACE, 7)
        label = '开门按钮' if button else OBJECTS[self.request]['name']
        self.write(draw, (tag_x + 10, tag_y + 1), f'{label} · RGB-D', 22, ACCENT)

    def frame(self, pixels, phase, stamp, location, pov, door_angle=None):
        image = Image.fromarray(pixels)
        graphic = ImageDraw.Draw(image, 'RGBA')
        self.box(graphic, (38, 39, 795, 121))
        self.write(graphic, (62, 46), '第一人称 · 机身相机' if pov == 'first' else '第三人称 · 跟拍', 18, SUBTLE)
        self.write(graphic, (62, 71), self.inventory['command'].rstrip('。'), 32)
        self.box(graphic, (38, 941, 708, 1032))
        title = STAGES.get(phase, (phase, 1.0))[0]
        if self.request == 'banana':
            title = BANANA_STAGES.get(phase, title)
        self.write(graphic, (62, 951), title, 32, ACCENT if phase == 'DONE' else FOREGROUND)
        location_text = f'{self.rooms[room_for(location)]}    仿真 {stamp:.1f} 秒'
        if door_angle is not None and phase in ('DOOR_OPEN', 'PASS_DOOR'):
            location_text += f'    门 {door_angle:.0f}°'
        if phase == 'MAP_UPDATED' and 'refresh' in self.inventory:
            location_text += f'    发现位置变化 {100 * self.inventory["refresh"]["observed_displacement_m"]:.1f} 厘米'
        self.write(graphic, (63, 993), location_text, 22, SUBTLE)
        if pov == 'third' or phase in ('MAP_READY', 'MAP_QUERY'):
            self.mini_map(graphic, location, phase)
        if pov == 'first' and phase in ('ROOM_CONFIRM', 'APPROACH_OBJECT', 'SEARCH_OBJECT', 'ALIGN_OBJECT', 'PRE_GRASP',
                                        'APPROACH_DOOR', 'DOOR_ALIGN', 'DOOR_PRESS', 'DOOR_OPEN'):
            self.mark_object(graphic, pixels, phase in DOOR_STAGES)
        return image


def render(args):
    path = args.execution
    manager = json.loads((path / 'fetch_mission.json').read_text(encoding='utf-8'))
    if not manager['success'] and not args.allow_incomplete:
        raise RuntimeError('The replay does not contain a completed physical delivery')
    inventory = json.loads((path / 'semantic_inventory.json').read_text(encoding='utf-8'))
    with np.load(path / 'physics_replay.npz') as saved:
        times, poses, phases = saved['time'], saved['qpos'], saved['phase']
    width, height = (args.width, args.width * 9 // 16)
    if inventory.get('scene_variant') == 'banana_door':
        from banana_door_scene import banana_model
        model = banana_model(args.a1, path / 'scene_assets', width, height)
        hinge_slot = int(model.joint('living_door_hinge').qposadr[0])
    else:
        model = scenic_model(args.a1, path / 'scene_assets', width, height)
        hinge_slot = None
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=height, width=width)
    visual = Overlay(width, height, inventory)
    follow_id = model.camera('showcase_follow').id
    camera_position = np.array([-1., -1.68, 1.64])
    look_at = np.array([-1.55, .04, .46])
    names = ('third',) if args.third_only else ('first', 'third')
    outputs = [movie_writer(path / f'{name}_person.mp4', width, height, args.fps) for name in names]
    rates = {'RETREAT': 2.85} if inventory.get('scene_variant') == 'banana_door' else {}
    indices = list(playback_indices(times, phases, args.fps, rates))
    events = {event['phase']: event['time_s'] for event in manager['events']}
    main_preview = 'grasp_preview.jpg' if args.third_only else 'dual_view_preview.jpg'
    previews = {main_preview: min(times[-1], events.get('GRASP', times[-1]) + .54)}
    if 'DOOR_OPEN' in events:
        previews['door_preview.jpg'] = events['DOOR_OPEN'] + .40
        previews['dual_view_preview.jpg'] = min(times[-1], events.get('LIFT', times[-1]) + 1.18)
    if 'MAP_UPDATED' in events:
        previews['map_refresh_preview.jpg'] = events['MAP_UPDATED'] + .30
    written = set()
    try:
        for step, index in enumerate(indices):
            stamp, phase = float(times[index]), phases[index]
            data.time = stamp
            data.qpos[:] = poses[index]
            body = data.qpos[:3].copy()
            close = phase in ('ALIGN_OBJECT', 'PRE_GRASP', 'GRASP', 'LIFT', 'PLACE', 'VERIFY', 'DONE')
            focus = np.array([body[0] + (.14 if phase not in ('PLACE', 'VERIFY', 'DONE') else -.15), .02 + body[1], .43])
            offset = np.array([.45, -1.26, .97]) if close else np.array([.56, -1.76, 1.23])
            if phase in ('APPROACH_DOOR', 'DOOR_ALIGN', 'DOOR_PRESS', 'DOOR_OPEN'):
                focus[0] += .10
                offset = np.array([-.58, -1.45, 1.11])
            look_at = .90 * look_at + .10 * focus
            camera_position = .92 * camera_position + .08 * (focus + offset)
            position_camera(model, follow_id, camera_position, look_at)
            mujoco.mj_forward(model, data)
            side = 'house_overview' if phase in ('MAP_READY', 'MAP_QUERY') else 'showcase_follow'
            if phase == 'SCENE_CHANGED':
                side = 'counter_intervention'
            views = ('nose_rgbd', side) if not args.third_only else (side,)
            due = [name for name, timestamp in previews.items() if name not in written and stamp >= timestamp]
            door_angle = None if hinge_slot is None else float(np.degrees(poses[index, hinge_slot]))
            frames = []
            for view, name, encoder in zip(views, names, outputs):
                renderer.update_scene(data, camera=view)
                rgb = renderer.render()
                frame = visual.frame(rgb, phase, stamp, body, name, door_angle)
                encoder.stdin.write(np.asarray(frame).tobytes())
                if due:
                    frames.append(frame.resize((960, 540), Image.Resampling.LANCZOS))
            if len(frames) == len(names) and frames:
                preview = Image.new('RGB', (960 * len(names), 540))
                for k, frame in enumerate(frames):
                    preview.paste(frame, (k * 960, 0))
                for filename in due:
                    preview.save(path / filename, quality=94)
                    written.add(filename)
            if step == 0 or (step + 1) % 120 == 0 or step + 1 == len(indices):
                print(f'Rendered synchronized frame {step + 1}/{len(indices)}', flush=True)
    finally:
        for process in outputs:
            process.stdin.close()
        statuses = [process.wait() for process in outputs]
        renderer.close()
    if any(statuses):
        raise RuntimeError(f'Video encoding failed: {statuses}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execution', type=Path, required=True)
    parser.add_argument('--a1', type=Path, required=True)
    parser.add_argument('--width', type=int, default=1920)
    parser.add_argument('--fps', type=int, default=24)
    parser.add_argument('--allow-incomplete', action='store_true')
    parser.add_argument('--third-only', action='store_true')
    args = parser.parse_args()
    cv2.setNumThreads(2)
    render(args)


if __name__ == '__main__':
    main()
