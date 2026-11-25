"""把自主建图、机身相机和仿真第三视角合成高清中文演示。"""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from online_fetch_demo import voice_events
from online_fetch_scene import BOUNDS, HOME, scene
from render_home_showcase import FONT, movie_writer, position_camera


PHASES = {
    'COMMAND': ('接收中文语音指令', 1.0),
    'SCAN': ('前沿探索 · 扫描未知房间', 2.7),
    'AVOID': ('检测到手推车 · 停车让行', 1.0),
    'CLEAR': ('障碍移出 · 继续通行', 1.0),
    'FOUND': ('机身相机发现水瓶 · 写入地图', 1.0),
    'NAV_TO_TABLE': ('按实测地图导航至桌前', 1.85),
    'SEARCH_OBJECT': ('近距离复核水瓶', 1.0),
    'ALIGN_OBJECT': ('对齐瓶盖', 1.0),
    'PRE_GRASP': ('机械臂对齐瓶盖', 1.0),
    'GRASP': ('闭合夹爪 · 夹持水瓶', 1.0),
    'LIFT': ('抬起水瓶', 1.0),
    'RETREAT': ('带瓶退出桌前', 1.33),
    'NAV_TO_HOME': ('沿已扫描的路线返回起点', 2.65),
    'PLACE': ('将水瓶放到绿色标记区', 1.0),
    'VERIFY': ('检查水瓶直立与支承', 1.0),
    'DONE': ('完成 · 水瓶已放回指定位置', 1.0),
}
INK = '#e8f1f6'
MUTED = '#a3b6c7'
ACCENT = '#72e9b2'
PANEL = '#182531'
MAP_COLORS = np.array([[33, 48, 63], [190, 216, 223], [52, 68, 83]], np.uint8)


def movie_timeline(end, events, fps):
    stamps, labels, now, cursor = [], [], 0., 0
    while now < end:
        while cursor + 1 < len(events) and events[cursor + 1]['time_s'] <= now:
            cursor += 1
        phase = events[cursor]['phase']
        stamps.append(now)
        labels.append(phase)
        now += PHASES.get(phase, ('', 1.))[1] / fps
    return np.asarray(stamps), labels


def draw_map(grid, origin, res, trajectory, detection, cart):
    x0, x1, y0, y1 = BOUNDS
    a, b = np.rint((np.array([[x0 - .28, y0 - .28], [x1 + .28, y1 + .28]]) - origin) / res).astype(int)
    crop = grid[a[1]:b[1] + 1, a[0]:b[0] + 1][::-1]
    image = Image.fromarray(MAP_COLORS[crop]).resize((508, 225), Image.Resampling.NEAREST)
    painter = ImageDraw.Draw(image)

    def px(point):
        q = (np.asarray(point)[:2] - origin) / res
        return ((q[0] - a[0]) * 508 / crop.shape[1], (b[1] - q[1]) * 225 / crop.shape[0])

    if len(trajectory) > 1:
        painter.line([px(p) for p in trajectory], fill='#37a489', width=3)
    for point, color, radius in [(HOME, '#bc9ded', 5), (trajectory[-1], ACCENT, 5)] + (
        [(detection, '#ffbd66', 5)] if detection is not None else []
    ) + ([(cart, '#ec865f', 5)] if cart is not None else []):
        x, y = px(point)
        painter.ellipse((x - radius, y - radius, x + radius, y + radius), fill=color)
    return image


def render(args):
    run = args.execution
    report = json.loads((run / 'fetch_mission.json').read_text(encoding='utf-8'))
    if not report['success']:
        raise ValueError('A completed autonomous run is required')
    with np.load(run / 'online_replay.npz') as data:
        scan_t, grids, poses, origin = (data[key] for key in ('time', 'grid', 'pose', 'origin'))
        time = data['physics_time'] if 'physics_time' in data else scan_t
        qpos = data['physics_qpos'] if 'physics_qpos' in data else data['qpos']
        mocap = data['physics_mocap'] if 'physics_mocap' in data else data['mocap']
        res = float(data['resolution'])
    stamps, labels = movie_timeline(time[-1], report['events'], args.fps)
    cues = voice_events(report['voice_input']['text'], report['events'])
    for cue in cues:
        cue['video_time_s'] = int(np.searchsorted(stamps, cue['video_time_s'])) / args.fps
    (run / 'video_voice_events.json').write_text(json.dumps(cues, ensure_ascii=False, indent=2), encoding='utf-8')
    model = scene(args.a1, run / 'scene_assets', 1312, 738)
    state = mujoco.MjData(model)
    follow = model.camera('online_follow').id
    cart_id = int(model.body('online_cart').mocapid[0])
    side = mujoco.MjvOption()
    side.geomgroup[4] = 0
    side.geomgroup[5] = 1
    onboard = mujoco.MjvOption()
    onboard.geomgroup[4] = 1
    onboard.geomgroup[5] = 1
    # 第三视角剖开近侧墙体，机身相机依然看到原始物理场景。
    for geom_id in range(model.ngeom):
        name = model.geom(geom_id).name
        if name == 'wall_front' or name.startswith(('wall_partition_', 'trim_')):
            model.geom_group[geom_id] = 4
    fonts = {n: ImageFont.truetype(FONT, n, index=2) for n in (21, 24, 29, 38)}
    start_cam = np.array([HOME[0] + .36, -3.42, 2.52])
    position = start_cam.copy()
    focus = np.r_[HOME, .53]
    detection = report['bottle_detection']
    avoidance = [event for event in report['events'] if event['phase'] == 'AVOID']
    writer = movie_writer(run / 'online_fetch_silent.mp4', 1920, 1080, args.fps)
    seen_stills = set()
    first_stills = {'AVOID': 'obstacle_yield.jpg', 'FOUND': 'online_mapping.jpg', 'DONE': 'bottle_returned.jpg'}
    interp_qpos = np.column_stack([np.interp(stamps, time, v) for v in qpos.T])
    interp_cart = np.column_stack([np.interp(stamps, time, v) for v in mocap[:, cart_id, :].T])
    try:
        with mujoco.Renderer(model, height=738, width=1312) as renderer:
            for i, (stamp, phase) in enumerate(zip(stamps, labels)):
                state.qpos[:] = interp_qpos[i]
                mujoco.mj_normalizeQuat(model, state.qpos)
                state.mocap_pos[cart_id] = interp_cart[i]
                xy = state.qpos[:2].copy()
                close = phase in ('PRE_GRASP', 'GRASP', 'LIFT', 'PLACE', 'VERIFY', 'DONE')
                offset = np.array([.50, -2.05, 1.55] if close else [.76, -2.45, 3.02])
                target = np.r_[xy, .47]
                focus = .86 * focus + .14 * target
                position = .88 * position + .12 * (target + offset)
                position_camera(model, follow, position, focus)
                mujoco.mj_forward(model, state)
                renderer.update_scene(state, camera='online_follow', scene_option=side)
                outside = Image.fromarray(renderer.render())
                renderer.update_scene(state, camera='nose_rgbd', scene_option=onboard)
                first = Image.fromarray(renderer.render()).resize((508, 286), Image.Resampling.LANCZOS)
                m = max(0, int(np.searchsorted(scan_t, stamp, side='right')) - 1)
                cart = next((event['scan_obstacle_xy'] for event in reversed(avoidance)
                             if event['time_s'] <= stamp), None) if phase == 'AVOID' else None
                goal = detection['position'] if stamp >= detection['time_s'] else None
                chart = draw_map(grids[m], origin, res, poses[:m + 1], goal, cart)
                canvas = Image.new('RGB', (1920, 1080), '#101b25')
                painter = ImageDraw.Draw(canvas)
                painter.text((38, 24), '慧行伴侣', fill=ACCENT, font=fonts[29])
                painter.text((201, 24), '从空地图自主取物', fill=INK, font=fonts[29])
                painter.text((1488, 26), f'仿真 {stamp:05.1f} 秒', fill=MUTED, font=fonts[24])
                canvas.paste(outside, (38, 98))
                painter.rounded_rectangle((1368, 98, 1882, 836), radius=13, fill=PANEL)
                painter.text((1372, 85), '机身 RGB-D 视角', fill=INK, font=fonts[24])
                canvas.paste(first, (1371, 123))
                painter.text((1372, 434), '实时占据地图', fill=INK, font=fonts[24])
                canvas.paste(chart, (1371, 472))
                painter.text((1380, 712), '未知区   /   已扫描区域   /   行走轨迹', fill=MUTED, font=fonts[21])
                cells = int(np.count_nonzero(grids[m]))
                painter.text((1380, 753), f'已扫描面积  {cells * res * res:.1f} m²', fill=ACCENT, font=fonts[24])
                painter.rounded_rectangle((38, 860, 1882, 1039), radius=14, fill=PANEL)
                painter.text((70, 876), '语音指令  「' + report['voice_input']['text'] + '」', fill=MUTED, font=fonts[24])
                painter.text((70, 924), PHASES[phase][0], fill=ACCENT, font=fonts[38])
                if phase in first_stills and phase not in seen_stills:
                    canvas.resize((1280, 720), Image.Resampling.LANCZOS).save(run / first_stills[phase], quality=94)
                    seen_stills.add(phase)
                writer.stdin.write(np.asarray(canvas).tobytes())
                if i % 180 == 0 or i == len(stamps) - 1:
                    print(f'Rendered {i + 1}/{len(stamps)}', flush=True)
    finally:
        writer.stdin.close()
        status = writer.wait()
    if status:
        raise RuntimeError(f'ffmpeg returned {status}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execution', type=Path, required=True)
    parser.add_argument('--a1', type=Path, required=True)
    parser.add_argument('--fps', type=int, default=24)
    render(parser.parse_args())


if __name__ == '__main__':
    main()
