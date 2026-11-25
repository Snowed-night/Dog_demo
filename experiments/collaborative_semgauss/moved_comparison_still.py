"""把挪动物品的两个真实仿真分支画成抓空与抓取的对照图。"""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from home_showcase_scene import scenic_model
from render_home_showcase import position_camera


FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'


def point_on_image(camera, data, world):
    cam = data.cam_xmat[camera.id].reshape(3, 3)
    point = (world - data.cam_xpos[camera.id]) @ cam
    pixel_scale = 540 / (2 * np.tan(np.deg2rad(float(camera.fovy[0]) / 2)))
    return 480 + pixel_scale * point[0] / -point[2], 270 - pixel_scale * point[1] / -point[2]


def picture(asset, run, title, captured):
    summary = json.loads((run / 'fetch_mission.json').read_text())
    if summary['success'] != captured:
        raise ValueError('Unexpected success state for comparison panel')
    phase, extra = ('LIFT', 1.27) if captured else ('GRASP', .74)
    stamp = next(event['time_s'] for event in summary['events'] if event['phase'] == phase) + extra
    model = scenic_model(asset, run / 'scene_assets', 960, 540)
    data = mujoco.MjData(model)
    with np.load(run / 'physics_replay.npz') as frames:
        idx = int(np.argmin(abs(frames['time'] - stamp)))
        data.qpos[:] = frames['qpos'][idx]
    camera = model.camera('showcase_follow')
    aim = np.array([data.qpos[0] + .16, data.qpos[1] + .03, .45])
    position_camera(model, camera.id, aim + [.45, -1.19, .95], aim)
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, height=540, width=960) as renderer:
        renderer.update_scene(data, camera='showcase_follow')
        photo = Image.fromarray(renderer.render().copy())
    canvas = Image.new('RGB', (960, 594), '#17222d')
    canvas.paste(photo, (0, 54))
    draw = ImageDraw.Draw(canvas, 'RGBA')
    font = ImageFont.truetype(FONT, 28, index=2)
    labels = ImageFont.truetype(FONT, 20, index=2)
    draw.text((17, 7), title, fill='white', font=font)
    cap = data.geom('bottle_cap').xpos
    jaw = data.site('grasp_center').xpos
    markup = [(cap, '水瓶已离开台面', '#6ee4b0')] if captured else [(cap, '水瓶的新位置', '#70c8ff'), (jaw, '夹爪仍对着旧位置', '#ffa68d')]
    for i, (point, name, ink) in enumerate(markup):
        x, y = point_on_image(camera, data, point)
        y += 54
        draw.ellipse((x - 8, y - 8, x + 8, y + 8), outline=ink, width=3)
        offset = 32 if i == 0 else -44
        tag_w = draw.textlength(name, font=labels) + 16
        label_x = max(8, min(x + 13, 948 - tag_w))
        draw.rounded_rectangle((label_x, y + offset, label_x + tag_w, y + offset + 30), radius=5, fill=(19, 30, 39, 230))
        draw.text((label_x + 8, y + offset + 1), name, font=labels, fill=ink)
    return canvas


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('a1', 'old', 'updated', 'output'):
        parser.add_argument(f'--{key}', type=Path, required=True)
    args = parser.parse_args()
    anchors = [picture(args.a1, args.old, '照旧地图抓取：夹空', False),
               picture(args.a1, args.updated, '机身相机更新位置：夹取成功', True)]
    montage = Image.new('RGB', (1920, 594), 'black')
    for index, frame in enumerate(anchors):
        montage.paste(frame, (960 * index, 0))
    montage.save(args.output, quality=94)


if __name__ == '__main__':
    main()
