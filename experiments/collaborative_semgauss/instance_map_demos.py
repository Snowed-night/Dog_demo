"""用同一个实测对象地图检验跨房间指令和单实例语义编辑。"""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from banana_door_scene import banana_model


FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
ROOM = {'living': '玄关', 'kitchen': '客厅'}


def select(objects, observer, room=None, active=None):
    choices = [item for item in objects if item['label'] == 'banana' and (room is None or item['room'] == room)
               and (active is None or item['id'] in active)]
    return min(choices, key=lambda item: np.linalg.norm(np.asarray(item['center'][:2]) - observer)) if choices else None


def render(model, state):
    with mujoco.Renderer(model, width=768, height=432) as renderer:
        renderer.update_scene(state, camera='house_overview')
        return Image.fromarray(renderer.render().copy())


def projected(model, state, coordinate):
    camera = model.camera('house_overview')
    location = state.cam_xpos[camera.id]
    axes = state.cam_xmat[camera.id].reshape(3, 3)
    target = (np.asarray(coordinate) - location) @ axes
    focal = 432 / (2 * np.tan(np.deg2rad(float(camera.fovy[0]) / 2)))
    return 384 + focal * target[0] / -target[2], 216 - focal * target[1] / -target[2]


def card(screenshot, model, state, title, labels):
    canvas = Image.new('RGB', (768, 482), '#17202a')
    canvas.paste(screenshot, (0, 50))
    pen = ImageDraw.Draw(canvas, 'RGBA')
    font = ImageFont.truetype(FONT, 24, index=2)
    small = ImageFont.truetype(FONT, 20, index=2)
    pen.text((15, 8), title, font=font, fill='#e9f5ff')
    for item, text, color in labels:
        u, v = projected(model, state, item['center'])
        v += 50
        pen.ellipse((u - 9, v - 9, u + 9, v + 9), outline=color, width=3)
        text_width = pen.textlength(text, font=small)
        x = max(8, min(u - 20, 745 - text_width))
        y = max(53, v - 46)
        pen.rounded_rectangle((x, y, x + text_width + 15, y + 32), radius=7, fill=(26, 37, 47, 228))
        pen.text((x + 7, y + 1), text, font=small, fill=color)
    return canvas


def cards(output, row):
    fitted = [card.resize((640, 402), Image.Resampling.LANCZOS) for card in row]
    image = Image.new('RGB', (640 * len(row), 402), 'black')
    for index, frame in enumerate(fitted):
        image.paste(frame, (index * 640, 0))
    image.save(output, quality=95)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('execution', 'a1', 'output'):
        parser.add_argument(f'--{field}', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    inventory = json.loads((args.execution / 'semantic_inventory.json').read_text(encoding='utf-8'))
    trajectory = json.loads((args.execution / 'fetch_mission.json').read_text())
    objects = inventory['objects']
    from_entry = np.asarray(trajectory['events'][0]['robot_xy'])
    from_lounge = np.asarray(next(e['robot_xy'] for e in trajectory['events'] if e['phase'] == 'ALIGN_OBJECT'))
    model = banana_model(args.a1, args.execution / 'scene_assets')
    state = mujoco.MjData(model)
    with np.load(args.execution / 'physics_replay.npz') as replay:
        state.qpos[:] = replay['qpos'][0]
    mujoco.mj_forward(model, state)
    # 独立参考来自物理场景中的香蕉中心。检索方法只读语义地图和机器狗位置。
    reference = {'living': np.mean([state.geom(f'banana{i}').xpos for i in range(10)], axis=0),
                 'kitchen': state.body('banana_object').xpos.copy()}
    rows = []
    for camera_side, location in [('living', from_entry), ('kitchen', from_lounge)]:
        for requested_room, truth in reference.items():
            nearest = select(objects, location)
            room_aware = select(objects, location, requested_room)
            row = dict(start_room=ROOM[camera_side], requested_room=ROOM[requested_room],
                       nearest_room=ROOM[nearest['room']], chosen_room=ROOM[room_aware['room']],
                       class_only_matches=bool(np.linalg.norm(nearest['center'] - truth) <= .115),
                       room_binding_matches=bool(np.linalg.norm(room_aware['center'] - truth) <= .115))
            rows.append(row)
    class_hits = sum(r['class_only_matches'] for r in rows)
    room_hits = sum(r['room_binding_matches'] for r in rows)
    screenshot = render(model, state)
    err, good = select(objects, from_entry), select(objects, from_entry, 'kitchen')
    cards(args.output / 'room_query.jpg', [
        card(screenshot, model, state, '指令：去客厅拿香蕉  /  仅按类别和距离', [(err, '误选玄关香蕉', '#ff886f')]),
        card(screenshot, model, state, '同一句指令  /  地图加入房间条件', [(good, '选中客厅香蕉', '#6fe0ad')]),
    ])
    points = args.execution / 'semantic_surfels.npz'
    with np.load(points) as read:
        original = {key: read[key] for key in read.files}
    banana_ids = [item['id'] for item in objects if item['label'] == 'banana']
    remove_all = np.isin(original['object_id'], banana_ids)
    remove_one = original['object_id'] == good['id']
    altered = dict(original, object_id=np.where(remove_one, -1, original['object_id']))
    np.savez_compressed(args.output / 'instance_semantics_removed.npz', **altered)
    with np.load(args.output / 'instance_semantics_removed.npz') as edited:
        same_geometry = all(np.array_equal(original[key], edited[key]) for key in ('means', 'scale', 'opacity', 'rgb'))
        only_requested_changed = np.array_equal(edited['object_id'] == -1, remove_one)
        still_available = set(np.unique(edited['object_id'])) - {-1}
    active_after_global = set(np.unique(original['object_id'][~remove_all]))
    unaffected_object = select(objects, from_entry, 'living', still_available)
    if not (same_geometry and only_requested_changed and unaffected_object is not None):
        raise RuntimeError('The map edit does not preserve the other object and geometry')
    cards(args.output / 'instance_cleanup.jpg', [
        card(screenshot, model, state, '原地图', [(err, '玄关香蕉', '#ade2ef'), (good, '客厅香蕉', '#ade2ef')]),
        card(screenshot, model, state, '按类别删除香蕉语义', [(err, '标签已删除', '#f3a88c'), (good, '标签已删除', '#f3a88c')]),
        card(screenshot, model, state, '只清除客厅那根香蕉的语义', [(err, '玄关仍可查询', '#6fe0ad'), (good, '客厅标签清除', '#f3a88c')]),
    ])
    summary = dict(room_queries=dict(queries=rows, count=len(rows), class_only_hits=class_hits, room_aware_hits=room_hits),
                   object_edit=dict(gaussian_positions_colors_scales_unchanged=same_geometry,
                                    class_removal_gaussians=int(remove_all.sum()), instance_removal_gaussians=int(remove_one.sum()),
                                    class_removal_retains_other_banana=select(objects, from_entry, 'living', active_after_global) is not None,
                                    instance_removal_retains_other_banana=unaffected_object is not None,
                                    retained_banana_gaussians=int(np.count_nonzero(altered['object_id'] == unaffected_object['id'])),
                                    removed_banana_still_queryable=select(objects, from_entry, 'kitchen', still_available) is not None))
    (args.output / 'instance_results.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
