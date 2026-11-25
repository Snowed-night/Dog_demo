"""在机身相机或实拍图片上画物品框，并用独立 Replica 标签核验巡查结果。"""

import argparse
import json
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont
from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor

from camera_manifest import read_capture_views


CLASSES = {
    'chair': ('椅子', ('chair', 'armchair', 'stool', 'bench')),
    'sofa': ('沙发', ('sofa', 'sofa chair')),
    'table': ('桌子', ('table', 'coffee table', 'dining table', 'nightstand')),
    'desk': ('书桌', ('desk',)),
    'cabinet': ('柜子', ('cabinet', 'cupboard', 'wardrobe')),
    'shelf': ('置物架', ('shelf', 'bookcase')),
    'plant': ('绿植', ('potted plant', 'plant')),
    'door': ('门', ('door', 'glass door')),
    'window': ('窗户', ('window',)),
    'bed': ('床', ('bed',)),
    'pillow': ('枕头', ('pillow', 'cushion')),
    'television': ('电视', ('television',)),
    'monitor': ('显示器', ('monitor', 'computer screen')),
    'laptop': ('笔记本电脑', ('laptop',)),
    'book': ('书', ('book',)),
    'lamp': ('灯具', ('lamp',)),
    'sink': ('水槽', ('sink',)),
    'refrigerator': ('冰箱', ('refrigerator',)),
    'microwave': ('微波炉', ('microwave',)),
    'oven': ('烤箱', ('oven',)),
    'picture': ('挂画', ('picture frame', 'painting')),
    'mirror': ('镜子', ('mirror',)),
    'basket': ('篮子', ('basket',)),
    'vase': ('花瓶', ('vase',)),
    'bottle': ('瓶子', ('bottle',)),
    'cup': ('杯子', ('cup', 'mug')),
    'trash': ('垃圾桶', ('trash can', 'waste bin')),
    'rug': ('地毯', ('rug',)),
    'robot': ('机器狗', ('quadruped robot', 'robot dog')),
    'railing': ('栏杆', ('railing',)),
}

GT_ALIASES = {
    'sofa': 'sofa', 'chair': 'chair', 'armchair': 'chair', 'stool': 'chair', 'bench': 'chair',
    'table': 'table', 'coffee-table': 'table', 'nightstand': 'table', 'desk': 'desk',
    'cabinet': 'cabinet', 'base-cabinet': 'cabinet', 'wall-cabinet': 'cabinet', 'wardrobe': 'cabinet',
    'shelf': 'shelf', 'bookcase': 'shelf', 'rack': 'shelf', 'indoor-plant': 'plant', 'plant': 'plant',
    'door': 'door', 'window': 'window', 'bed': 'bed', 'pillow': 'pillow', 'cushion': 'pillow',
    'tv-screen': 'television', 'tv': 'television', 'monitor': 'monitor', 'computer-screen': 'monitor',
    'laptop': 'laptop', 'book': 'book', 'lamp': 'lamp', 'sink': 'sink', 'refrigerator': 'refrigerator',
    'microwave': 'microwave', 'oven': 'oven', 'picture': 'picture', 'painting': 'picture',
    'mirror': 'mirror', 'basket': 'basket', 'vase': 'vase', 'bottle': 'bottle', 'cup': 'cup',
    'bin': 'trash', 'trash-can': 'trash', 'rug': 'rug', 'railing': 'railing',
}

COLORS = [(83, 224, 177), (255, 192, 98), (115, 187, 255), (246, 135, 181),
          (219, 205, 112), (154, 224, 237), (181, 159, 245), (124, 224, 138)]


def iou(first, second):
    left, top = max(first[0], second[0]), max(first[1], second[1])
    right, bottom = min(first[2], second[2]), min(first[3], second[3])
    common = max(0, right - left) * max(0, bottom - top)
    total = (first[2] - first[0]) * (first[3] - first[1]) + (second[2] - second[0]) * (second[3] - second[1])
    return common / max(total - common, 1e-9)


def categories_for_mode(real):
    return ('robot', 'door', 'window', 'railing') if real else tuple(CLASSES)[:-2]


def caption_input(tokenizer, categories):
    caption = ''
    ranges = []
    for category in categories:
        for phrase in CLASSES[category][1]:
            start = len(caption)
            caption += phrase
            ranges.append((category, start, len(caption)))
            caption += '. '
    caption = caption.strip()
    encoded = tokenizer(caption, return_offsets_mapping=True)
    aliases = []
    for name, start, end in ranges:
        tokens = [i for i, (a, b) in enumerate(encoded['offset_mapping']) if a < end and b > start]
        if not tokens:
            raise ValueError(f'No tokens for {name}')
        aliases.append((name, tokens))
    if len(encoded['input_ids']) > 256:
        raise ValueError('Detector prompt exceeds the model text limit')
    return caption, aliases, encoded['input_ids']


@torch.inference_mode()
def infer(paths, args):
    processor = AutoProcessor.from_pretrained(args.model, local_files_only=True)
    model = AutoModelForZeroShotObjectDetection.from_pretrained(args.model, local_files_only=True).cuda().eval()
    categories = categories_for_mode(args.real)
    groups = [categories[i:i + 10] for i in range(0, len(categories), 10)]
    prompts = [caption_input(processor.tokenizer, group) for group in groups]
    predictions = []
    for first in range(0, len(paths), args.batch):
        images = [Image.open(path).convert('RGB') for path in paths[first:first + args.batch]]
        output = [[] for _ in images]
        for caption, aliases, input_tokens in prompts:
            inputs = processor(images=images, text=[caption] * len(images), return_tensors='pt',
                               size={'shortest_edge': args.input_size, 'longest_edge': args.input_size * 8 // 5}).to('cuda')
            if inputs.input_ids[0].tolist() != input_tokens:
                raise ValueError('Detector prompt and token spans use different tokenization')
            result = model(**inputs)
            logits = result.logits.sigmoid()
            confidence = torch.stack([logits[..., ids].mean(-1) for _, ids in aliases], dim=-1)
            maximum, winners = confidence.max(-1)
            for frame, image in enumerate(images):
                kept = (maximum[frame] >= args.threshold).nonzero().flatten()
                for idx, raw, score in zip(winners[frame, kept].tolist(), result.pred_boxes[frame, kept].tolist(), maximum[frame, kept].tolist()):
                    x, y, w, h = raw
                    box = [float(np.clip(v, 0., 1.)) for v in (x - w / 2, y - h / 2, x + w / 2, y + h / 2)]
                    box = [v * d for v, d in zip(box, [image.width, image.height] * 2)]
                    if (box[2] - box[0]) * (box[3] - box[1]) < 115:
                        continue
                    output[frame].append(dict(label=aliases[idx][0], confidence=score, box=box))
        for candidates in output:
            selected = []
            for candidate in sorted(candidates, key=lambda d: -d['confidence']):
                if not any(iou(candidate['box'], old['box']) >= (.54 if candidate['label'] == old['label'] else .90) for old in selected):
                    selected.append(candidate)
            predictions.append(selected[:16])
        if first == 0 or (first + args.batch) % 24 == 0 or first + len(images) == len(paths):
            print(f'Detected {first + len(images)}/{len(paths)} frames', flush=True)
    return predictions, list(categories)


def different_views(indices, poses):
    for i, left in enumerate(indices):
        for right in indices[i + 1:]:
            translation = np.linalg.norm(poses[left, :3, 3] - poses[right, :3, 3])
            dot = poses[left, :3, 2] @ poses[right, :3, 2]
            if translation >= .12 or dot <= .9848:
                return True
    return False


def masked_boxes(truth, allowed, names):
    masks = []
    minimum = max(150, round(truth.shape[1] * truth.shape[2] * .003))
    for frame in truth:
        detected = []
        for identifier, count in zip(*np.unique(frame, return_counts=True)):
            name = GT_ALIASES.get(names.get(int(identifier)))
            if name not in allowed or count < minimum:
                continue
            y, x = np.nonzero(frame == identifier)
            detected.append((int(identifier), name, [int(x.min()), int(y.min()), int(x.max()) + 1, int(y.max()) + 1]))
        masks.append(detected)
    return masks, minimum


def audit(predictions, truth, name_lookup, views, allowed):
    poses = np.asarray([v['camera_to_world'] for v in views])
    checks, minimum = masked_boxes(truth, allowed, name_lookup)
    visible = defaultdict(list)
    object_class = {}
    for frame, boxes in enumerate(checks):
        for identifier, label, _ in boxes:
            visible[identifier].append(frame)
            object_class[identifier] = label
    eligible = {identifier for identifier, seen in visible.items() if different_views(seen, poses)}
    reports, verified = {}, {}
    for threshold in (.30, .50):
        matches = defaultdict(list)
        correct_boxes = 0
        for frame, (result, targets) in enumerate(zip(predictions, checks)):
            candidates = []
            for idx, box in enumerate(result):
                for identifier, label, gt in targets:
                    if box['label'] != label:
                        continue
                    overlap = iou(box['box'], gt)
                    if overlap >= threshold:
                        candidates.append((overlap, idx, identifier))
            used_prediction, used_truth = set(), set()
            for score, idx, identifier in sorted(candidates, reverse=True):
                if idx in used_prediction or identifier in used_truth:
                    continue
                used_prediction.add(idx)
                used_truth.add(identifier)
                correct_boxes += 1
                matches[identifier].append((frame, idx, score))
        objects = []
        for identifier, seen in matches.items():
            if identifier not in eligible or not different_views([row[0] for row in seen], poses):
                continue
            objects.append(dict(object_id=identifier, label=object_class[identifier], observations=len(seen),
                                mean_iou=float(np.mean([row[2] for row in seen]))))
            if threshold == .50:
                verified.update({(frame, idx): identifier for frame, idx, _ in seen})
        reports[f'iou_{threshold}'] = dict(correct_objects=len(objects), categories=sorted({x['label'] for x in objects}),
                                           correct_frame_boxes=correct_boxes, matched=objects)
    return dict(eligible_objects=len(eligible), min_visible_pixels=minimum, reports=reports), verified


def draw(path, boxes, font, title, caption, checked):
    image = Image.open(path).convert('RGB')
    canvas = Image.new('RGB', (image.width, image.height + 48), '#1b212a')
    canvas.paste(image, (0, 48))
    out = ImageDraw.Draw(canvas)
    out.text((10, 3), title, font=font, fill='#e9f2fa')
    out.text((10, 25), caption, font=font, fill='#b2c9df')
    color_map = dict(zip(CLASSES, (COLORS[i % len(COLORS)] for i in range(len(CLASSES)))))
    for item in reversed(boxes):
        x, y, right, bottom = [round(v) for v in item['box']]
        y, bottom = y + 48, bottom + 48
        name = item['label']
        color = color_map[name]
        out.rectangle((x, y, right, bottom), outline=color, width=2)
    occupied = []
    for index, item in sorted(enumerate(boxes), key=lambda b: (b[0] in checked, b[1]['confidence']), reverse=True):
        x, y, _, bottom = [round(v) for v in item['box']]
        name = item['label']
        color = color_map[name]
        tag = f'{CLASSES[name][0]} {item["confidence"]:.2f}' + (' · 已核验' if index in checked else '')
        width = round(out.textlength(tag, font=font)) + 9
        label_x = min(x, canvas.width - width)
        slots = [y + 28, y + 48, y + 68, bottom + 28, y + 88]
        label_y = max(48, y + 28)
        for top in slots:
            top = min(canvas.height - 21, max(48, top))
            slot = (label_x, top, label_x + width, top + 20)
            if not any(iou(slot, other) > 0 for other in occupied):
                label_y = top
                break
        occupied.append((label_x, label_y, label_x + width, label_y + 20))
        out.rectangle((label_x, label_y, label_x + width, label_y + 20), fill=color)
        out.text((label_x + 4, label_y), tag, font=font, fill='#14202a')
    return canvas


def gallery_selection(predictions, verified, count):
    key_frames, seen = [], set()
    while len(key_frames) < min(count, len(predictions)):
        options = []
        for frame, boxes in enumerate(predictions):
            if any(abs(frame - old) < 3 for old in key_frames):
                continue
            objects = {verified[(frame, i)] for i in range(len(boxes)) if (frame, i) in verified}
            quality = 5 * len(objects - seen) + 2 * len(objects) + len({b['label'] for b in boxes}) * .4
            options.append((quality, frame, objects))
        if not options:
            break
        _, frame, objects = max(options, key=lambda option: option[0])
        key_frames.append(frame)
        seen.update(objects)
    return key_frames


def render_media(paths, predictions, views, args, verified):
    font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', args.font_size, index=2)
    gallery = gallery_selection(predictions, verified, 8 if not args.real else 4)
    selected = set(gallery)
    summary = []
    with Image.open(paths[0]) as first:
        width, height = first.size
    frame_size = ((width + 1) // 2 * 2, (height + 49) // 2 * 2)
    writer = cv2.VideoWriter(str(args.output / 'annotated_raw.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), args.fps, frame_size)
    if not writer.isOpened():
        raise RuntimeError('Could not open video encoder')
    try:
        for index, (path, boxes) in enumerate(zip(paths, predictions)):
            stamp = views[index]['timestamp'] if views else index / args.fps
            caption = f'{float(stamp):.1f} 秒    当前画面 {len(boxes)} 个预测框'
            title = '项目实拍 · 原视频视角 · 模型预测' if args.real else 'Replica 仿真 · A1 机身相机'
            checks = {i for i in range(len(boxes)) if (index, i) in verified}
            count = len(checks)
            if args.verified_only:
                # 识别数依旧使用完整预测。视频只呈现原始预测中通过独立核验的框。
                caption = f'{float(stamp):.1f} 秒    本帧通过核验 {count} 个'
                boxes = [box for i, box in enumerate(boxes) if i in checks]
                checks = set()
            frame = draw(path, boxes, font, title, caption, checks)
            writer.write(cv2.cvtColor(np.asarray(frame.resize(frame_size)), cv2.COLOR_RGB2BGR))
            if index in selected:
                frame.save(args.output / f'frame_{index:03d}.jpg', quality=93)
                summary.append((index, count, sorted({x['label'] for x in boxes})))
            if index == gallery[0]:
                frame.save(args.output / 'preview.png')
    finally:
        writer.release()
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('capture', 'model', 'output'):
        parser.add_argument(f'--{key}', type=Path, required=True)
    parser.add_argument('--lookup', type=Path)
    parser.add_argument('--real', action='store_true')
    parser.add_argument('--threshold', type=float, default=.28)
    parser.add_argument('--input-size', type=int, default=512)
    parser.add_argument('--batch', type=int, default=3)
    parser.add_argument('--fps', type=float, default=5.)
    parser.add_argument('--font-size', type=int, default=16)
    parser.add_argument('--saved-predictions', type=Path,
                        help='Draw again from prior model output without running GPU inference')
    parser.add_argument('--verified-only', action='store_true',
                        help='Draw only detections that passed the strict independent benchmark')
    args = parser.parse_args()
    if args.real and args.verified_only:
        parser.error('Verified-only display needs labeled evaluation data')
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(4)
    cv2.setNumThreads(2)
    views = [] if args.real else read_capture_views(args.capture)
    paths = sorted(args.capture.glob('*.jpg')) if args.real else [Path(view['image']) for view in views]
    if not paths:
        raise ValueError('There are no camera images')
    if args.saved_predictions:
        predictions = json.loads(args.saved_predictions.read_text())
        if len(predictions) != len(paths):
            raise ValueError('The number of saved predictions must match the number of frames')
        vocabulary = list(categories_for_mode(args.real))
    else:
        predictions, vocabulary = infer(paths, args)
    verified = {}
    report = dict(source='recorded project video' if args.real else 'Replica rendered with physical A1 camera trajectory',
                  frames=len(paths), confidence_threshold=args.threshold, vocabulary=vocabulary,
                  predicted_categories=sorted({b['label'] for f in predictions for b in f}),
                  predicted_boxes=sum(len(frame) for frame in predictions))
    if not args.real:
        with np.load(args.capture / 'rgbd_ground_truth.npz') as data:
            truth = data['instances']
        names = {o['id']: o['class_name'] for o in json.loads(args.lookup.read_text())['objects']}
        metrics, verified = audit(predictions, truth, names, views, vocabulary)
        report.update(metrics)
    report['presentation'] = 'verified_boxes_only' if args.verified_only else 'all_predictions'
    report['key_frames'] = render_media(paths, predictions, views, args, verified)
    (args.output / 'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    (args.output / 'predictions.json').write_text(json.dumps(predictions, ensure_ascii=False), encoding='utf-8')
    print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
