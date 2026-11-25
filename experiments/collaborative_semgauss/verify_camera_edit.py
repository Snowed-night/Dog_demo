"""复核清除语义前后的相机视图，并生成可对照的识别录像。"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from camera_manifest import read_capture_views


COLORS = np.array([(135, 189, 248), (226, 184, 109), (178, 153, 218), (69, 223, 146),
                   (255, 121, 100), (128, 133, 255), (255, 192, 56), (76, 206, 238),
                   (255, 116, 190), (155, 219, 108), (237, 150, 215), (117, 215, 195)], dtype=np.uint8)
STRUCTURE = {'wall', 'floor', 'ceiling'}


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def edit_statistics(truth, before, after, attempts):
    rows = []
    edited_ids = {attempt['object_id'] for attempt in attempts if attempt['gaussians'] > 0}
    collateral = ~np.isin(truth, list(edited_ids)) & (before >= 0) & (truth > 0)
    for edit in attempts:
        # 只使用独立的实例标注衡量变化，原编辑步骤未读取这些评测掩膜。
        mask = truth == edit['object_id']
        category = edit['category']
        eligible = int(mask.sum())
        seen_before = int(np.count_nonzero(mask & (before == category)))
        seen_after = int(np.count_nonzero(mask & (after == category)))
        reduction = (seen_before - seen_after) / max(seen_before, 1)
        before_fraction, after_fraction = seen_before / max(eligible, 1), seen_after / max(eligible, 1)
        rows.append({**edit, 'truth_pixels': eligible, 'prior_map_pixels': seen_before, 'remaining_map_pixels': seen_after,
                     'fraction_removed': reduction, 'before_fraction': before_fraction, 'after_fraction': after_fraction,
                     'cleared': edit['gaussians'] > 0 and before_fraction >= .15 and reduction >= .80 and after_fraction <= .10})
    return rows, dict(non_target_reference_pixels=int(collateral.sum()),
                      changed_non_target_reference_pixels=int(np.count_nonzero(collateral & (before != after))))


def overlay(rgb, classes, visible):
    colored = np.zeros_like(rgb)
    valid = np.isin(classes, visible)
    colored[valid] = COLORS[classes[valid]]
    image = rgb.copy()
    image[valid] = (image[valid] * .54 + colored[valid] * .46).astype(np.uint8)
    return image


def panel(rgb, header, text):
    height, width = rgb.shape[:2]
    canvas = np.full((height + 47, width, 3), (23, 29, 40), np.uint8)
    canvas[44:height + 44] = rgb
    cv2.putText(canvas, header, (10, 17), cv2.FONT_HERSHEY_SIMPLEX, .46, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(canvas, text, (10, 34), cv2.FONT_HERSHEY_SIMPLEX, .38, (206, 220, 233), 1, cv2.LINE_AA)
    return canvas


def media(output, views, truth, predictions, before, after, report, edits):
    colors = [i for i, label in enumerate(report['labels']) if label not in STRUCTURE]
    matched = report['results']['camera_map']['iou_0.5']['matched']
    target_ids = [item['object_id'] for item in edits if item['gaussians'] > 0]
    weights = np.zeros(len(views))
    for edit in edits:
        region = truth == edit['object_id']
        weights += ((before == edit['category']) & region & (after != edit['category'])).sum(axis=(1, 2))
    best = int(weights.argmax()) if weights.max() > 0 else len(views) - 1
    height, width = views[0]['height'], views[0]['width']
    frame_height = (height + 48) // 2 * 2
    video = cv2.VideoWriter(str(output / 'camera_benchmark_raw.mp4'), cv2.VideoWriter_fourcc(*'mp4v'),
                            5, (width * 3, frame_height))
    if not video.isOpened():
        raise RuntimeError('No usable video codec')
    try:
        for index, view in enumerate(views):
            image = cv2.cvtColor(cv2.imread(view['image']), cv2.COLOR_BGR2RGB)
            labeled = overlay(image, predictions['labels'][index], colors)
            visible = []
            for item in matched:
                track_id = item['track_id']
                y, x = np.where(predictions['instances'][index] == track_id)
                if len(x) < 300:
                    continue
                color = tuple(int(v) for v in COLORS[report['labels'].index(item['label'])])
                cv2.rectangle(labeled, (int(x.min()), int(y.min())), (int(x.max()), int(y.max())), color, 2)
                cv2.putText(labeled, item['label'], (int(x.min()), max(15, int(y.min()) - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, .43, color, 2, cv2.LINE_AA)
                if index in item['frames']:
                    visible.append(item['label'])
            canvas = np.hstack([panel(image, 'Robot RGB camera', f'Simulation time {view["timestamp"]:.1f} s'),
                                panel(labeled, 'RGB + semantic map', ', '.join(dict.fromkeys(visible)) or 'Object proposals'),
                                panel(overlay(image, after[index], colors), 'Edited 3D map', 'Geometry retained')])
            canvas = cv2.copyMakeBorder(canvas, 0, frame_height - canvas.shape[0], 0, 0, cv2.BORDER_CONSTANT)
            video.write(cv2.cvtColor(canvas, cv2.COLOR_RGB2BGR))
            if index == best:
                roi = np.isin(truth[index], target_ids)
                pure_before = np.where(roi, before[index], -1)
                pure_after = np.where(roi, after[index], -1)
                comparison = np.hstack([panel(image, 'Robot RGB', f'Simulation time {view["timestamp"]:.1f} s'),
                                        panel(overlay(image, pure_before, colors), 'Map before edit', 'Object evaluation regions'),
                                        panel(overlay(image, pure_after, colors), 'Map after edit', 'Same RGB and geometry')])
                cv2.imwrite(str(output / 'semantic_edit_comparison.png'), cv2.cvtColor(comparison, cv2.COLOR_RGB2BGR))
                cv2.imwrite(str(output / 'recognition_preview.png'), cv2.cvtColor(canvas, cv2.COLOR_RGB2BGR))
    finally:
        video.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('capture', 'original', 'before', 'after', 'output'):
        parser.add_argument(f'--{name}', type=Path, required=True)
    args = parser.parse_args()
    views = read_capture_views(args.capture)
    report = read(args.output / 'recognition.json')
    evaluated_fields = ('xyz', 'scales', 'rotations', 'opacity')
    with np.load(args.original) as original, np.load(args.output / 'map_semantics_cleared.npz') as edited:
        mask = edited['cleared_semantics']
        shape_unchanged = all(np.array_equal(original[key], edited[key]) for key in evaluated_fields)
        features_unchanged_elsewhere = np.array_equal(original['features'][~mask], edited['features'][~mask])
        all_zero = not np.any(edited['features'][mask])
    if not (shape_unchanged and features_unchanged_elsewhere and all_zero):
        raise RuntimeError('The edit unexpectedly changed geometry or non-selected embeddings')
    with np.load(args.before) as prior, np.load(args.after) as post, np.load(args.capture / 'rgbd_ground_truth.npz') as gt:
        prior_labels, remaining_labels, truth = prior['labels'], post['labels'], gt['instances']
    edits, collateral = edit_statistics(truth, prior_labels, remaining_labels, report['edits'])
    report.update(edit_validation=dict(attempted=len(edits), cleared=sum(e['cleared'] for e in edits),
                                       gaussian_count=len(mask), geometry_identical=shape_unchanged,
                                       unselected_features_identical=features_unchanged_elsewhere,
                                       zeroed_gaussians=int(mask.sum()), edits=edits, **collateral))
    (args.output / 'benchmark.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    with np.load(args.output / 'camera_predictions.npz') as predictions:
        media(args.output, views, truth, predictions, prior_labels, remaining_labels, report, edits)
    print(json.dumps(report['edit_validation'], ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
