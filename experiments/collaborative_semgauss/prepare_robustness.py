"""为多场景位姿误差实验固定采样、类别读出数据和 DINO 教师特征。"""

import argparse
import json
from pathlib import Path

import numpy as np
import torch

from prepare import extract, read_views, reduce_features, uniform


def choose_frames(train, held_out, protocol, scene_index):
    count = protocol['observations_per_source']
    classifier_size = protocol['classifier_views']
    rng = np.random.default_rng(protocol['split_seed'] + scene_index)
    order = rng.permutation(len(train)).tolist()
    if len(order) < 3 * count + classifier_size:
        raise ValueError('Insufficient independent training views')
    classifier_ids = order[:classifier_size]
    solo_ids = order[classifier_size:classifier_size + 2 * count]
    a_ids = solo_ids[:count]
    possible = order[classifier_size + 2 * count:]
    locations = np.asarray([v['c2w_position'] for v in train])
    # B 流从不同帧选取，按相机中心和朝向配对以保证正常的跨设备视野重叠。
    directions = np.asarray([v['world_to_camera'][2][:3] for v in train])
    b_ids = []
    for index in a_ids:
        pool = np.asarray(possible)
        cost = np.linalg.norm(locations[pool] - locations[index], axis=1) + .9 * (1 - directions[pool] @ directions[index])
        selected = possible[int(np.argmin(cost))]
        b_ids.append(selected)
        possible.remove(selected)
    for source, ids in [('A', solo_ids), ('B', b_ids), ('classifier', classifier_ids)]:
        for index in ids:
            train[index]['source'] = source
    test = uniform(held_out, protocol['test_views'])
    for view in test:
        view['source'] = 'test'
    views = [train[i] for i in solo_ids + b_ids + classifier_ids] + test
    if len({v['name'] for v in views}) != len(views):
        raise ValueError('Frame identifier overlap across study partitions')
    return dict(views=views, solo=[train[i]['name'] for i in solo_ids], a=[train[i]['name'] for i in a_ids],
                b=[train[i]['name'] for i in b_ids], classifier=[train[i]['name'] for i in classifier_ids],
                test=[v['name'] for v in test])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('protocol', 'storage', 'weights', 'output'):
        parser.add_argument(f'--{key}', type=Path, required=True)
    parser.add_argument('--scene', required=True)
    args = parser.parse_args()
    protocol = json.loads(args.protocol.read_text())
    scene_index, scene = next((i, s) for i, s in enumerate(protocol['scenes']) if s['name'] == args.scene)
    source = args.storage / 'reports' / 'fqec_independent' / scene['views'] / scene['name']
    manifest = choose_frames(read_views(source, 'train'), read_views(source, 'test'), protocol, scene_index)
    manifest.update(scene=args.scene, lookup=str(source / 'object_class_lookup.json'),
                    rgb_geometry=str(args.storage / 'models' / scene['geometry'] / 'point_cloud/iteration_30000/point_cloud.ply'))
    torch.manual_seed(protocol['split_seed'] + scene_index)
    size = protocol['dino_size']
    raw = extract(manifest['views'], args.weights, (size, size), Path('third_party'))
    reduced, _, _ = reduce_features(raw, manifest['classifier'], protocol['feature_dim'])
    args.output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output / 'teacher.npz', **reduced)
    (args.output / 'views.json').write_text(json.dumps(manifest, indent=2))
    print(f'{args.scene}: DINO features for {len(reduced)} views; separate map, readout and test views', flush=True)


if __name__ == '__main__':
    main()
