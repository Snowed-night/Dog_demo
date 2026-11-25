"""准备标定图像、两路视角和冻结的 DINOv3 特征。"""

import argparse
import json
import struct
import sys
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image


def read_views(scene, split):
    camera = json.loads((scene / f'transforms_{split}.json').read_text())
    views = []
    for frame in camera['frames']:
        image = scene / frame['file_path']
        if not image.suffix:
            image = image.with_suffix('.png')
        if not image.is_file():
            image = scene / 'images' / image.name
        c2w = np.asarray(frame['transform_matrix'], dtype=np.float32)
        # NeRF 的 OpenGL 相机向 -Z 看。高斯渲染使用 OpenCV 的 +Z 光轴。
        w2c = np.linalg.inv(c2w @ np.diag([1, -1, -1, 1]))
        with Image.open(image) as rgb:
            original_width, original_height = rgb.size
        intrinsic = {**camera, **frame}
        fx = intrinsic.get('fl_x')
        if fx is None:
            fx = original_width / (2 * np.tan(intrinsic['camera_angle_x'] / 2))
        fy = intrinsic.get('fl_y', fx)
        views.append(dict(
            name=image.stem, image=str(image),
            mask=str(scene / 'semantic' / f'{image.stem}.npy'),
            depth=str(scene / 'depth' / f'{image.stem}.npy'),
            width=original_width, height=original_height, world_to_camera=w2c.tolist(),
            c2w_position=c2w[:3, 3].tolist(),
            intrinsics=[fx, fy, intrinsic.get('cx', (original_width - 1) / 2),
                        intrinsic.get('cy', (original_height - 1) / 2)],
        ))
    if not views:
        raise ValueError(f'No views found for {split}')
    return views


def uniform(views, count):
    if count > len(views):
        raise ValueError(f'Requested {count} views, only {len(views)} available')
    ids = np.linspace(0, len(views) - 1, count).round().astype(int)
    return [views[i] for i in ids]


def select_views(scene, per_source, n_eval, source_manifest):
    train, held_out = read_views(scene, 'train'), read_views(scene, 'test')
    if {v['name'] for v in train} & {v['name'] for v in held_out}:
        raise ValueError('Training and held-out names overlap')
    if source_manifest:
        sources = json.loads(source_manifest.read_text(encoding='utf-8'))
        a = [v for v in train if sources.get(v['name']) == 'A']
        b = [v for v in train if sources.get(v['name']) == 'B']
        grouping = 'supplied_camera_ids'
    else:
        # Replica 中按相机 X 坐标划成两路，同一路内保留采集序号顺序。
        threshold = np.median([v['c2w_position'][0] for v in train])
        a = [v for v in train if v['c2w_position'][0] <= threshold]
        b = [v for v in train if v['c2w_position'][0] > threshold]
        grouping = f'replica_virtual_streams_x_median={threshold:.6f}'
    a, b = uniform(a, 2 * per_source), uniform(b, per_source)
    for name, views in [('A', a), ('B', b), ('test', held_out)]:
        for view in views:
            view['source'] = name
    # 原型、PCA 和两种训练条件共同使用训练数据，测试视角只供评测。
    return dict(
        grouping=grouping, a=a, b=b, held_out=uniform(held_out, n_eval),
        single=[v['name'] for v in a], collaborative=[v['name'] for v in a[::2] + b],
    )


def native_dinov3(weights, source):
    sys.path.insert(0, str(source))
    from dinov3.hub.backbones import dinov3_vitb16

    # 本地文件是 HF 格式的纯 FP32 safetensors，转换为同一官方 ViT 的参数命名。
    model = dinov3_vitb16(pretrained=False)
    with (weights / 'model.safetensors').open('rb') as stream:
        length = struct.unpack('<Q', stream.read(8))[0]
        if length > 10_000_000:
            raise ValueError('Unexpectedly large safetensors header')
        header = json.loads(stream.read(length))
        tensors = {}
        for key, spec in header.items():
            if key == '__metadata__':
                continue
            if spec['dtype'] != 'F32':
                raise ValueError('Native conversion expects the original FP32 ViT-B/16 checkpoint')
            start, end = spec['data_offsets']
            stream.seek(8 + length + start)
            array = np.frombuffer(stream.read(end - start), dtype='<f4').copy().reshape(spec['shape'])
            tensors[key] = torch.from_numpy(array)

    translated = {
        'cls_token': tensors['embeddings.cls_token'],
        'storage_tokens': tensors['embeddings.register_tokens'],
        'mask_token': tensors['embeddings.mask_token'].reshape(1, -1),
        'patch_embed.proj.weight': tensors['embeddings.patch_embeddings.weight'],
        'patch_embed.proj.bias': tensors['embeddings.patch_embeddings.bias'],
        'norm.weight': tensors['norm.weight'], 'norm.bias': tensors['norm.bias'],
    }
    for i in range(12):
        old, new = f'layer.{i}.', f'blocks.{i}.'
        def tensor(name):
            return tensors[old + name]
        translated[new + 'attn.qkv.weight'] = torch.cat([tensor(f'attention.{key}_proj.weight') for key in 'qkv'])
        translated[new + 'attn.qkv.bias'] = torch.cat([tensor('attention.q_proj.bias'),
                                                     torch.zeros_like(tensor('attention.q_proj.bias')),
                                                     tensor('attention.v_proj.bias')])
        for source_name, target_name in [('attention.o_proj', 'attn.proj'), ('mlp.up_proj', 'mlp.fc1'),
                                         ('mlp.down_proj', 'mlp.fc2'), ('norm1', 'norm1'), ('norm2', 'norm2')]:
            for suffix in ('weight', 'bias'):
                translated[new + target_name + '.' + suffix] = tensor(source_name + '.' + suffix)
        for index in (1, 2):
            translated[new + f'ls{index}.gamma'] = tensor(f'layer_scale{index}.lambda1')
    load = model.load_state_dict(translated, strict=False)
    expected = {'rope_embed.periods'} | {f'blocks.{i}.attn.qkv.bias_mask' for i in range(12)}
    # RoPE 周期与 K bias 的屏蔽是官方代码已初始化的确定性张量。
    if load.unexpected_keys or set(load.missing_keys) - expected:
        raise ValueError(f'DINOv3 checkpoint mismatch: {load}')
    return model


@torch.inference_mode()
def extract(views, weights, shape, source):
    device = torch.device('cuda')
    model = native_dinov3(weights, source).to(device).eval()
    patch = model.patch_size
    height, width = shape
    if height % patch or width % patch:
        raise ValueError('Image dimensions must be divisible by the DINO patch size')
    mean = torch.tensor([.485, .456, .406], device=device)[None, :, None, None]
    std = torch.tensor([.229, .224, .225], device=device)[None, :, None, None]
    result = {}
    for start in range(0, len(views), 4):
        batch = views[start:start + 4]
        pixels = []
        for view in batch:
            with Image.open(view['image']) as image:
                pixels.append(np.asarray(image.convert('RGB').resize((width, height), Image.Resampling.BICUBIC)))
        rgb = torch.as_tensor(np.stack(pixels), device=device).permute(0, 3, 1, 2).float() / 255
        tokens = model.forward_features((rgb - mean) / std)['x_norm_patchtokens']
        tokens = F.normalize(tokens.reshape(len(batch), height // patch, width // patch, -1), dim=-1)
        result.update({view['name']: token.cpu() for view, token in zip(batch, tokens)})
    return result


def reduce_features(raw, training_names, dimensions):
    # 两个条件共用只用训练帧拟合的 PCA，所有余弦相似度在同一空间里比较。
    train = torch.cat([raw[name].flatten(0, 1)[::2] for name in training_names]).cuda()
    mean = train.mean(dim=0)
    _, _, axes = torch.pca_lowrank(train - mean, q=dimensions + 4, center=False, niter=4)
    axes = axes[:, :dimensions]
    return {
        name: F.normalize((embedding.cuda() - mean) @ axes, dim=-1).half().cpu().numpy()
        for name, embedding in raw.items()
    }, mean.cpu().numpy(), axes.cpu().numpy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--weights', type=Path, required=True)
    parser.add_argument('--dinov3-source', type=Path, default=Path('third_party'),
                        help='Directory containing the official dinov3 Python package')
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--source-manifest', type=Path)
    parser.add_argument('--per-source', type=int, default=12)
    parser.add_argument('--eval-views', type=int, default=12)
    parser.add_argument('--feature-dim', type=int, default=16)
    parser.add_argument('--height', type=int, default=336)
    parser.add_argument('--width', type=int, default=448)
    args = parser.parse_args()
    torch.manual_seed(1123)
    args.cache.mkdir(parents=True, exist_ok=True)
    manifest = select_views(args.scene, args.per_source, args.eval_views, args.source_manifest)
    train = manifest['a'] + manifest['b']
    raw = extract(train + manifest['held_out'], args.weights, (args.height, args.width), args.dinov3_source)
    features, pca_mean, pca_basis = reduce_features(raw, [v['name'] for v in train], args.feature_dim)
    np.savez_compressed(args.cache / 'teacher.npz', **features)
    np.savez_compressed(args.cache / 'teacher_pca.npz', mean=pca_mean, basis=pca_basis)
    manifest.update(scene=str(args.scene), input_width=args.width, input_height=args.height, feature_dim=args.feature_dim)
    (args.cache / 'views.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(f'DINOv3 cached {len(features)} views at dim {args.feature_dim}; {manifest["grouping"]}', flush=True)


if __name__ == '__main__':
    main()
