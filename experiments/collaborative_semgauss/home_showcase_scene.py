"""为语义取物演示生成带客厅、厨房和独立调查相机的 MuJoCo 场景。"""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image

from dog_fetch_demo import TOP, build_model, coords, geom, table


DOOR_X = -.79
DOOR_HALF_WIDTH = .54
FLOOR_BOUNDS = (-2.62, 1.14, -.68, 1.36)
ROOM_NAMES = {'living': '客厅', 'kitchen': '厨房'}


def room_for(xyz):
    return 'living' if xyz[0] < DOOR_X else 'kitchen'


def wood_texture(path):
    # 用确定性纹理模拟木纹；位置任务和颜色检测都不依赖它。
    if path.is_file():
        return
    rng = np.random.default_rng(1207)
    y, x = np.mgrid[:512, :1024]
    wave = 4.1 * np.sin(y * .162 + 2.5 * np.sin(x * .012)) + 2.1 * np.sin(y * .79 + x * .022)
    wave += 1.5 * np.sin(y * 1.87 - .4 * np.cos(x * .053)) + rng.normal(0, 1.15, y.shape)
    plank = y // 32
    grain = np.array([182, 134, 88], dtype=float) + wave[..., None] * [1.0, .83, .72]
    grain += rng.normal(0, 8, 16)[plank, None]
    edge = (y % 32 == 0) | ((x + (plank % 3) * 157) % 512 == 0)
    grain[edge] *= .72
    Image.fromarray(np.clip(grain, 0, 255).astype('uint8')).save(path)


def oriented_camera(world, name, position, look, fovy=48):
    forward = np.asarray(look, dtype=float) - np.asarray(position, dtype=float)
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0., 0., 1.])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    ET.SubElement(world, 'camera', name=name, pos=coords(position), xyaxes=coords([*right, *up]), fovy=str(fovy))


def box(world, name, xyz, size, rgba, contact=False, **other):
    return geom(world, name, 'box', rgba, pos=coords(xyz), size=coords(size),
                contype='1' if contact else '0', conaffinity='1' if contact else '0', **other)


def sphere(world, name, xyz, size, rgba, **other):
    return geom(world, name, 'ellipsoid', rgba, pos=coords(xyz), size=coords(size),
                contype='0', conaffinity='0', **other)


def capsule(world, name, a, b, radius, rgba):
    return geom(world, name, 'capsule', rgba, fromto=coords([*a, *b]), size=str(radius),
                contype='0', conaffinity='0')


def scenic_model(asset, assets_dir, width=768, height=432, extra=None):
    assets_dir = Path(assets_dir).resolve()
    assets_dir.mkdir(parents=True, exist_ok=True)
    wood = assets_dir / 'oak_floor.png'
    wood_texture(wood)

    def customize(root):
        world, assets, visual = (root.find(tag) for tag in ('worldbody', 'asset', 'visual'))
        visual.find('global').attrib.update(offwidth=str(width), offheight=str(height))
        ET.SubElement(visual, 'quality', shadowsize='3072', offsamples='4')
        ET.SubElement(visual, 'headlight', ambient='.23 .23 .22', diffuse='.34 .35 .37', specular='.12 .12 .12')
        ET.SubElement(visual, 'map', znear='.006', zfar='15')
        ET.SubElement(assets, 'texture', name='oak_texture', type='2d', file=str(wood))
        ET.SubElement(assets, 'material', name='oak_material', texture='oak_texture', texrepeat='3 2',
                      specular='.18', shininess='.21', reflectance='.035')
        ET.SubElement(assets, 'material', name='porcelain', specular='.58', shininess='.56')
        ET.SubElement(assets, 'material', name='water_plastic', specular='.49', shininess='.63')
        ET.SubElement(assets, 'material', name='window_light', emission='.61', specular='0')
        world.find("geom[@name='ground']").attrib.update(material='oak_material', rgba='.96 .94 .90 1')
        world.find("geom[@name='back_wall']").attrib.update(pos='-.68 1.43 .85', size='2.4 .055 .85', rgba='.83 .79 .70 1')
        world.find("geom[@name='end_wall']").attrib.update(pos='1.25 .22 .85', size='.054 1.18 .85', rgba='.76 .82 .81 1')
        world.find("geom[@name='pickup_surface']").attrib.update(rgba='.86 .81 .70 1', material='porcelain')
        world.find("geom[@name='drop_surface']").attrib.update(rgba='.55 .37 .24 1')
        world.find("geom[@name='drop_mark']").attrib.update(rgba='.26 .50 .39 1', size='.125 .12 .001')
        for light in world.findall('light'):
            light.attrib.update(pos='-2 -2 6', dir='.20 .25 -1', diffuse='.76 .70 .61', castshadow='true')
        ET.SubElement(world, 'light', pos='1.8 .6 3.8', dir='-.22 -.12 -1', directional='true',
                      diffuse='.31 .37 .45', castshadow='false')

        # 两块隔墙留出真正能通行的门洞。近侧半墙保证跟拍视角可见。
        box(world, 'back_wall_partition_north', [DOOR_X, .985, .85], [.044, .445, .85], '.81 .76 .66 1', True)
        box(world, 'back_wall_partition_south', [DOOR_X, -.689, .30], [.044, .149, .30], '.81 .76 .66 1', True)
        for y in (-DOOR_HALF_WIDTH, DOOR_HALF_WIDTH):
            box(world, 'jamb_' + str(y), [DOOR_X, y, .73], [.061, .030, .73], '.24 .29 .28 1')
        box(world, 'door_header', [DOOR_X, 0, 1.48], [.060, .570, .035], '.24 .29 .28 1')
        box(world, 'threshold', [DOOR_X, 0, .002], [.046, .52, .002], '.59 .49 .35 1')

        # 客厅家具和三类相互区分的物品表面。几何位姿不作为检测输入。
        box(world, 'living_rug', [-1.85, .73, .004], [.75, .565, .004], '.72 .67 .54 1')
        box(world, 'sofa_base', [-2.18, 1.06, .22], [.555, .295, .125], '.65 .62 .53 1', True)
        box(world, 'sofa_back', [-2.18, 1.30, .47], [.556, .074, .25], '.67 .64 .56 1')
        for i, x in enumerate((-2.49, -2.17, -1.85)):
            box(world, f'sofa_seat{i}', [x, 1.012, .357], [.150, .186, .040], '.79 .74 .62 1')
        for i, x in enumerate((-2.69, -1.65)):
            capsule(world, f'sofa_arm{i}', [x, .80, .39], [x, 1.31, .39], .058, '.62 .58 .49 1')
        sphere(world, 'pillow_one', [-2.48, 1.14, .492], [.13, .091, .14], '.51 .54 .45 1')
        sphere(world, 'pillow_two', [-1.86, 1.15, .494], [.128, .099, .133], '.82 .69 .48 1')
        table(world, 'living_table', [-1.235, .756], [.28, .205], TOP, '.52 .36 .22 1')
        sphere(world, 'apple', [-1.322, .710, TOP + .043], [.044, .043, .044], '.89 .055 .070 1', material='porcelain')
        capsule(world, 'apple_stem', [-1.322, .710, .546], [-1.313, .710, .563], .004, '.39 .24 .12 1')
        banana = [(-1.24 + t, .842 + .065 * (t / .105)**2, TOP + .030 + .037 * abs(t / .105))
                  for t in np.linspace(-.105, .105, 11)]
        for i, (a, b) in enumerate(zip(banana, banana[1:])):
            capsule(world, f'banana{i}', a, b, .018, '.99 .78 .05 1')

        # 厨房内摆放待取瓶和近邻水杯，修改视觉外观而保持已验证的瓶体动力学。
        bottle = world.find("body[@name='bottle']")
        bottle.find("geom[@name='bottle_body']").attrib.update(rgba='.84 .87 .80 1', material='water_plastic')
        bottle.find("geom[@name='bottle_shoulder']").attrib.update(rgba='.79 .88 .85 1', material='water_plastic')
        geom(bottle, 'bottle_label', 'cylinder', '.57 .68 .74 1', pos='0 0 .054', size='.0326 .021',
             mass='0', contype='0', conaffinity='0')
        geom(bottle, 'bottle_label_border', 'cylinder', '.87 .92 .88 1', pos='0 0 .080', size='.0325 .003',
             mass='0', contype='0', conaffinity='0')
        geom(world, 'cup_body', 'cylinder', '.09 .81 .44 1', pos=coords([.572, -.186, TOP + .050]),
             size='.036 .050', material='porcelain')
        geom(world, 'cup_rim', 'cylinder', '.88 .94 .89 1', pos=coords([.572, -.186, TOP + .102]), size='.037 .003',
             contype='0', conaffinity='0', material='porcelain')
        cup = [(.609 + .024 * np.sin(a), -.186, TOP + .052 + .028 * np.cos(a)) for a in np.linspace(0, np.pi, 11)]
        for i, (a, b) in enumerate(zip(cup, cup[1:])):
            capsule(world, f'cup_handle{i}', a, b, .006, '.09 .81 .44 1')

        # 厨房台面、柜体、窗框和光源，都避开实际底盘通道。
        for i, x in enumerate((-.40, .01, .42, .83)):
            box(world, f'kitchen_door{i}', [x, 1.241, .354], [.194, .160, .309], '.37 .48 .47 1', True)
            capsule(world, f'kitchen_handle{i}', [x - .051, 1.065, .56], [x + .052, 1.065, .56], .010, '.72 .72 .62 1')
        box(world, 'quartz_worktop', [.215, 1.235, .674], [.859, .187, .030], '.88 .83 .73 1', True, material='porcelain')
        box(world, 'window_plaque', [.36, 1.371, 1.23], [.535, .008, .315], '.82 .88 .89 1', material='window_light')
        for i, x in enumerate((-.19, .355, .90)):
            box(world, f'window_vertical{i}', [x, 1.351, 1.23], [.018, .025, .334], '.26 .32 .32 1')
        for i, z in enumerate((.9, 1.55)):
            box(world, f'window_horizontal{i}', [.355, 1.351, z], [.569, .022, .017], '.26 .32 .32 1')
        box(world, 'painting_frame', [-2.17, 1.359, 1.20], [.32, .031, .225], '.27 .25 .20 1')
        box(world, 'painting_panel', [-2.17, 1.324, 1.20], [.286, .007, .191], '.69 .59 .49 1')
        box(world, 'painting_shape1', [-2.22, 1.311, 1.208], [.114, .003, .146], '.31 .46 .43 1')
        box(world, 'painting_shape2', [-2.027, 1.31, 1.117], [.101, .002, .067], '.82 .69 .45 1')

        for i, xyz in enumerate([(-1.72, -.05, .82), (-.96, .29, .79), (-1.54, 1.02, .81)]):
            oriented_camera(world, f'survey_living_{i}', xyz, [-1.28, .77, .52], 48)
        for i, xyz in enumerate([(-.17, -.24, .72), (-.13, .27, .78), (.82, .19, .82)]):
            oriented_camera(world, f'survey_kitchen_{i}', xyz, [.43, -.06, .54], 48)
        oriented_camera(world, 'house_overview', [-.66, -3.66, 3.02], [-.70, .33, .42], 47)
        oriented_camera(world, 'showcase_follow', [-1.0, -1.68, 1.64], [-1.55, .04, .46], 44)
        oriented_camera(world, 'counter_intervention', [.47, -1.12, 1.02], [.46, .012, .53], 41)
        if extra is not None:
            extra(root)

    return build_model(Path(asset).resolve(), customize)
