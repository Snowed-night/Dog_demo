"""慧行伴侣导盲演示场景，包含沙发、手推车和模拟使用者。"""

import xml.etree.ElementTree as ET

import numpy as np

from dog_fetch_demo import coords, geom
from home_showcase_scene import box, capsule, oriented_camera, scenic_model, sphere


USER_START = np.array([-2.32, .0])
CART_X = -.43
CART_HALF_LENGTH = .15
CART_HALF_WIDTH = .19
SOFA_FRONT = .782
SOFA_PALETTE = '.62 .16 .32 1'
SOFA_SPEC = {'sofa': dict(colors=[(155, 174)], reference=.0, fraction_limit=.74)}
CANE_LENGTH = .97
CANE_RADIUS = .013
LEASH_LENGTH = .67


def extras(root):
    world = root.find('worldbody')
    # 释放通行区域，保障机器狗和模拟使用者都能走过门洞。
    remove_prefix = ('pickup_', 'drop_', 'cup_', 'quartz_worktop', 'kitchen_door', 'kitchen_handle')
    for item in list(world):
        if item.attrib.get('name', '').startswith(remove_prefix) or item.attrib.get('name') == 'bottle':
            world.remove(item)
        elif item.attrib.get('name', '').startswith(('jamb_', 'door_header')):
            item.set('group', '4')
    box(world, 'guide_lounge_rug', [.38, .66, .005], [.60, .41, .005], '.70 .66 .61 1')
    box(world, 'guide_sofa_base', [.26, 1.062, .215], [.63, .280, .120], SOFA_PALETTE, True)
    box(world, 'guide_sofa_back', [.26, 1.285, .50], [.63, .072, .255], SOFA_PALETTE)
    for index, x in enumerate((-.139, .26, .659)):
        box(world, f'guide_sofa_seat{index}', [x, 1.035, .365], [.184, .197, .048], SOFA_PALETTE)
    for index, x in enumerate((-.33, .85)):
        capsule(world, f'guide_sofa_arm{index}', [x, .831, .44], [x, 1.29, .44], .052, SOFA_PALETTE)
    sphere(world, 'cream_pillow', [.62, 1.16, .506], [.10, .072, .128], '.83 .76 .59 1')
    sphere(world, 'alternate_pillow', [-.11, 1.16, .49], [.11, .074, .119], '.69 .62 .52 1')
    for i, xyz in enumerate([(-.22, .23, .88), (.76, .27, .91), (.17, .12, .85)]):
        oriented_camera(world, f'guide_sofa_scan_{i}', xyz, [.24, 1.01, .46], 54)

    # 独立的模拟人形。不建模人体动力学，步行轨迹由随行模型计算。
    person = ET.SubElement(world, 'body', name='guide_user', mocap='true', pos=coords([*USER_START, 0]))
    sphere(person, 'guide_user_body', [0, 0, 1.04], [.124, .159, .264], '.23 .39 .63 1')
    capsule(person, 'guide_user_neck', [.011, 0, 1.26], [.018, 0, 1.41], .050, '.77 .55 .38 1')
    sphere(person, 'guide_user_head', [.018, 0, 1.48], [.097, .090, .113], '.77 .55 .38 1')
    capsule(person, 'guide_left_arm', [0, .146, 1.20], [.17, .168, .934], .038, '.23 .39 .63 1')
    sphere(person, 'guide_left_hand', [.17, .168, .934], [.043, .036, .041], '.77 .55 .38 1')
    capsule(person, 'guide_right_arm', [0, -.146, 1.20], [.168, -.216, .925], .038, '.23 .39 .63 1')
    sphere(person, 'guide_right_hand', [.168, -.216, .925], [.042, .036, .041], '.77 .55 .38 1')
    ET.SubElement(person, 'site', name='guide_leash_hand', pos='.17 .168 .934', size='.012', rgba='.97 .73 .19 1')
    ET.SubElement(person, 'site', name='guide_cane_hand', pos='.168 -.216 .925', size='.009', rgba='0 0 0 0')
    for side, y in [('left', .075), ('right', -.075)]:
        capsule(person, f'guide_{side}_leg', [0, y, .81], [0, y, .105], .053, '.23 .25 .32 1')
        box(person, f'guide_{side}_shoe', [.035, y, .060], [.079, .053, .048], '.15 .19 .24 1')
    # 白杖与右手位置同步，朝向在每个仿真步依据机器人几何检查后选取。
    cane = ET.SubElement(world, 'body', name='guide_cane', mocap='true', pos=coords([*USER_START, .925]))
    capsule(cane, 'guide_white_cane', [0, 0, 0], [0, 0, CANE_LENGTH], .011, '.96 .96 .94 1')
    capsule(cane, 'guide_cane_tip', [0, 0, CANE_LENGTH - .13], [0, 0, CANE_LENGTH], CANE_RADIUS, '.92 .32 .24 1')

    trunk = world.find("body[@name='trunk']")
    box(trunk, 'guide_harness_strap', [-.149, 0, .078], [.027, .079, .014], '.94 .67 .11 1', mass='0')
    ET.SubElement(trunk, 'site', name='guide_harness_ring', pos='-.157 0 .096', size='.020', rgba='.98 .77 .23 1')
    slack = ET.SubElement(world, 'body', name='guide_leash_middle', mocap='true', pos='-2 0 .63')
    ET.SubElement(slack, 'site', name='guide_leash_sag', size='.002', rgba='0 0 0 0')
    tendons = root.find('tendon')
    if tendons is None:
        tendons = ET.SubElement(root, 'tendon')
    leash = ET.SubElement(tendons, 'spatial', name='guide_leash', width='.013', rgba='.99 .72 .14 1',
                          limited='false', stiffness='0', damping='0')
    for name in ('guide_leash_hand', 'guide_leash_sag', 'guide_harness_ring'):
        ET.SubElement(leash, 'site', site=name)

    # 临时占道手推车。传感通道 1 只包含实验中新增的障碍几何。
    cart = ET.SubElement(world, 'body', name='crossing_cart', mocap='true', pos=coords([CART_X, -.88, 0]))
    box(cart, 'cart_bin', [0, 0, .26], [CART_HALF_LENGTH, CART_HALF_WIDTH, .180],
        '.89 .55 .25 1', True, group='1')
    box(cart, 'cart_rim', [0, 0, .444], [.155, .198, .012], '.94 .71 .39 1')
    capsule(cart, 'cart_handle_0', [-.10, -.13, .44], [-.10, -.18, .66], .017, '.28 .29 .29 1')
    capsule(cart, 'cart_handle_1', [.10, -.13, .44], [.10, -.18, .66], .017, '.28 .29 .29 1')
    capsule(cart, 'cart_handle_bar', [-.10, -.18, .66], [.10, -.18, .66], .016, '.28 .29 .29 1')
    for i, x in enumerate((-.107, .107)):
        for j, y in enumerate((-.147, .147)):
            sphere(cart, f'cart_wheel_{i}_{j}', [x, y, .043], [.044, .024, .044], '.20 .22 .24 1')


def guide_model(asset, assets_dir, width=768, height=432):
    return scenic_model(asset, assets_dir, width, height, extra=extras)
