"""搭建连续三个门洞的未知室内场景，物体真值只用于仿真与验收。"""

import xml.etree.ElementTree as ET

import numpy as np

from dog_fetch_demo import DROP_XY, START, TOP, coords, geom
from home_showcase_scene import box, oriented_camera, scenic_model, table


HOME_SHIFT = np.array([-5.67, 0.])
HOME = START + HOME_SHIFT
DROP = DROP_XY + HOME_SHIFT
BOUNDS = (-8.15, 1.25, -1.84, 1.84)
CART_X = -2.24


def scene(asset, output, width=768, height=432):
    def furnish(root):
        world = root.find('worldbody')
        for item in list(world):
            name = item.get('name', '')
            if item.tag in ('geom', 'camera') and name != 'ground' and not name.startswith(('pickup_', 'drop_')):
                world.remove(item)
            if name.startswith('drop_'):
                position = np.fromstring(item.get('pos'), sep=' ')
                position[:2] += HOME_SHIFT
                item.set('pos', coords(position))
            if name in ('pickup_surface', 'drop_surface'):
                item.set('group', '1')
        ground = world.find("geom[@name='ground']")
        ground.attrib.update(pos='-3.45 0 0', size='4.90 1.94 .1')
        wall = '.79 .83 .82 1'
        x0, x1, y0, y1 = BOUNDS
        for y, label in ((y0, 'front'), (y1, 'rear')):
            box(world, 'wall_' + label, [(x0 + x1) / 2, y, .82], [(x1 - x0) / 2, .055, .82], wall,
                True, group='1')
        for x, label in ((x0, 'west'), (x1, 'east')):
            box(world, 'wall_' + label, [x, 0., .82], [.055, y1, .82], wall, True, group='1')
        for number, (x, center) in enumerate(((-5.65, -.71), (-3.55, .67), (-1.40, -.36)), 1):
            for low, high in ((y0, center - .73), (center + .73, y1)):
                box(world, f'wall_partition_{number}_{low}', [x, (low + high) / 2, .80],
                    [.065, (high - low) / 2, .80], wall, True, group='1')
            for side in (-1, 1):
                box(world, f'trim_{number}_{side}', [x, center + side * .741, .79],
                    [.074, .023, .79], '.32 .39 .40 1', group='0')
        box(world, 'obstacle_ottoman', [-4.52, -.69, .23], [.33, .36, .23], '.63 .40 .36 1', True, group='1')
        box(world, 'obstacle_entry_shelf', [-6.63, .84, .32], [.43, .32, .32], '.47 .47 .40 1', True, group='1')
        box(world, 'obstacle_sideboard', [-2.94, -.91, .33], [.41, .33, .33], '.50 .44 .36 1', True, group='1')
        box(world, 'obstacle_kitchen_counter', [-.10, 1.40, .36], [.91, .29, .36], '.57 .59 .51 1', True, group='1')
        for x, y, sx, sy, color in (
            (-7.2, -.48, .67, .38, '.49 .58 .49 1'), (-4.68, .60, .69, .41, '.67 .63 .49 1'),
            (-2.55, .66, .64, .48, '.57 .59 .63 1'), (.20, -.90, .67, .55, '.68 .61 .46 1'),
        ):
            box(world, f'rug_{x}', [x, y, .004], [sx, sy, .004], color)
        geom(world, 'cup_body', 'cylinder', '.10 .85 .39 1', pos=coords([.63, .24, TOP + .046]),
             size='.037 .046', contype='0', conaffinity='0', material='porcelain')
        cart = ET.SubElement(world, 'body', name='online_cart', mocap='true', pos=coords([CART_X, -1.80, 0.]))
        box(cart, 'cart_box', [0., 0., .30], [.23, .34, .23], '.90 .56 .23 1', True, group='5')
        box(cart, 'cart_rim', [0., 0., .54], [.237, .347, .018], '.97 .74 .42 1')
        for x in (-.15, .15):
            for y in (-.23, .23):
                geom(cart, f'cart_wheel_{x}_{y}', 'sphere', '.19 .22 .26 1', pos=coords([x, y, .080]),
                     size='.068', contype='0', conaffinity='0')
        oriented_camera(world, 'online_follow', [-6.3, -3.4, 2.65], [-7., 0., .40], 48)
        oriented_camera(world, 'online_overview', [-2.85, -6.8, 8.4], [-3.40, 0., .0], 52)
        for light in world.findall('light'):
            light.set('pos', '-4 -2 7')

    return scenic_model(asset, output, width, height, extra=furnish)
