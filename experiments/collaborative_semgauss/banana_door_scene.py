"""客厅取香蕉场景中的电动铰链门、实体按钮与可夹取香蕉。"""

import xml.etree.ElementTree as ET

import numpy as np

from dog_fetch_demo import TOP, coords, geom
from home_showcase_scene import DOOR_X, box, capsule, oriented_camera, scenic_model, sphere


BUTTON_POS = np.array([-.911, -.28, .556])
BANANA_XY = np.array([.324, .012])
BANANA_RADIUS = .025
DOOR_OPEN = 1.54
ROOMS = {'living': '玄关', 'kitchen': '客厅'}


def extras(root):
    world = root.find('worldbody')
    motors = root.find('actuator')
    # 右侧改为客厅。保留先前已验证的桌面、抓取范围和通行宽度。
    for name in ('quartz_worktop', 'kitchen_door0', 'kitchen_door1', 'kitchen_door2', 'kitchen_door3',
                 'kitchen_handle0', 'kitchen_handle1', 'kitchen_handle2', 'kitchen_handle3'):
        element = world.find(f"geom[@name='{name}']")
        if element is not None:
            world.remove(element)
    world.find("geom[@name='pickup_surface']").attrib.update(rgba='.66 .49 .31 1')
    bottle = world.find("body[@name='bottle']")
    bottle.set('pos', coords([.596, .168, TOP + .001]))
    box(world, 'entry_rug', [-1.82, .12, .003], [.71, .43, .003], '.61 .58 .50 1')
    box(world, 'lounge_sofa_base', [.23, 1.08, .21], [.661, .262, .123], '.55 .67 .62 1', True)
    box(world, 'lounge_sofa_back', [.23, 1.284, .48], [.66, .072, .255], '.52 .65 .59 1')
    for i, x in enumerate((-.18, .23, .64)):
        box(world, f'lounge_cushion_{i}', [x, 1.015, .337], [.194, .165, .045], '.67 .75 .68 1')
    sphere(world, 'lounge_pillow_oat', [.62, 1.15, .48], [.12, .088, .143], '.83 .71 .53 1')
    sphere(world, 'lounge_pillow_linen', [-.22, 1.15, .47], [.11, .079, .134], '.79 .76 .65 1')
    capsule(world, 'lounge_arm_west', [-.42, .846, .39], [-.42, 1.29, .39], .053, '.55 .67 .62 1')
    capsule(world, 'lounge_arm_east', [.88, .846, .39], [.88, 1.29, .39], .053, '.55 .67 .62 1')

    hinge_y = .486
    swing = ET.SubElement(world, 'body', name='door_panel', pos=coords([DOOR_X, hinge_y, 0]))
    ET.SubElement(swing, 'joint', name='living_door_hinge', type='hinge', axis='0 0 1', range='0 1.57',
                  damping='2.4', armature='.05')
    geom(swing, 'door_leaf', 'box', '.34 .47 .49 1', pos='0 -.48 .739', size='.023 .478 .729', mass='1.4')
    box(swing, 'door_inset_upper', [-.024, -.48, 1.052], [.004, .34, .282], '.44 .57 .57 1')
    box(swing, 'door_inset_lower', [-.024, -.48, .389], [.004, .34, .271], '.40 .52 .54 1')
    capsule(swing, 'door_handle', [-.056, -.807, .718], [-.056, -.889, .718], .013, '.85 .78 .63 1')
    ET.SubElement(motors, 'position', name='living_door_motor', joint='living_door_hinge', kp='14', kv='4.6',
                  ctrlrange='0 1.56', forcerange='-18 18')

    box(world, 'access_post', [BUTTON_POS[0] + .048, BUTTON_POS[1] - .017, .292], [.029, .029, .292],
        '.29 .31 .28 1')
    box(world, 'access_panel', [BUTTON_POS[0] + .039, BUTTON_POS[1], BUTTON_POS[2]], [.031, .050, .052],
        '.32 .34 .34 1')
    switch = ET.SubElement(world, 'body', name='physical_button', pos=coords(BUTTON_POS))
    ET.SubElement(switch, 'joint', name='button_slide', type='slide', axis='1 0 0', range='0 .025',
                  stiffness='55', damping='2.6', armature='.001')
    geom(switch, 'access_button_face', 'cylinder', '.87 .11 .92 1', quat='.707107 0 .707107 0',
         size='.026 .009', mass='.023', friction='1 .02 .003')
    for i, xyz in enumerate([(-1.49, -.15, .78), (-1.43, .04, .71), (-1.28, -.05, .73)]):
        oriented_camera(world, f'survey_switch_{i}', xyz, BUTTON_POS, 44)

    # 香蕉是无绑定约束的自由刚体。弯曲表面由若干圆滑碰撞段组成。
    fruit = ET.SubElement(world, 'body', name='banana_object',
                          pos=coords([*BANANA_XY, TOP + BANANA_RADIUS + .001]))
    ET.SubElement(fruit, 'freejoint', name='banana_free')
    nodes = [(x, .031 * (x / .108)**2, .012 * abs(x / .108)**2) for x in np.linspace(-.108, .108, 9)]
    for i, (a, b) in enumerate(zip(nodes, nodes[1:])):
        radius = .016 if i in (0, len(nodes) - 2) else BANANA_RADIUS
        geom(fruit, f'banana_grip_{i}', 'capsule', '.99 .77 .045 1', fromto=coords([*a, *b]), size=str(radius),
             mass='.004', friction='2.0 .045 .014', condim='6')
    capsule(fruit, 'banana_stem', [-.112, .031, .012], [-.134, .038, .026], .008, '.43 .43 .13 1')


def banana_model(asset, assets_dir, width=768, height=432):
    return scenic_model(asset, assets_dir, width, height, extra=extras)
