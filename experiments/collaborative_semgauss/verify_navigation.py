"""用 Replica 的独立实例标签核对机器人终点的可见目标。"""

import argparse
import json
import math
from pathlib import Path

import habitat_sim
import numpy as np
from habitat_sim.utils.common import quat_from_angle_axis
from PIL import Image


def frames(scenario, robot_poses, world_floor):
    config = habitat_sim.SimulatorConfiguration()
    config.scene_id = str(scenario / 'mesh_semantic.ply')
    config.enable_physics = False
    agent_config = habitat_sim.agent.AgentConfiguration()
    for name, kind in [('rgb', habitat_sim.SensorType.COLOR), ('instances', habitat_sim.SensorType.SEMANTIC)]:
        sensor = habitat_sim.CameraSensorSpec()
        sensor.uuid = name
        sensor.sensor_type = kind
        sensor.resolution = [448, 640]
        sensor.hfov = 93.
        sensor.position = [.0, .44, .0]
        agent_config.sensor_specifications.append(sensor)
    simulator = habitat_sim.Simulator(habitat_sim.Configuration(config, [agent_config]))
    try:
        images = []
        for x, y, yaw in robot_poses:
            state = habitat_sim.AgentState()
            # MuJoCo 的前向为 (cos yaw, sin yaw)，Replica 相机默认朝世界 -Z。
            state.position = [x + .17 * math.cos(yaw), world_floor, -y - .17 * math.sin(yaw)]
            state.rotation = quat_from_angle_axis(yaw - math.pi / 2, np.array([0., 1., 0.]))
            simulator.get_agent(0).set_state(state)
            observations = simulator.get_sensor_observations()
            images.append((observations['rgb'][..., :3].copy(), observations['instances'].copy()))
        return images
    finally:
        simulator.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mission', type=Path, required=True)
    parser.add_argument('--scenario', type=Path, required=True)
    parser.add_argument('--grid', type=Path, required=True)
    args = parser.parse_args()
    mission = json.loads(args.mission.read_text())
    objects = json.loads((args.scenario / 'info_semantic.json').read_text())['objects']
    ids = [obj['id'] for obj in objects if obj['class_name'] == mission['label']]
    if not ids:
        raise ValueError(f'Ground truth has no class {mission["label"]}')
    with np.load(args.grid) as grid:
        floor = float(grid['floor_y'])
    dx, dy = np.asarray(mission['path'][1]) - mission['start_xy']
    start_pose = [*mission['start_xy'], math.atan2(dy, dx)]
    robot_pose = [*mission['final_xy'], mission['final_heading_rad']]
    (start_rgb, start_instances), (rgb, instances) = frames(args.scenario, [start_pose, robot_pose], floor)
    start_mask = np.isin(start_instances, ids)
    mask = np.isin(instances, ids)
    result = dict(ground_truth_ids=ids, visible_pixels=int(mask.sum()), visible_fraction=float(mask.mean()),
                  start_visible_pixels=int(start_mask.sum()), start_visible_fraction=float(start_mask.mean()),
                  camera_height_m=.44, camera_hfov_deg=93., final_robot_pose_sim=robot_pose)
    output = args.mission.parent
    Image.fromarray(start_rgb).save(output / 'replica_start_view.png')
    Image.fromarray(rgb).save(output / 'replica_final_view.png')
    overlay = rgb.copy()
    overlay[mask] = np.round(.55 * overlay[mask] + .45 * np.array([245, 164, 32])).astype(np.uint8)
    Image.fromarray(overlay).save(output / 'replica_final_truth_overlay.png')
    (output / 'goal_verification.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
