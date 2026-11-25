"""以参考相机位姿从 Replica 网格渲染 RGB-D 实验所需的深度测量。"""

import argparse
import json
import math
from pathlib import Path

import habitat_sim
import numpy as np
import quaternion


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('protocol', 'mesh', 'scene-cache'):
        parser.add_argument(f'--{key}', type=Path, required=True)
    args = parser.parse_args()
    protocol = json.loads(args.protocol.read_text())
    manifest = json.loads((args.scene_cache / 'views.json').read_text())
    needs_depth = set(manifest['solo'] + manifest['b'])
    records = [view for view in manifest['views'] if view['name'] in needs_depth]
    size = protocol['assessment_size']
    example = records[0]
    hfov = math.degrees(2 * math.atan(example['width'] / (2 * example['intrinsics'][0])))
    for view in records:
        if view['width'] != view['height'] or abs(view['width'] / view['intrinsics'][0] - example['width'] / example['intrinsics'][0]) > 1e-5:
            raise ValueError('Depth sensor calibration must match the prepared square RGB views')
    configuration = habitat_sim.SimulatorConfiguration()
    configuration.scene_id = str(args.mesh)
    configuration.enable_physics = False
    sensor = habitat_sim.CameraSensorSpec()
    sensor.uuid, sensor.sensor_type, sensor.resolution = 'depth', habitat_sim.SensorType.DEPTH, [size, size]
    sensor.hfov, sensor.position = hfov, [0., 0., 0.]
    agent = habitat_sim.agent.AgentConfiguration()
    agent.sensor_specifications = [sensor]
    depth = {}
    simulator = habitat_sim.Simulator(habitat_sim.Configuration(configuration, [agent]))
    try:
        for view in records:
            camera = np.linalg.inv(view['world_to_camera']) @ np.diag([1., -1., -1., 1.])
            state = habitat_sim.AgentState()
            state.position = camera[:3, 3]
            state.rotation = quaternion.from_rotation_matrix(camera[:3, :3])
            simulator.get_agent(0).set_state(state)
            depth[view['name']] = simulator.get_sensor_observations()['depth'].astype(np.float32, copy=True)
    finally:
        simulator.close()
    np.savez_compressed(args.scene_cache / 'depth.npz', **depth)
    print(f'{manifest["scene"]}: rendered {len(depth)} depth observations independently of the Gaussian map', flush=True)


if __name__ == '__main__':
    main()
