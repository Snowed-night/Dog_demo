"""用 A1 固装相机的物理轨迹，在 Replica 场景中采集同步 RGB、深度和评测标签。"""

import argparse
import json
import math
from pathlib import Path

import habitat_sim
import numpy as np
import quaternion
from PIL import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--poses', type=Path, required=True)
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--width', type=int, default=384)
    parser.add_argument('--height', type=int, default=256)
    args = parser.parse_args()
    with np.load(args.poses) as data:
        poses, time = data['camera_to_sim'], data['timestamp']
        vfov, floor = float(data['vfov_deg']), float(data['floor_y'])

    width, height = args.width, args.height
    focal = height / (2 * math.tan(math.radians(vfov / 2)))
    hfov = math.degrees(2 * math.atan(width / (2 * focal)))
    intrinsics = [focal, focal, (width - 1) / 2, (height - 1) / 2]
    config = habitat_sim.SimulatorConfiguration()
    config.scene_id = str(args.scene / 'mesh_semantic.ply')
    config.enable_physics = False
    agent_config = habitat_sim.agent.AgentConfiguration()
    for name, kind in [('rgb', habitat_sim.SensorType.COLOR), ('depth', habitat_sim.SensorType.DEPTH),
                       ('instances', habitat_sim.SensorType.SEMANTIC)]:
        camera = habitat_sim.CameraSensorSpec()
        camera.uuid, camera.sensor_type, camera.resolution = name, kind, [height, width]
        camera.hfov, camera.position = hfov, [0., 0., 0.]
        agent_config.sensor_specifications.append(camera)

    args.output.mkdir(parents=True, exist_ok=True)
    # MuJoCo Z-up 转为 Replica Y-up。相机轴保留 OpenGL 约定供 Habitat 使用。
    world_from_sim = np.array([[1., 0., 0., 0.], [0., 0., 1., floor], [0., -1., 0., 0.], [0., 0., 0., 1.]])
    gl_from_cv = np.diag([1., -1., -1., 1.])
    simulator = habitat_sim.Simulator(habitat_sim.Configuration(config, [agent_config]))
    records, depths, labels = [], [], []
    try:
        for index, (camera_to_sim, stamp) in enumerate(zip(poses, time)):
            camera_to_world = world_from_sim @ camera_to_sim
            state = habitat_sim.AgentState()
            state.position = camera_to_world[:3, 3]
            state.rotation = quaternion.from_rotation_matrix(camera_to_world[:3, :3])
            simulator.get_agent(0).set_state(state)
            frame = simulator.get_sensor_observations()
            name = f'frame_{index:03d}'
            rgb_path = args.output / f'{name}.png'
            Image.fromarray(frame['rgb'][..., :3]).save(rgb_path)
            depths.append(frame['depth'].astype(np.float32, copy=True))
            labels.append(frame['instances'].astype(np.int32, copy=True))
            records.append(dict(name=name, image=rgb_path.name, source='robot_camera', timestamp=float(stamp), width=width, height=height,
                                intrinsics=intrinsics, c2w_position=camera_to_world[:3, 3].tolist(),
                                world_to_camera=np.linalg.inv(camera_to_world @ gl_from_cv).tolist(),
                                camera_to_world=camera_to_world.tolist(), depth=''))
    finally:
        simulator.close()
    np.savez_compressed(args.output / 'rgbd_ground_truth.npz', depth=depths, instances=labels)
    (args.output / 'frames.json').write_text(json.dumps(records, indent=2), encoding='utf-8')
    print(f'Captured {len(records)} RGB-D frames from the mounted camera; {width} x {height}', flush=True)


if __name__ == '__main__':
    main()
