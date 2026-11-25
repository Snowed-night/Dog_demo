"""把瓶子挪动后，对照盲用旧地图与机身 RGB-D 更新再取物。"""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
import torch

from home_showcase import COMMAND, Showcase, build_inventory, capture, detect_rgbd
from home_showcase_scene import DOOR_X, FLOOR_BOUNDS


MOVE = np.array([-.014, .125, 0.])


class MovedObject(Showcase):
    def run(self):
        objects = build_inventory(self.model, self.data, self.renderer, self.args.output)
        match = [item for item in objects if item['room'] == 'kitchen' and item['label'] == 'bottle']
        if len(match) != 1:
            raise RuntimeError('Need exactly one mapped kitchen bottle')
        request = match[0]
        original = np.asarray(request['center'])
        self.map_data = dict(objects=objects, requested=request, command=COMMAND, planned_paths=self.planned_paths,
                             floor_bounds=FLOOR_BOUNDS, partition_x=DOOR_X, live_rechecks=self.rechecks,
                             scene_variant='moved_bottle', map_method='same RGB-D map before the intervention',
                             old_map_only=self.args.old_map_only, intervention_xyz_m=MOVE.tolist())
        self.stage('MAP_READY', mapped_objects=len(objects))
        self.wait(.65)
        self.stage('MAP_QUERY', mapped_target=original.tolist())
        self.wait(.60)
        # 仅改变测试场景，机器人闭环仍只读取旧语义地图和机身 RGB-D。
        # 遮挡/挪动物品均不由抓取控制器驱动或用于抓取目标真值。
        self.stage('SCENE_CHANGED', external_move_xyz=MOVE.tolist())
        free = self.model.joint('bottle_free')
        pos_index, speed_index = int(free.qposadr[0]), int(free.dofadr[0])
        beginning = self.data.qpos[pos_index:pos_index + 3].copy()
        for index in range(42):
            t = (index + 1) / 42
            self.data.qpos[pos_index:pos_index + 3] = beginning + MOVE * t * t * (3 - 2 * t)
            self.data.qvel[speed_index:speed_index + 6] = 0
            mujoco.mj_forward(self.model, self.data)
            self.tick()
        self.wait(.34)
        self.stage('EXPLORE_ROOM')
        look_from = np.array([max(DOOR_X + .115, original[0] - .94), original[1]])
        self.goto_via_map(look_from, position_tolerance=.095, speed_limit=.35)
        if self.args.old_map_only:
            self.stage('APPROACH_OBJECT', uses_live_correction=False)
            self.goto_via_map(original[:2] - [.308, 0.], position_tolerance=.078)
            self.stage('ALIGN_OBJECT', stale_target=original.tolist())
            self.pick_carry_place(original)
            return

        found = []
        for _ in range(4):
            result = detect_rgbd(*capture(self.renderer, self.model, self.data, 'nose_rgbd'), 'bottle', 'kitchen')
            if result is not None and np.linalg.norm(result['position'] - original) < .27:
                found.append(result['position'])
            self.wait(.12)
        if len(found) < 3:
            raise RuntimeError('Could not reacquire the bottle near its last mapped location')
        refreshed = np.median(found, axis=0)
        displacement = float(np.linalg.norm(refreshed - original))
        if displacement < .060:
            raise RuntimeError('The live camera did not verify meaningful map staleness')
        self.map_data['refresh'] = dict(new_center=refreshed.tolist(), old_center=original.tolist(),
                                        observed_displacement_m=displacement, support_frames=len(found))
        self.stage('MAP_UPDATED', **self.map_data['refresh'])
        self.wait(.72)
        self.stage('APPROACH_OBJECT', uses_live_correction=True)
        self.goto_via_map(refreshed[:2] - [.308, 0.], position_tolerance=.078)
        self.stage('SEARCH_OBJECT')
        shots = []
        for _ in range(5):
            result = self.detect_cap()
            if result is not None and np.linalg.norm(result[0] - refreshed) < .105:
                shots.append(result[0])
            self.wait(.12)
        if len(shots) < 3:
            raise RuntimeError('The camera could not confirm the refreshed target before grasp')
        now = np.median(shots, axis=0)
        self.stage('ALIGN_OBJECT', rgbd_target_xyz=now.tolist(), used_grasp_frames=len(shots))
        self.pick_carry_place(now)
        self.wait(.94)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('a1', 'policy', 'output'):
        parser.add_argument(f'--{name}', type=Path, required=True)
    parser.add_argument('--old-map-only', action='store_true')
    args = parser.parse_args()
    args.command = COMMAND
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(2)
    trial = MovedObject(args)
    failure = None
    try:
        trial.run()
    except Exception as error:
        failure = str(error)
        print(f'FAILED {trial.phase}: {failure}', flush=True)
    finally:
        trial.finish(failure)
    return int(failure is not None)


if __name__ == '__main__':
    raise SystemExit(main())
