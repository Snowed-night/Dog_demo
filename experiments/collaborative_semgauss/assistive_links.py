"""用真实挂点显示牵引绳，并为右手白杖选择不与机器狗相交的姿态。"""

import math

import numpy as np

from assistive_guide_scene import CANE_LENGTH, CANE_RADIUS, LEASH_LENGTH


class AssistiveLinks:
    def __init__(self, model, data):
        self.model, self.data = model, data
        self.harness = model.site('guide_harness_ring').id
        self.left_hand = model.site('guide_leash_hand').id
        self.right_hand = model.site('guide_cane_hand').id
        self.cane = int(model.body('guide_cane').mocapid[0])
        self.middle = int(model.body('guide_leash_middle').mocapid[0])
        root = model.body('trunk').id
        robot = np.zeros(model.nbody, dtype=bool)
        for index in range(1, model.nbody):
            robot[index] = index == root or robot[model.body_parentid[index]]
        self.robot_geoms = np.flatnonzero(robot[model.geom_bodyid] & (model.geom_rbound > 0))
        self.safety_radii = model.geom_rbound[self.robot_geoms] + CANE_RADIUS

    def span(self):
        return float(np.linalg.norm(self.data.site_xpos[self.harness] - self.data.site_xpos[self.left_hand]))

    def update(self, user_yaw, travel):
        hand, anchor = self.data.site_xpos[self.left_hand], self.data.site_xpos[self.harness]
        axis = anchor - hand
        distance = float(np.linalg.norm(axis))
        perpend = np.array([0., 0., -1.])
        if distance > 1.e-5:
            unit = axis / distance
            perpend -= unit * np.dot(unit, perpend)
        normal = np.linalg.norm(perpend)
        slack = min(.11, .5 * math.sqrt(max(0., LEASH_LENGTH**2 - distance**2)))
        self.data.mocap_pos[self.middle] = .5 * (hand + anchor) + slack * perpend / max(normal, 1.e-6)

        right = self.data.site_xpos[self.right_hand]
        height = right[2] - .043
        outward = math.sqrt(max(0., CANE_LENGTH**2 - height**2))
        # 用可包住每个机器狗几何体的球界检查整根杖。正净空即为保守的无相交判据。
        centers = self.data.geom_xpos[self.robot_geoms] - right
        preferred = -71. + 9. * math.sin(travel * 14.)
        best = None
        for delta in (0., -16., 14., -37., 30., -59., -91.):
            yaw = user_yaw + math.radians(preferred + delta)
            axis = np.array([outward * math.cos(yaw), outward * math.sin(yaw), -height]) / CANE_LENGTH
            along = np.clip(centers @ axis, 0, CANE_LENGTH)
            separation = float((np.linalg.norm(centers - along[:, None] * axis, axis=1) - self.safety_radii).min())
            if best is None or separation > best[1]:
                best = (axis, separation)
            if separation >= .035:
                best = (axis, separation)
                break
        axis, clearance = best
        if clearance <= 0:
            raise RuntimeError(f'No collision-free cane orientation at this pose: {clearance:.3f} m')
        rotation = np.array([1. + axis[2], -axis[1], axis[0], 0.])
        self.data.mocap_pos[self.cane] = right
        self.data.mocap_quat[self.cane] = rotation / np.linalg.norm(rotation)
        return distance, clearance
