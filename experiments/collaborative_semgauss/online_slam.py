"""二维激光 SLAM、可通行栅格、前沿探索和动态避障。"""

import heapq
import math

import cv2
import numpy as np
from scipy import ndimage

from sim_navigation import angle


RESOLUTION = .08
RANGE = 2.25
BEARINGS = np.arange(180) * (2 * np.pi / 180) - np.pi
RAYS = np.c_[np.cos(BEARINGS), np.sin(BEARINGS)]
NEIGHBORS = ((0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1))


def rotation(yaw):
    return np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])


class OnlineMap:
    def __init__(self, start):
        self.pose = np.r_[start, 0.]
        self.odom = self.pose.copy()
        self.origin = start - [3.2, 4.0]
        self.evidence = np.zeros((101, 191), np.int8)
        self.seen = np.zeros_like(self.evidence, dtype=bool)
        self.scans = 0
        self.matches = 0
        self.visit_count = np.zeros_like(self.evidence, dtype=np.int16)

    def cell(self, xy):
        return np.rint((xy - self.origin) / RESOLUTION).astype(int)[..., ::-1]

    def point(self, rc):
        return self.origin + np.asarray(rc)[..., ::-1] * RESOLUTION

    def predict(self, local_xy, turn):
        for pose in (self.pose, self.odom):
            pose[:2] += rotation(pose[2] + .5 * turn) @ local_xy
            pose[2] = angle(pose[2] + turn)

    def register(self, endpoints):
        # 以里程计为初值，对已观测障碍的距离场做局部相关匹配。
        field = ndimage.distance_transform_edt(self.evidence < 4) * RESOLUTION
        prior = self.pose.copy()
        shift = np.array([(x, y) for x in (-.065, -.0325, 0., .0325, .065)
                          for y in (-.065, -.0325, 0., .0325, .065)])
        best = (np.inf, prior)
        for dyaw in (-.052, -.026, 0., .026, .052):
            world = endpoints @ rotation(prior[2] + dyaw).T + prior[:2]
            rc = self.cell(world[None, :, :] + shift[:, None, :])
            r = rc[..., 0].clip(0, field.shape[0] - 1)
            c = rc[..., 1].clip(0, field.shape[1] - 1)
            residual = np.minimum(field[r, c], .25).mean(axis=1)
            cost = residual + .36 * np.linalg.norm(shift, axis=1) + .22 * abs(dyaw)
            i = int(np.argmin(cost))
            if cost[i] < best[0]:
                best = (cost[i], prior + np.r_[shift[i], dyaw])
        self.pose[:] = best[1]
        self.pose[2] = angle(self.pose[2])
        self.matches += bool(np.linalg.norm(best[1] - prior) > 1e-7)

    def integrate(self, distances):
        hits = distances < RANGE - .001
        if self.scans > 3 and hits.sum() > 25:
            self.register((RAYS[hits] * distances[hits, None])[::2])
        vectors = RAYS @ rotation(self.pose[2]).T
        row, col = self.cell(self.pose[:2])
        safe_rays = np.where(hits, np.maximum(0., distances - .10), distances)
        free_end = self.cell(self.pose[:2] + vectors * safe_rays[:, None])
        obstacle = self.cell(self.pose[:2] + vectors[hits] * distances[hits, None])
        free = np.zeros_like(self.evidence, dtype=np.uint8)
        occupied = np.zeros_like(free)
        for r, c in free_end:
            cv2.line(free, (col, row), (c, r), 1)
        in_bounds = ((obstacle >= 0) & (obstacle < self.evidence.shape)).all(axis=1)
        r, c = obstacle[in_bounds].T
        occupied[r, c] = 1
        cv2.circle(free, (col, row), 2, 1, -1)
        self.evidence = np.clip(self.evidence - 2 * (free & ~occupied) + 5 * occupied, -18, 22).astype(np.int8)
        self.seen |= (free | occupied).astype(bool)
        self.visit_count[row, col] += 1
        self.scans += 1

    def traversable(self, cart=None, clearance=.27):
        blocked = self.evidence >= 4
        if cart is not None:
            row, col = self.cell(cart)
            r, c = np.ogrid[:blocked.shape[0], :blocked.shape[1]]
            blocked |= (abs(r - row) <= 5) & (abs(c - col) <= 4)
        return self.seen & (ndimage.distance_transform_edt(~blocked) * RESOLUTION >= clearance)

    def route(self, goal=None, cart=None, clearance=.27, direction=0.):
        walkable = self.traversable(cart, clearance)
        r, c = self.cell(self.pose[:2])
        walkable[r, c] = True
        start = (r, c)
        unknown = ~self.seen
        destination = tuple(self.cell(goal)) if goal is not None else None
        if destination is not None and not walkable[destination]:
            return None
        if destination is None:
            # 可达空闲点在未知区域边缘内侧形成观测站，留足机器狗转身空间。
            unseen_distance = ndimage.distance_transform_edt(~unknown) * RESOLUTION
            gain = ndimage.uniform_filter(unknown.astype(np.float32), size=17)
            frontier = (unseen_distance > .16) & (unseen_distance < .49) & (gain > .10)
            visits = ndimage.maximum_filter(self.visit_count, size=9)
        costs = {start: 0.}
        parents = {}
        queue = [(0., 0., start)]
        frontier_best = (np.inf, None)
        while queue:
            _, cost, node = heapq.heappop(queue)
            if cost > costs[node]:
                continue
            if node == destination:
                break
            y, x = node
            if destination is None and frontier[y, x] and np.linalg.norm(self.point(node) - self.pose[:2]) >= .49:
                score = .16 * cost - 4.2 * float(gain[y, x]) - direction * (x - c) * RESOLUTION
                score += .19 * min(int(visits[y, x]), 12)
                if score < frontier_best[0]:
                    frontier_best = (score, node)
            for dy, dx in NEIGHBORS:
                ny, nx = y + dy, x + dx
                if not (0 <= ny < walkable.shape[0] and 0 <= nx < walkable.shape[1] and walkable[ny, nx]):
                    continue
                if dy and dx and not (walkable[y, nx] and walkable[ny, x]):
                    continue
                child = (ny, nx)
                candidate = cost + math.hypot(dy, dx)
                if candidate < costs.get(child, np.inf):
                    costs[child], parents[child] = candidate, node
                    h = math.hypot(ny - destination[0], nx - destination[1]) if destination is not None else 0.
                    heapq.heappush(queue, (candidate + h, candidate, child))
        end = destination if destination is not None else frontier_best[1]
        if end not in costs:
            return None
        chain = [end]
        while chain[-1] != start:
            chain.append(parents[chain[-1]])
        path = self.point(chain[::-1])
        path[0] = self.pose[:2]
        if goal is not None:
            path[-1] = goal
        return self.simplify(path, walkable)

    def simplify(self, path, walkable):
        # 安全线段压缩消除锯齿，最多跨 0.95 m，便于持续复查近处障碍。
        result, i = [path[0]], 0
        while i < len(path) - 1:
            j = i + 1
            for target in range(i + 2, min(len(path), i + 14)):
                points = self.cell(np.linspace(path[i], path[target], 24))
                if not walkable[points[:, 0], points[:, 1]].all():
                    break
                j = target
            result.append(path[j])
            i = j
        return np.asarray(result)
