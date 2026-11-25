"""将 Replica 的可行走表面导出为供四足物理仿真使用的栅格。"""

import argparse
from pathlib import Path

import habitat_sim
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('navmesh', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--resolution', type=float, default=.08)
    args = parser.parse_args()
    finder = habitat_sim.PathFinder()
    if not finder.load_nav_mesh(str(args.navmesh)):
        raise ValueError(f'Cannot load {args.navmesh}')
    lower, upper = (np.asarray(bound) for bound in finder.get_bounds())
    floor_y = float(lower[1])
    # 房间使用 Y 向上、X/Z 为地面，MuJoCo 阶段转换到 Z 向上。
    walkable = finder.get_topdown_view(args.resolution, floor_y + .08, .25)
    if not walkable.any():
        raise ValueError('No navigable ground floor')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output, walkable=walkable, lower=lower, upper=upper,
                        floor_y=floor_y, resolution=args.resolution)
    print(f'Exported {walkable.shape} navmesh raster with {walkable.sum():,} free cells')


if __name__ == '__main__':
    main()
