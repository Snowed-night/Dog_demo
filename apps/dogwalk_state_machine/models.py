"""Dogwalk 任务模型定义。

文件作用：
定义状态、感知结果、导航目标和抓取目标等数据结构，供仿真和实机共用。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Optional


class TaskPhase(str, Enum):
    """任务状态枚举。"""

    INIT = "INIT"
    MAP = "MAP"
    LOAD_MAP = "LOAD_MAP"
    NAV_TO_TABLE = "NAV_TO_TABLE"
    SEARCH_OBJECT = "SEARCH_OBJECT"
    ALIGN_OBJECT = "ALIGN_OBJECT"
    PRE_GRASP = "PRE_GRASP"
    GRASP = "GRASP"
    LIFT = "LIFT"
    NAV_TO_HOME = "NAV_TO_HOME"
    PLACE = "PLACE"
    DONE = "DONE"
    ERROR = "ERROR"


@dataclass(frozen=True)
class Pose2D:
    """二维位姿，yaw 使用弧度。"""

    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Pose3D:
    """三维位姿，用于实机导航和抓取点描述。"""

    x: float
    y: float
    z: float
    q_x: float = 0.0
    q_y: float = 0.0
    q_z: float = 0.0
    q_w: float = 1.0


@dataclass(frozen=True)
class DetectionResult:
    """视觉检测结果。"""

    label: str
    confidence: float
    center_px: tuple[float, float]
    bbox_xyxy: tuple[float, float, float, float]
    target_xy_m: Optional[tuple[float, float]] = None
    target_z_m: Optional[float] = None


@dataclass(frozen=True)
class TaskGoal:
    """任务目标配置。"""

    home_pose: Pose3D
    table_pose: Pose3D
    bottle_place_pose: Pose3D
    grasp_pose: dict[str, float] = field(default_factory=dict)
    place_pose: dict[str, float] = field(default_factory=dict)

