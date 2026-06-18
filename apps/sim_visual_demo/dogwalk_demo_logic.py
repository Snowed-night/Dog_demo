"""Dogwalk 仿真演示的纯逻辑层。

所属模块：仿真演示 / 后续实机状态机共用逻辑。
文件作用：
定义固定地点导航、目标物检测代理、任务阶段时间线和基础几何计算。
这些函数不依赖 Isaac Sim、ROS 或真实机器人，后续可以直接迁移到离线测试和实机状态机。

当前实现边界：
仿真第一版使用固定航点和真值辅助检测，目标是跑通“到桌前、识别水瓶、抓取、返航、放置”的可视化闭环。
真实 SLAM、YOLO、D1 逆解和抓取闭环在实机适配层替换，不在本文件里硬编码。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Iterable, Sequence


class DemoPhase(str, Enum):
    """演示状态名，保持和后续实机状态机语义一致。"""

    INIT = "INIT"
    NAV_TO_TABLE = "NAV_TO_TABLE"
    SEARCH_OBJECT = "SEARCH_OBJECT"
    ALIGN_OBJECT = "ALIGN_OBJECT"
    PRE_GRASP = "PRE_GRASP"
    GRASP = "GRASP"
    LIFT = "LIFT"
    NAV_TO_HOME = "NAV_TO_HOME"
    PLACE = "PLACE"
    DONE = "DONE"


@dataclass(frozen=True)
class Pose2D:
    """二维位姿，yaw 使用弧度。"""

    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class DetectionResult:
    """目标检测输出，字段刻意接近后续 YOLO/视觉节点。"""

    label: str
    confidence: float
    target_xy: tuple[float, float]
    distance_m: float
    yaw_error_rad: float


@dataclass(frozen=True)
class PhaseSample:
    """某一仿真时刻对应的演示状态和阶段内进度。"""

    phase: DemoPhase
    phase_progress: float
    elapsed_sec: float


@dataclass(frozen=True)
class TimelineSpec:
    """各阶段持续时间配置，便于从 JSON 覆盖。"""

    init_sec: float = 2.0
    nav_to_table_sec: float = 8.0
    search_sec: float = 2.5
    align_sec: float = 2.0
    pre_grasp_sec: float = 3.0
    grasp_sec: float = 2.0
    lift_sec: float = 3.0
    nav_home_sec: float = 8.0
    place_sec: float = 3.0


def normalize_angle(angle_rad: float) -> float:
    """把角度规范到 [-pi, pi]，避免跨越 pi 时航向插值跳变。"""

    while angle_rad > math.pi:
        angle_rad -= 2.0 * math.pi
    while angle_rad < -math.pi:
        angle_rad += 2.0 * math.pi
    return angle_rad


def lerp(start: float, end: float, progress: float) -> float:
    """线性插值，progress 会被限制在 [0, 1]。"""

    t = clamp01(progress)
    return start + (end - start) * t


def lerp_angle(start: float, end: float, progress: float) -> float:
    """按最短角度差插值 yaw。"""

    delta = normalize_angle(end - start)
    return normalize_angle(start + delta * clamp01(progress))


def clamp01(value: float) -> float:
    """限制归一化进度，避免调用方传入负数或超过一。"""

    return max(0.0, min(1.0, value))


def interpolate_waypoints(waypoints: Sequence[Pose2D], progress: float) -> Pose2D:
    """在固定航点序列上按总进度插值。

    航点之间按二维距离分配时间，距离为零的段会被跳过。
    """

    if not waypoints:
        raise ValueError("waypoints must not be empty")
    if len(waypoints) == 1:
        return waypoints[0]

    segment_lengths = []
    for index in range(len(waypoints) - 1):
        start = waypoints[index]
        end = waypoints[index + 1]
        segment_lengths.append(math.hypot(end.x - start.x, end.y - start.y))

    total_length = sum(segment_lengths)
    if total_length <= 1e-6:
        return waypoints[-1]

    target_length = total_length * clamp01(progress)
    traversed = 0.0
    for index, segment_length in enumerate(segment_lengths):
        if traversed + segment_length >= target_length:
            local_t = (target_length - traversed) / max(segment_length, 1e-6)
            start = waypoints[index]
            end = waypoints[index + 1]
            return Pose2D(
                x=lerp(start.x, end.x, local_t),
                y=lerp(start.y, end.y, local_t),
                yaw=lerp_angle(start.yaw, end.yaw, local_t),
            )
        traversed += segment_length
    return waypoints[-1]


def detect_bottle_from_truth(
    robot_pose: Pose2D,
    bottle_xy: tuple[float, float],
    max_distance_m: float,
    max_yaw_error_rad: float,
    min_confidence: float,
) -> DetectionResult | None:
    """用仿真真值模拟水瓶检测。

    当前职责：
    计算水瓶相对机器人前向的距离和夹角。
    满足距离和视场约束时返回 bottle 检测。

    后续替换方式：
    实机里保留 DetectionResult 字段，把本函数替换为 YOLO bbox + 深度/标定得到的目标位姿。
    """

    dx = bottle_xy[0] - robot_pose.x
    dy = bottle_xy[1] - robot_pose.y
    distance = math.hypot(dx, dy)
    target_yaw = math.atan2(dy, dx)
    yaw_error = normalize_angle(target_yaw - robot_pose.yaw)
    if distance > max_distance_m or abs(yaw_error) > max_yaw_error_rad:
        return None

    distance_score = 1.0 - min(distance / max_distance_m, 1.0) * 0.25
    angle_score = 1.0 - min(abs(yaw_error) / max_yaw_error_rad, 1.0) * 0.25
    confidence = max(min_confidence, min(0.98, distance_score * angle_score))
    return DetectionResult(
        label="bottle",
        confidence=confidence,
        target_xy=bottle_xy,
        distance_m=distance,
        yaw_error_rad=yaw_error,
    )


def sample_timeline(elapsed_sec: float, spec: TimelineSpec) -> PhaseSample:
    """根据运行时间返回当前阶段。

    阶段表保持显式顺序，方便后续把阶段名映射到实机动作。
    """

    phases = [
        (DemoPhase.INIT, spec.init_sec),
        (DemoPhase.NAV_TO_TABLE, spec.nav_to_table_sec),
        (DemoPhase.SEARCH_OBJECT, spec.search_sec),
        (DemoPhase.ALIGN_OBJECT, spec.align_sec),
        (DemoPhase.PRE_GRASP, spec.pre_grasp_sec),
        (DemoPhase.GRASP, spec.grasp_sec),
        (DemoPhase.LIFT, spec.lift_sec),
        (DemoPhase.NAV_TO_HOME, spec.nav_home_sec),
        (DemoPhase.PLACE, spec.place_sec),
    ]

    cursor = 0.0
    for phase, duration in phases:
        next_cursor = cursor + max(duration, 1e-6)
        if elapsed_sec < next_cursor:
            return PhaseSample(
                phase=phase,
                phase_progress=clamp01((elapsed_sec - cursor) / max(duration, 1e-6)),
                elapsed_sec=elapsed_sec,
            )
        cursor = next_cursor
    return PhaseSample(phase=DemoPhase.DONE, phase_progress=1.0, elapsed_sec=elapsed_sec)


def poses_from_config(values: Iterable[Sequence[float]]) -> list[Pose2D]:
    """把 JSON 中的 [x, y, yaw] 列表转换为 Pose2D。"""

    poses = []
    for value in values:
        if len(value) != 3:
            raise ValueError(f"pose must have 3 values: {value}")
        poses.append(Pose2D(float(value[0]), float(value[1]), float(value[2])))
    return poses
