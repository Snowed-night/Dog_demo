"""Dogwalk 后端接口。

文件作用：
定义主状态机依赖的导航、视觉、机械臂和日志接口。
实机接入时只要实现这些协议，不需要改主流程。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, Sequence

from .models import DetectionResult, Pose3D


@dataclass(frozen=True)
class NavigationResult:
    """导航结果。"""

    success: bool
    message: str = ""


@dataclass(frozen=True)
class ArmResult:
    """机械臂动作结果。"""

    success: bool
    message: str = ""


class NavigationBackend(Protocol):
    """导航后端协议。"""

    def load_map(self, map_path: str) -> NavigationResult: ...

    def navigate_to(self, target_pose: Pose3D, speed: float, mode: int = 0) -> NavigationResult: ...

    def stop(self) -> NavigationResult: ...


class VisionBackend(Protocol):
    """视觉后端协议。"""

    def detect_objects(self, classes: Sequence[str]) -> list[DetectionResult]: ...


class ArmBackend(Protocol):
    """机械臂后端协议。"""

    def power_on(self) -> ArmResult: ...

    def power_off(self) -> ArmResult: ...
    def enable(self) -> ArmResult: ...
    def disable(self) -> ArmResult: ...
    def home(self) -> ArmResult: ...
    def move_to_named_pose(self, name: str) -> ArmResult: ...
    def set_gripper(self, open_ratio: float) -> ArmResult: ...


class LoggerBackend(Protocol):
    """任务日志后端协议。"""

    def info(self, message: str) -> None: ...

    def warn(self, message: str) -> None: ...

    def error(self, message: str) -> None: ...

