"""Dogwalk dry-run 后端。

文件作用：
在没有真实机器人、雷达、相机和机械臂时，模拟导航、识别和抓取动作，
用于在本机、CI 或仿真脚本中先跑通状态机。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Sequence

from ..interfaces import ArmBackend, ArmResult, LoggerBackend, NavigationBackend, NavigationResult, VisionBackend
from ..models import DetectionResult, Pose3D


@dataclass
class ConsoleLogger(LoggerBackend):
    """最小日志实现。"""

    prefix: str = "[Dogwalk]"

    def info(self, message: str) -> None:
        print(f"{self.prefix} INFO: {message}")

    def warn(self, message: str) -> None:
        print(f"{self.prefix} WARN: {message}")

    def error(self, message: str) -> None:
        print(f"{self.prefix} ERROR: {message}")


@dataclass
class DryRunNavigationBackend(NavigationBackend):
    """干运行导航后端。"""

    logger: LoggerBackend
    loaded_map: str | None = None
    current_pose: Pose3D | None = None

    def load_map(self, map_path: str) -> NavigationResult:
        self.loaded_map = map_path
        self.logger.info(f"加载地图: {map_path}")
        return NavigationResult(True, f"loaded {map_path}")

    def navigate_to(self, target_pose: Pose3D, speed: float, mode: int = 0) -> NavigationResult:
        self.current_pose = target_pose
        self.logger.info(f"导航到 ({target_pose.x:.2f}, {target_pose.y:.2f}, {target_pose.z:.2f}), speed={speed}, mode={mode}")
        return NavigationResult(True, "navigated")

    def stop(self) -> NavigationResult:
        self.logger.info("停止导航")
        return NavigationResult(True, "stopped")


@dataclass
class DryRunVisionBackend(VisionBackend):
    """干运行视觉后端，直接返回预设检测框。"""

    logger: LoggerBackend
    detections: list[DetectionResult] = field(default_factory=list)

    def detect_objects(self, classes: Sequence[str]) -> list[DetectionResult]:
        selected = [item for item in self.detections if item.label in classes]
        self.logger.info(f"视觉检测请求: {list(classes)}，返回 {len(selected)} 个结果")
        return selected


@dataclass
class DryRunArmBackend(ArmBackend):
    """干运行机械臂后端。"""

    logger: LoggerBackend
    powered: bool = False
    enabled: bool = False
    gripper_open_ratio: float = 1.0

    def power_on(self) -> ArmResult:
        self.powered = True
        self.logger.info("机械臂上电")
        return ArmResult(True, "powered on")

    def power_off(self) -> ArmResult:
        self.powered = False
        self.logger.info("机械臂断电")
        return ArmResult(True, "powered off")

    def enable(self) -> ArmResult:
        self.enabled = True
        self.logger.info("机械臂使能")
        return ArmResult(True, "enabled")

    def disable(self) -> ArmResult:
        self.enabled = False
        self.logger.info("机械臂失能")
        return ArmResult(True, "disabled")

    def home(self) -> ArmResult:
        self.logger.info("机械臂归零")
        return ArmResult(True, "home")

    def move_to_named_pose(self, name: str) -> ArmResult:
        self.logger.info(f"机械臂移动到预设位姿: {name}")
        return ArmResult(True, name)

    def set_gripper(self, open_ratio: float) -> ArmResult:
        self.gripper_open_ratio = max(0.0, min(1.0, open_ratio))
        self.logger.info(f"夹爪开合比例: {self.gripper_open_ratio:.2f}")
        return ArmResult(True, "gripper")

