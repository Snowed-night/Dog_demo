"""Dogwalk 主任务状态机。

文件作用：
组织 Go2 导航、目标识别和 D1 机械臂动作的完整任务流程。
这里负责业务编排，不直接写死 Unitree / YOLO / Isaac 的底层实现。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

from .interfaces import ArmBackend, LoggerBackend, NavigationBackend, VisionBackend
from .models import DetectionResult, Pose3D, TaskGoal, TaskPhase


@dataclass
class TaskRunnerConfig:
    """状态机运行配置。"""

    nav_speed: float = 0.35
    nav_mode: int = 0
    search_classes: tuple[str, ...] = ("bottle", "cup")
    align_tolerance_px: float = 80.0
    grasp_label: str = "bottle"


class DogwalkTaskRunner:
    """Dogwalk 任务状态机。"""

    def __init__(
        self,
        navigation: NavigationBackend,
        vision: VisionBackend,
        arm: ArmBackend,
        logger: LoggerBackend,
        config: TaskRunnerConfig | None = None,
    ) -> None:
        self.navigation = navigation
        self.vision = vision
        self.arm = arm
        self.logger = logger
        self.config = config or TaskRunnerConfig()
        self.phase = TaskPhase.INIT

    def run(self, goal: TaskGoal, map_path: str) -> TaskPhase:
        """执行整条主线流程。"""

        self._set_phase(TaskPhase.INIT)
        self._require(self.arm.power_on(), "机械臂上电失败")
        self._require(self.arm.enable(), "机械臂使能失败")
        self._require(self.arm.home(), "机械臂归零失败")

        self._set_phase(TaskPhase.LOAD_MAP)
        self._require(self.navigation.load_map(map_path), "地图加载失败")

        self._set_phase(TaskPhase.NAV_TO_TABLE)
        self._require(self.navigation.navigate_to(goal.table_pose, self.config.nav_speed, self.config.nav_mode), "前往桌边失败")

        self._set_phase(TaskPhase.SEARCH_OBJECT)
        detection = self._search_target(self.config.search_classes)
        if detection is None:
            self._fail("未找到水瓶或水杯")
            return self.phase

        self._set_phase(TaskPhase.ALIGN_OBJECT)
        self._align_to_detection(detection)

        self._set_phase(TaskPhase.PRE_GRASP)
        self._require(self.arm.move_to_named_pose("pre_grasp"), "预抓取位姿失败")

        self._set_phase(TaskPhase.GRASP)
        self._require(self.arm.set_gripper(0.0), "闭合夹爪失败")

        self._set_phase(TaskPhase.LIFT)
        self._require(self.arm.move_to_named_pose("lift"), "抬升失败")

        self._set_phase(TaskPhase.NAV_TO_HOME)
        self._require(self.navigation.navigate_to(goal.home_pose, self.config.nav_speed, self.config.nav_mode), "返回原位失败")

        self._set_phase(TaskPhase.PLACE)
        self._require(self.arm.move_to_named_pose("place"), "放置位姿失败")
        self._require(self.arm.set_gripper(1.0), "张开夹爪失败")

        self._set_phase(TaskPhase.DONE)
        return self.phase

    def _search_target(self, classes: Sequence[str]) -> DetectionResult | None:
        detections = self.vision.detect_objects(classes)
        for det in detections:
            if det.label == self.config.grasp_label:
                return det
        return detections[0] if detections else None

    def _align_to_detection(self, detection: DetectionResult) -> None:
        if abs(detection.center_px[0]) <= self.config.align_tolerance_px:
            self.logger.info("目标已大致居中，无需额外调整")
        else:
            self.logger.info(f"目标偏移较大，准备进一步微调：{detection.center_px}")

    def _require(self, result, message: str) -> None:
        if not getattr(result, "success", False):
            self._fail(message if not getattr(result, "message", "") else f"{message}: {result.message}")
            raise RuntimeError(message)

    def _fail(self, message: str) -> None:
        self.phase = TaskPhase.ERROR
        self.logger.error(message)

    def _set_phase(self, phase: TaskPhase) -> None:
        self.phase = phase
        self.logger.info(f"切换阶段: {phase.value}")

