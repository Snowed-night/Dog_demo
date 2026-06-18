"""Unitree 实机桥接后端。

文件作用：
通过 `dogwalk_unitree_bridge` 可执行程序调用 Unitree SDK2 和 D1 DDS 指令，
让 Python 主状态机可以接入真实 Go2、MID-360 SLAM 和 D1 机械臂。
"""

from __future__ import annotations

import subprocess
from dataclasses import dataclass, field
from pathlib import Path

from ..interfaces import ArmResult, LoggerBackend, NavigationResult
from ..models import Pose3D


@dataclass
class UnitreeBridgeCommand:
    """硬件桥命令执行器。"""

    executable: Path
    iface: str
    logger: LoggerBackend
    timeout_sec: float = 60.0

    def run(self, *args: str) -> subprocess.CompletedProcess[str]:
        """执行桥接命令并返回进程结果。"""

        cmd = [str(self.executable), "--iface", self.iface, *args]
        self.logger.info("执行硬件桥命令: " + " ".join(cmd))
        return subprocess.run(cmd, text=True, capture_output=True, timeout=self.timeout_sec, check=False)


@dataclass
class UnitreeSlamNavigationBackend:
    """Unitree SLAM 导航后端。"""

    bridge: UnitreeBridgeCommand

    def load_map(self, map_path: str) -> NavigationResult:
        result = self.bridge.run("slam-load-map", map_path)
        return self._to_nav_result(result, "加载地图")

    def navigate_to(self, target_pose: Pose3D, speed: float, mode: int = 0) -> NavigationResult:
        result = self.bridge.run(
            "slam-nav",
            str(target_pose.x),
            str(target_pose.y),
            str(target_pose.z),
            str(target_pose.q_x),
            str(target_pose.q_y),
            str(target_pose.q_z),
            str(target_pose.q_w),
            str(speed),
            str(mode),
        )
        return self._to_nav_result(result, "导航")

    def stop(self) -> NavigationResult:
        result = self.bridge.run("slam-stop")
        return self._to_nav_result(result, "停止导航")

    def _to_nav_result(self, result: subprocess.CompletedProcess[str], action: str) -> NavigationResult:
        if result.returncode == 0:
            return NavigationResult(True, result.stdout.strip())
        return NavigationResult(False, f"{action}失败: {result.stderr.strip() or result.stdout.strip()}")


@dataclass
class UnitreeD1ArmBackend:
    """D1 机械臂后端。"""

    bridge: UnitreeBridgeCommand
    poses: dict[str, dict[str, float]] = field(default_factory=dict)
    open_gripper_angle: float = 0.0
    close_gripper_angle: float = 50.0

    def power_on(self) -> ArmResult:
        return self._run("arm-power-on")

    def power_off(self) -> ArmResult:
        return self._run("arm-power-off")

    def enable(self) -> ArmResult:
        return self._run("arm-enable")

    def disable(self) -> ArmResult:
        return self._run("arm-disable")

    def home(self) -> ArmResult:
        return self._run("arm-home")

    def move_to_named_pose(self, name: str) -> ArmResult:
        pose = self.poses.get(name)
        if pose is None and name == "lift":
            pose = self.poses.get("pre_grasp")
        if pose is None:
            return ArmResult(False, f"未配置机械臂位姿: {name}")
        args = ["arm-pose", str(int(pose.get("mode", 1)))]
        args.extend(str(pose.get(f"angle{i}", 0.0)) for i in range(7))
        return self._run(*args)

    def set_gripper(self, open_ratio: float) -> ArmResult:
        angle = self.close_gripper_angle + (self.open_gripper_angle - self.close_gripper_angle) * max(0.0, min(1.0, open_ratio))
        return self._run("arm-gripper", str(angle))

    def _run(self, *args: str) -> ArmResult:
        result = self.bridge.run(*args)
        if result.returncode == 0:
            return ArmResult(True, result.stdout.strip())
        return ArmResult(False, result.stderr.strip() or result.stdout.strip())

