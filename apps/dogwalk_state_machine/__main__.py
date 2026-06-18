"""Dogwalk 主状态机命令行入口。

文件作用：
提供 dry-run 和实机两种运行模式。dry-run 可在本机验证状态机；
实机模式通过 Unitree C++ 硬件桥和 YOLO/TensorRT 后端接入真实设备。
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .backends.dry_run import ConsoleLogger, DryRunArmBackend, DryRunNavigationBackend, DryRunVisionBackend
from .backends.unitree_bridge import UnitreeBridgeCommand, UnitreeD1ArmBackend, UnitreeSlamNavigationBackend
from .backends.yolo_tensorrt import YoloTensorRTVisionBackend
from .models import DetectionResult, Pose3D, TaskGoal
from .task_runner import DogwalkTaskRunner


def load_goal(config_path: Path) -> tuple[TaskGoal, dict]:
    """读取 JSON 配置并转换为任务目标。"""

    data = json.loads(config_path.read_text(encoding="utf-8"))
    goal = TaskGoal(
        home_pose=Pose3D(**data["goal"]["home_pose"]),
        table_pose=Pose3D(**data["goal"]["table_pose"]),
        bottle_place_pose=Pose3D(**data["goal"]["bottle_place_pose"]),
        grasp_pose=data["goal"].get("grasp_pose", {}),
        place_pose=data["goal"].get("place_pose", {}),
    )
    return goal, data


def main() -> int:
    """执行入口。"""

    parser = argparse.ArgumentParser(description="Dogwalk 主状态机")
    parser.add_argument("--config", required=True, help="任务配置文件")
    parser.add_argument("--map-path", default="", help="SLAM 地图路径")
    parser.add_argument("--backend", choices=["dry-run", "unitree"], default="dry-run", help="运行后端")
    parser.add_argument("--bridge", default="build/unitree_hardware_bridge/dogwalk_unitree_bridge", help="Unitree 硬件桥可执行文件")
    parser.add_argument("--iface", default="enp5s0", help="连接 Go2 的网卡名")
    args = parser.parse_args()

    config_path = Path(args.config)
    goal, data = load_goal(config_path)

    logger = ConsoleLogger()
    if args.backend == "dry-run":
        nav = DryRunNavigationBackend(logger=logger)
        vision = DryRunVisionBackend(
            logger=logger,
            detections=[
                DetectionResult(
                    label="bottle",
                    confidence=0.91,
                    center_px=(0.0, 0.0),
                    bbox_xyxy=(600.0, 280.0, 680.0, 460.0),
                    target_xy_m=(1.8, 0.2),
                    target_z_m=0.0,
                )
            ],
        )
        arm = DryRunArmBackend(logger=logger)
    else:
        bridge = UnitreeBridgeCommand(Path(args.bridge), args.iface, logger)
        nav = UnitreeSlamNavigationBackend(bridge)
        vision_cfg = data.get("vision", {})
        vision = YoloTensorRTVisionBackend(
            model_path=Path(vision_cfg.get("model", "models/yolov8n.engine")),
            camera_index=int(vision_cfg.get("camera_index", 0)),
            confidence_threshold=float(vision_cfg.get("confidence_threshold", 0.35)),
            image_width=int(vision_cfg.get("image_width", 1280)),
            image_height=int(vision_cfg.get("image_height", 720)),
            logger=logger,
        )
        grasp_cfg = data.get("grasp", {})
        arm = UnitreeD1ArmBackend(
            bridge,
            poses={
                "pre_grasp": goal.grasp_pose,
                "lift": grasp_cfg.get("lift_pose", goal.grasp_pose),
                "place": goal.place_pose,
            },
            open_gripper_angle=float(grasp_cfg.get("open_gripper_angle", 0.0)),
            close_gripper_angle=float(grasp_cfg.get("close_gripper_angle", 50.0)),
        )

    runner = DogwalkTaskRunner(nav, vision, arm, logger)
    phase = runner.run(goal, args.map_path or data.get("slam", {}).get("map_path", ""))
    print(f"Final phase: {phase.value}")
    return 0 if phase.name != "ERROR" else 1


if __name__ == "__main__":
    raise SystemExit(main())
