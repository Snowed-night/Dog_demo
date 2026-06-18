"""Dogwalk Isaac Sim 可视化演示入口。

所属模块：仿真演示。
文件作用：
在 Isaac Sim 中搭建简化室内桌面场景，驱动 Go2 按固定航点到桌前，使用仿真真值代理识别水瓶，
随后播放 D1 机械臂代理抓取、抬起、返航和放置的完整演示流程。

当前实现边界：
一、Go2 导航为固定航点插值，目的是验证任务流程和画面表达。
二、水瓶检测为真值辅助检测，输出结构与后续 YOLO/深度检测接口保持一致。
三、D1 机械臂优先使用轻量代理几何体演示抓取节奏；真实 D1 URDF/USD 接入后替换 ArmProxy 即可。

验证方式：
在 A6000 或可正常启动 Isaac Sim GUI 的机器上运行 `./scripts/run_dogwalk_visual_demo.sh`。
本 RTX 4060 笔记本当前只建议做代码检查和 headless 环境检查。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

from isaaclab.app import AppLauncher


REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = REPO_ROOT / "configs" / "sim" / "dogwalk_visual_demo.example.json"


parser = argparse.ArgumentParser(description="Dogwalk fixed-route bottle grasp visual demo.")
parser.add_argument("--demo_config", type=str, default=str(DEFAULT_CONFIG), help="Path to dogwalk visual demo JSON.")
parser.add_argument("--loop", action="store_true", help="Loop the scripted demo after DONE.")
parser.add_argument("--status_interval", type=float, default=1.0, help="Seconds between status prints.")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app


import torch  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import Articulation  # noqa: E402
from isaaclab_assets.robots.unitree import UNITREE_GO2_CFG  # noqa: E402

sys.path.insert(0, str(REPO_ROOT))
from apps.sim_visual_demo.dogwalk_demo_logic import (  # noqa: E402
    DemoPhase,
    Pose2D,
    TimelineSpec,
    clamp01,
    detect_bottle_from_truth,
    interpolate_waypoints,
    poses_from_config,
    sample_timeline,
)


@dataclass
class DemoWorldConfig:
    """Isaac 场景中桌子、水瓶和导航参数。"""

    room_size: tuple[float, float, float]
    home_marker_pose: tuple[float, float, float]
    place_pose: tuple[float, float, float]
    place_size: tuple[float, float, float]
    table_pose: tuple[float, float, float]
    table_size: tuple[float, float, float]
    bottle_pose: tuple[float, float, float]
    bottle_radius: float
    bottle_height: float
    home_pose: Pose2D
    table_nav_pose: Pose2D
    waypoints_to_table: list[Pose2D]
    detector_max_distance_m: float
    detector_max_yaw_error_rad: float
    detector_min_confidence: float
    timeline: TimelineSpec


class ArmProxy:
    """D1 机械臂的轻量视觉代理。

    当前职责：
    用几段几何体表达机械臂从收纳、预抓取、闭合夹爪、抬起到放置的动作节奏。
    代理不做逆运动学，不参与真实碰撞抓取；真实 D1 USD 接入时保留 `update()` 的高层接口即可。
    """

    def __init__(self, root_path: str):
        self.root_path = root_path
        self._link_paths = [
            f"{root_path}/Base",
            f"{root_path}/Shoulder",
            f"{root_path}/Forearm",
            f"{root_path}/Wrist",
            f"{root_path}/GripperLeft",
            f"{root_path}/GripperRight",
        ]
        self._spawn()

    def _spawn(self) -> None:
        sim_utils.create_prim(self.root_path, "Xform")
        colors = [
            (0.12, 0.12, 0.14),
            (0.18, 0.32, 0.62),
            (0.18, 0.42, 0.72),
            (0.1, 0.1, 0.12),
            (0.04, 0.04, 0.05),
            (0.04, 0.04, 0.05),
        ]
        sizes = [
            (0.16, 0.14, 0.10),
            (0.08, 0.08, 0.36),
            (0.08, 0.08, 0.44),
            (0.10, 0.10, 0.12),
            (0.025, 0.045, 0.16),
            (0.025, 0.045, 0.16),
        ]
        for path, size, color in zip(self._link_paths, sizes, colors):
            cfg = sim_utils.CuboidCfg(
                size=size,
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color),
            )
            cfg.func(path, cfg)

    def update(self, robot_pose: Pose2D, phase: DemoPhase, progress: float) -> tuple[float, float, float]:
        """更新机械臂代理姿态，并返回瓶子被夹持时应跟随的世界坐标。"""

        reach, lift, gripper_open = self._sample_arm_shape(phase, progress)
        yaw = robot_pose.yaw
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        base = (
            robot_pose.x + 0.18 * cos_yaw,
            robot_pose.y + 0.18 * sin_yaw,
            0.62,
        )
        direction = (cos_yaw, sin_yaw, 0.0)
        side = (-sin_yaw, cos_yaw, 0.0)
        elbow = add3(base, scale3(direction, reach * 0.45), (0.0, 0.0, lift * 0.45))
        wrist = add3(base, scale3(direction, reach), (0.0, 0.0, lift))
        grip_center = add3(wrist, scale3(direction, 0.12), (0.0, 0.0, -0.03))
        grip_gap = 0.08 if gripper_open else 0.026

        set_box_between(self._link_paths[0], base, add3(base, (0.0, 0.0, 0.12)), thickness=0.16)
        set_box_between(self._link_paths[1], base, elbow, thickness=0.08)
        set_box_between(self._link_paths[2], elbow, wrist, thickness=0.08)
        set_box_between(self._link_paths[3], wrist, grip_center, thickness=0.10)
        set_xform_pose(self._link_paths[4], add3(grip_center, scale3(side, grip_gap)), yaw, scale=(1.0, 1.0, 1.0))
        set_xform_pose(self._link_paths[5], add3(grip_center, scale3(side, -grip_gap)), yaw, scale=(1.0, 1.0, 1.0))
        return grip_center

    @staticmethod
    def _sample_arm_shape(phase: DemoPhase, progress: float) -> tuple[float, float, bool]:
        """按演示阶段返回 reach、lift 和夹爪开合状态。"""

        if phase in (DemoPhase.INIT, DemoPhase.NAV_TO_TABLE, DemoPhase.SEARCH_OBJECT, DemoPhase.ALIGN_OBJECT):
            return (0.18, 0.12, True)
        if phase == DemoPhase.PRE_GRASP:
            return (0.18 + 0.52 * clamp01(progress), 0.12 + 0.12 * clamp01(progress), True)
        if phase == DemoPhase.GRASP:
            return (0.70, 0.24, progress < 0.55)
        if phase == DemoPhase.LIFT:
            return (0.70 - 0.22 * clamp01(progress), 0.24 + 0.35 * clamp01(progress), False)
        if phase == DemoPhase.NAV_TO_HOME:
            return (0.42, 0.54, False)
        if phase == DemoPhase.PLACE:
            return (0.42 - 0.22 * clamp01(progress), 0.54 - 0.38 * clamp01(progress), progress > 0.65)
        return (0.18, 0.12, True)


def load_demo_config(path: Path) -> DemoWorldConfig:
    """读取 JSON 配置并转换为强类型对象。"""

    with path.open("r", encoding="utf-8") as file:
        raw = json.load(file)

    world = raw["world"]
    nav = raw["navigation"]
    detector = raw["detector"]
    timeline = TimelineSpec(**raw.get("timeline", {}))
    return DemoWorldConfig(
        room_size=tuple(float(v) for v in world.get("room_size", [4.2, 2.8, 1.8])),
        home_marker_pose=tuple(float(v) for v in world.get("home_marker_pose", [0.0, 0.0, 0.015])),
        place_pose=tuple(float(v) for v in world.get("place_pose", [0.45, -0.45, 0.16])),
        place_size=tuple(float(v) for v in world.get("place_size", [0.42, 0.32, 0.04])),
        table_pose=tuple(float(v) for v in world["table_pose"]),
        table_size=tuple(float(v) for v in world["table_size"]),
        bottle_pose=tuple(float(v) for v in world["bottle_pose"]),
        bottle_radius=float(world["bottle_radius"]),
        bottle_height=float(world["bottle_height"]),
        home_pose=poses_from_config([nav["home_pose"]])[0],
        table_nav_pose=poses_from_config([nav["table_pose"]])[0],
        waypoints_to_table=poses_from_config(nav["waypoints_to_table"]),
        detector_max_distance_m=float(detector["max_distance_m"]),
        detector_max_yaw_error_rad=math.radians(float(detector["max_yaw_error_deg"])),
        detector_min_confidence=float(detector["min_confidence"]),
        timeline=timeline,
    )


def design_scene(cfg: DemoWorldConfig) -> tuple[Articulation, ArmProxy]:
    """创建 Go2、桌子、水瓶、地面和灯光。"""

    sim_utils.GroundPlaneCfg().func("/World/defaultGroundPlane", sim_utils.GroundPlaneCfg())
    sim_utils.DomeLightCfg(intensity=2800.0, color=(0.78, 0.78, 0.72)).func(
        "/World/Light", sim_utils.DomeLightCfg(intensity=2800.0, color=(0.78, 0.78, 0.72))
    )
    sim_utils.create_prim("/World/DogwalkDemo", "Xform")

    create_room(cfg)
    create_navigation_markers(cfg)

    table_cfg = sim_utils.CuboidCfg(
        size=cfg.table_size,
        collision_props=sim_utils.CollisionPropertiesCfg(),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.55, 0.44, 0.34)),
    )
    table_cfg.func("/World/DogwalkDemo/TableTop", table_cfg, translation=cfg.table_pose)

    leg_cfg = sim_utils.CuboidCfg(
        size=(0.05, 0.05, cfg.table_pose[2] * 1.85),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.34, 0.28, 0.22)),
    )
    for index, (sx, sy) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
        leg_x = cfg.table_pose[0] + sx * cfg.table_size[0] * 0.42
        leg_y = cfg.table_pose[1] + sy * cfg.table_size[1] * 0.42
        leg_cfg.func(f"/World/DogwalkDemo/TableLeg{index}", leg_cfg, translation=(leg_x, leg_y, cfg.table_pose[2] * 0.5))

    bottle_cfg = sim_utils.CylinderCfg(
        radius=cfg.bottle_radius,
        height=cfg.bottle_height,
        collision_props=sim_utils.CollisionPropertiesCfg(),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.1, 0.34, 0.95)),
    )
    bottle_cfg.func("/World/DogwalkDemo/Bottle", bottle_cfg, translation=cfg.bottle_pose)

    robot = Articulation(UNITREE_GO2_CFG.replace(prim_path="/World/DogwalkDemo/Go2"))
    arm = ArmProxy("/World/DogwalkDemo/D1ArmProxy")
    return robot, arm


def create_room(cfg: DemoWorldConfig) -> None:
    """创建简化室内房间，让演示画面有明确边界。"""

    room_x, room_y, room_z = cfg.room_size
    wall_color = (0.72, 0.72, 0.68)
    wall_cfg = sim_utils.CuboidCfg(
        size=(room_x, 0.04, room_z),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=wall_color),
    )
    wall_cfg.func("/World/DogwalkDemo/WallBack", wall_cfg, translation=(room_x * 0.5, room_y * 0.5, room_z * 0.5))
    wall_cfg.func("/World/DogwalkDemo/WallFront", wall_cfg, translation=(room_x * 0.5, -room_y * 0.5, room_z * 0.5))

    side_wall_cfg = sim_utils.CuboidCfg(
        size=(0.04, room_y, room_z),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=wall_color),
    )
    side_wall_cfg.func("/World/DogwalkDemo/WallLeft", side_wall_cfg, translation=(-0.3, 0.0, room_z * 0.5))
    side_wall_cfg.func("/World/DogwalkDemo/WallRight", side_wall_cfg, translation=(room_x - 0.3, 0.0, room_z * 0.5))


def create_navigation_markers(cfg: DemoWorldConfig) -> None:
    """创建起点、桌前点、路线点和最终放置区标记。"""

    marker_cfg = sim_utils.CylinderCfg(
        radius=0.055,
        height=0.015,
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.06, 0.46, 0.22)),
    )
    marker_cfg.func("/World/DogwalkDemo/HomeMarker", marker_cfg, translation=cfg.home_marker_pose)

    table_marker_cfg = sim_utils.CylinderCfg(
        radius=0.06,
        height=0.015,
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.92, 0.62, 0.12)),
    )
    table_marker_cfg.func(
        "/World/DogwalkDemo/TableNavMarker",
        table_marker_cfg,
        translation=(cfg.table_nav_pose.x, cfg.table_nav_pose.y, 0.015),
    )

    place_cfg = sim_utils.CuboidCfg(
        size=cfg.place_size,
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.18, 0.52, 0.58)),
    )
    place_cfg.func("/World/DogwalkDemo/PlacePad", place_cfg, translation=cfg.place_pose)

    route_cfg = sim_utils.CylinderCfg(
        radius=0.025,
        height=0.012,
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.1, 0.1, 0.1)),
    )
    for index, waypoint in enumerate(cfg.waypoints_to_table):
        route_cfg.func(
            f"/World/DogwalkDemo/RoutePoint{index}",
            route_cfg,
            translation=(waypoint.x, waypoint.y, 0.018),
        )


def run_demo(sim: sim_utils.SimulationContext, robot: Articulation, arm: ArmProxy, cfg: DemoWorldConfig) -> None:
    """运行演示状态机和 Isaac 仿真循环。"""

    sim_dt = sim.get_physics_dt()
    sim_time = 0.0
    last_status_time = -999.0
    last_phase = None
    bottle_attached = False
    bottle_home_pose = cfg.bottle_pose
    reverse_waypoints = list(reversed(cfg.waypoints_to_table))

    while simulation_app.is_running():
        sample = sample_timeline(sim_time, cfg.timeline)
        robot_pose = sample_robot_pose(sample, cfg, reverse_waypoints)
        write_robot_pose(robot, robot_pose, sim.device)
        grip_center = arm.update(robot_pose, sample.phase, sample.phase_progress)

        detection = None
        if sample.phase in (DemoPhase.SEARCH_OBJECT, DemoPhase.ALIGN_OBJECT, DemoPhase.PRE_GRASP, DemoPhase.GRASP):
            detection = detect_bottle_from_truth(
                robot_pose=robot_pose,
                bottle_xy=(cfg.bottle_pose[0], cfg.bottle_pose[1]),
                max_distance_m=cfg.detector_max_distance_m,
                max_yaw_error_rad=cfg.detector_max_yaw_error_rad,
                min_confidence=cfg.detector_min_confidence,
            )

        if sample.phase == DemoPhase.GRASP and sample.phase_progress > 0.58:
            bottle_attached = detection is not None or bottle_attached
        if sample.phase == DemoPhase.PLACE and sample.phase_progress > 0.70:
            bottle_attached = False
            bottle_home_pose = (cfg.place_pose[0], cfg.place_pose[1], cfg.place_pose[2] + cfg.bottle_height * 0.5)

        if bottle_attached:
            set_xform_pose("/World/DogwalkDemo/Bottle", grip_center, robot_pose.yaw)
        elif sample.phase == DemoPhase.PLACE and sample.phase_progress > 0.70:
            set_xform_pose("/World/DogwalkDemo/Bottle", bottle_home_pose, 0.0)
        else:
            set_xform_pose("/World/DogwalkDemo/Bottle", cfg.bottle_pose, 0.0)

        if sample.phase != last_phase or sim_time - last_status_time >= args_cli.status_interval:
            print_status(sample, robot_pose, detection, bottle_attached)
            last_phase = sample.phase
            last_status_time = sim_time

        robot.write_data_to_sim()
        sim.step()
        robot.update(sim_dt)
        sim_time += sim_dt

        if sample.phase == DemoPhase.DONE:
            if args_cli.loop:
                sim_time = 0.0
                bottle_attached = False
            else:
                print("[DogwalkDemo] DONE: visual demo finished.")
                break


def sample_robot_pose(sample, cfg: DemoWorldConfig, reverse_waypoints: list[Pose2D]) -> Pose2D:
    """根据当前阶段采样机器人二维位姿。"""

    if sample.phase == DemoPhase.NAV_TO_TABLE:
        return interpolate_waypoints(cfg.waypoints_to_table, sample.phase_progress)
    if sample.phase == DemoPhase.NAV_TO_HOME:
        return interpolate_waypoints(reverse_waypoints, sample.phase_progress)
    if sample.phase in (
        DemoPhase.SEARCH_OBJECT,
        DemoPhase.ALIGN_OBJECT,
        DemoPhase.PRE_GRASP,
        DemoPhase.GRASP,
        DemoPhase.LIFT,
    ):
        return cfg.table_nav_pose
    if sample.phase in (DemoPhase.PLACE, DemoPhase.DONE):
        return cfg.home_pose
    return cfg.home_pose


def write_robot_pose(robot: Articulation, pose: Pose2D, device: str) -> None:
    """把 Go2 根位姿写入仿真，用固定航点表达导航结果。"""

    root_state = robot.data.default_root_state.clone()
    root_state[:, 0] = pose.x
    root_state[:, 1] = pose.y
    root_state[:, 2] = 0.42
    root_state[:, 3:7] = torch.tensor([[math.cos(pose.yaw * 0.5), 0.0, 0.0, math.sin(pose.yaw * 0.5)]], device=device)
    robot.write_root_pose_to_sim(root_state[:, :7])
    robot.write_root_velocity_to_sim(torch.zeros_like(root_state[:, 7:]))
    robot.write_joint_state_to_sim(robot.data.default_joint_pos, robot.data.default_joint_vel)


def print_status(sample, robot_pose: Pose2D, detection, bottle_attached: bool) -> None:
    """打印演示阶段摘要，便于录屏时同步观察状态机。"""

    detect_text = "none"
    if detection is not None:
        detect_text = f"{detection.label}:{detection.confidence:.2f}, dist={detection.distance_m:.2f}m"
    print(
        "[DogwalkDemo] "
        f"phase={sample.phase.value} "
        f"progress={sample.phase_progress:.2f} "
        f"pose=({robot_pose.x:.2f},{robot_pose.y:.2f},{math.degrees(robot_pose.yaw):.1f}deg) "
        f"detection={detect_text} "
        f"attached={bottle_attached}"
    )


def set_xform_pose(path: str, translation: tuple[float, float, float], yaw: float, scale=(1.0, 1.0, 1.0)) -> None:
    """用 USD XformOp 设置 prim 的世界位姿。"""

    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(path)
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(float(translation[0]), float(translation[1]), float(translation[2])))
    xform.AddOrientOp().Set(Gf.Quatd(math.cos(yaw * 0.5), Gf.Vec3d(0.0, 0.0, math.sin(yaw * 0.5))))
    xform.AddScaleOp().Set(Gf.Vec3d(float(scale[0]), float(scale[1]), float(scale[2])))


def set_box_between(path: str, start, end, thickness: float) -> None:
    """把 cuboid 近似放在两点之间，主要用于机械臂代理连杆。"""

    mid = ((start[0] + end[0]) * 0.5, (start[1] + end[1]) * 0.5, (start[2] + end[2]) * 0.5)
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    yaw = math.atan2(dy, dx)
    length = max(math.sqrt(dx * dx + dy * dy + (end[2] - start[2]) ** 2), thickness)
    set_xform_pose(path, mid, yaw, scale=(1.0, 1.0, length / max(thickness, 1e-6)))


def add3(*vectors) -> tuple[float, float, float]:
    """三维向量求和。"""

    return (
        sum(vector[0] for vector in vectors),
        sum(vector[1] for vector in vectors),
        sum(vector[2] for vector in vectors),
    )


def scale3(vector, scale: float) -> tuple[float, float, float]:
    """三维向量缩放。"""

    return (vector[0] * scale, vector[1] * scale, vector[2] * scale)


def main() -> None:
    """创建场景并执行演示。"""

    demo_cfg = load_demo_config(Path(args_cli.demo_config))
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=0.01, device=args_cli.device))
    sim.set_camera_view(eye=[3.6, -2.3, 2.0], target=[1.6, 0.0, 0.55])
    robot, arm = design_scene(demo_cfg)
    sim.reset()
    print("[DogwalkDemo] Setup complete.")
    run_demo(sim, robot, arm, demo_cfg)


if __name__ == "__main__":
    main()
    simulation_app.close()
