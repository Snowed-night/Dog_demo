# 资产索引

本文记录当前仓库中主要目录和资产的作用。

## 主线代码

| 目录/文件 | 作用 |
| --- | --- |
| `apps/sim_visual_demo/` | Isaac Sim 仿真演示代码 |
| `apps/dogwalk_state_machine/` | 实机和仿真共用状态机入口 |
| `apps/unitree_hardware_bridge/` | Unitree SLAM、Go2 和 D1 机械臂硬件桥 |
| `apps/go2_motion_tests/` | Go2 高层运动测试 |
| `apps/d1_arm_tests/` | D1 机械臂单项测试 |
| `apps/slam_tests/` | Unitree SLAM API 测试占位 |
| `apps/vision_tests/` | 水瓶/水杯视觉识别测试占位 |
| `configs/sim/dogwalk_visual_demo.example.json` | 仿真场景和时间线配置 |

## 文档

| 文件 | 作用 |
| --- | --- |
| `docs/project_plan.md` | 项目总体流程和里程碑 |
| `docs/simulation/simulation_plan.md` | 仿真演示计划 |
| `docs/real_robot/real_robot_plan.md` | 实机演示计划 |
| `docs/github_publish_plan.md` | GitHub 上传范围说明 |
| `docs/hardware/` | 已整理的硬件和网络资料 |
| `docs/reference/unitree_docs/` | Unitree 官方资料摘录 |

## 实验目录

| 目录 | 当前用途 |
| --- | --- |
| `experiments/3dgs/` | 3DGS 复现实验占位，不进第一版主线 |
| `experiments/yolo_world/` | YOLO-World 复现实验占位，不进第一版主线 |
| `experiments/isaaclab_rl/` | IsaacLab RL 实验占位，不进第一版实机主线 |

非主线方案的取舍原因只保存在对应实验目录，主线文档不重复展开。

## 第三方依赖

第三方大仓库不直接上传 GitHub，只保留恢复说明：

```text
third_party/README.md
```

本机曾使用过：

1. `third_party/IsaacLab`：Isaac Sim/IsaacLab 仿真和 Go2 资产。
2. `third_party/unitree_sdk2`：Go2 高层运动控制。
3. `third_party/Robot_arm`：D1 机械臂 SDK、URDF 和 STL。

这些目录在 `.gitignore` 中排除。
