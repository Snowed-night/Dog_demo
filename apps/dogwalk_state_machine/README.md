# 主状态机

本目录用于后续实现仿真和实机共用的任务编排逻辑。

## 建议模块

| 模块 | 作用 |
| --- | --- |
| `navigation_client/` | 封装 Unitree SLAM 建图、加载地图、目标点导航接口 |
| `vision_client/` | 封装相机取图和水瓶/水杯检测接口 |
| `motion_client/` | 封装 Go2 SportClient 的站立、移动、停止等动作 |
| `arm_client/` | 封装 D1 机械臂使能、归零、关节动作和夹爪动作 |
| `task_state_machine/` | 编排 INIT、NAV_TO_TABLE、SEARCH_OBJECT、GRASP 等状态 |

## 当前状态

当前主状态机还未正式实现。仿真中可复用的状态名和基础逻辑已经放在：

```text
apps/sim_visual_demo/dogwalk_demo_logic.py
```

后续实机开发时建议先复用其中的状态定义，再逐步替换导航、视觉和机械臂后端。
