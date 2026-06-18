# 主状态机

本目录实现 Dogwalk 项目的主任务编排逻辑。

## 文件内容

| 文件 / 目录 | 作用 |
| --- | --- |
| `__main__.py` | 命令行入口，支持 dry-run 和实机后端 |
| `models.py` | 位姿、检测结果、任务状态等数据模型 |
| `interfaces.py` | 导航、视觉、机械臂后端协议 |
| `task_runner.py` | 主状态机，实现到桌前、识别、抓取、返航、放置 |
| `backends/dry_run.py` | 无硬件模拟后端 |
| `backends/unitree_bridge.py` | 调用 C++ 硬件桥的实机后端 |
| `backends/yolo_tensorrt.py` | YOLO / TensorRT 视觉后端 |

## 本地验证

```bash
python3 -m apps.dogwalk_state_machine \
  --config configs/task/dogwalk_task.example.json \
  --backend dry-run
```

## 实机运行入口

先编译硬件桥：

```bash
cmake -S apps/unitree_hardware_bridge -B build/unitree_hardware_bridge \
  -DUNITREE_SDK2_DIR=$PWD/third_party/unitree_sdk2 \
  -DD1_SDK_DIR=$PWD/third_party/Robot_arm/D1_SDK
cmake --build build/unitree_hardware_bridge -j
```

再运行主状态机：

```bash
python3 -m apps.dogwalk_state_machine \
  --config configs/task/dogwalk_task.example.json \
  --backend unitree \
  --iface enp5s0 \
  --bridge build/unitree_hardware_bridge/dogwalk_unitree_bridge
```

## 当前边界

主流程已经实现；实机运行前仍需要现场确认 SLAM 地图、桌前目标点、相机编号、YOLO/TensorRT 模型路径和 D1 机械臂预设角度。
