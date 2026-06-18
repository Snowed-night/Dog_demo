# 脚本目录

本目录保存常用检查、构建和运行脚本。

## 文件说明

| 文件 | 作用 |
| --- | --- |
| `check_network.sh` | 检查 Go2、Jetson、MID-360 等设备网络连通性 |
| `check_sim_env.sh` | 检查 IsaacLab、Isaac Sim、GPU、Vulkan 和 Go2 任务 |
| `check_visual_demo_assets.sh` | 检查仿真可视化演示的项目内文件是否齐全 |
| `build_unitree_sdk2.sh` | 构建 Unitree SDK2 |
| `build_unitree_hardware_bridge.sh` | 构建 Dogwalk 实机硬件桥 |
| `run_task_dry_run.sh` | 在无硬件环境运行主状态机 dry-run |
| `run_dogwalk_visual_demo.sh` | 运行当前仿真视觉 MVP |
| `run_go2_random_headless_check.sh` | headless 方式检查 Go2 IsaacLab 任务 |
| `run_go2_random_visual.sh` | 运行 IsaacLab Go2 随机策略可视化测试 |
| `run_go2_rl_play.sh` | 播放已有 Go2 RL checkpoint |
| `clear_isaac_render_caches.sh` | 清理 Isaac/NVIDIA 渲染缓存 |
| `show_project_tree.sh` | 输出项目目录概览 |
