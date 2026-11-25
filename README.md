# Dog Demo

本仓库是一个“机器狗室内取物”的演示项目，目标是让 Unitree Go2 在室内完成：

```text
SLAM 建图/定位 -> 导航到桌前 -> 识别水瓶/水杯 -> 机械臂抓取
-> 返回原处 -> 放回指定地点
```

仓库包含三条开发线：

1. 仿真演示：在 Isaac Sim 中先跑通固定路线、水瓶识别代理和 D1 机械臂抓取画面。
2. 实机演示：后续在 Go2 + Jetson Orin + MID-360 + D1 机械臂上实现稳定闭环。
3. 慧行伴侣实验：验证协作语义高斯地图、MuJoCo 室内语义取物和牵绳导盲。

## 目录结构

```text
apps/          自己写的主线代码和单项测试
configs/       仿真、SLAM、视觉、抓取等配置样例
data/          地图、标定、仿真资产占位说明
docs/          主线项目说明、硬件资料和实施计划
experiments/   协作语义高斯地图、室内语义任务和其他实验
scripts/       检查、构建和运行脚本
third_party/   第三方依赖恢复说明，大仓库本体不上传
```

## 主要入口

| 文件 | 作用 |
| --- | --- |
| `apps/dogwalk_state_machine/` | 主状态机，实现导航、识别、抓取、返航、放置 |
| `apps/unitree_hardware_bridge/` | 实机硬件桥，封装 Unitree SLAM、Go2、D1 机械臂接口 |
| [从空地图自主取水瓶](experiments/collaborative_semgauss/README.md#从空地图自主取水瓶) | 中文语音触发，激光 SLAM、自主探索、避障、抓取、返航与放置 |
| `configs/task/dogwalk_task.example.json` | 主任务统一配置 |
| `docs/project_plan.md` | 项目总体流程和里程碑 |
| `docs/simulation/simulation_plan.md` | 仿真演示方案 |
| `docs/real_robot/real_robot_plan.md` | 实机演示方案 |
| [协作语义高斯地图与慧行伴侣](experiments/collaborative_semgauss/README.md) | 多源建图、相机评测、取物开门、牵绳导盲的代码与复现入口 |
| `experiments/` | 其他实验的复现记录和取舍说明 |
| `docs/github_publish_plan.md` | GitHub 上传范围和大依赖恢复方式 |
| `third_party/README.md` | IsaacLab、Isaac Sim、Unitree SDK2、D1 资源恢复说明 |

## 仿真运行

先在无硬件环境跑通主状态机：

```bash
./scripts/run_task_dry_run.sh
```

先检查环境：

```bash
./scripts/check_sim_env.sh
```

运行仿真视觉演示：

```bash
./scripts/run_dogwalk_visual_demo.sh
```

当前 RTX 4060 笔记本上 Isaac Sim GUI 会在 RTX 渲染栈崩溃；建议在实验室 A6000 上运行视觉演示。

## 实机单项测试

检查网络：

```bash
./scripts/check_network.sh
```

构建 Unitree SDK2：

```bash
./scripts/build_unitree_sdk2.sh
```

构建实机硬件桥：

```bash
./scripts/build_unitree_hardware_bridge.sh
```

实机主状态机入口：

```bash
python3 -m apps.dogwalk_state_machine \
  --config configs/task/dogwalk_task.example.json \
  --backend unitree \
  --iface enp5s0 \
  --bridge build/unitree_hardware_bridge/dogwalk_unitree_bridge
```

## 开发约定

1. 主状态机放在 `apps/dogwalk_state_machine/`。
2. 单项测试放在 `apps/*_tests/`。
3. 第三方大仓库不直接上传 GitHub，按 `third_party/README.md` 恢复。
4. 地图、视频、模型权重和编译产物不进入仓库。
5. 代码文件首部说明文件作用，重要模块和函数保留必要注释。
