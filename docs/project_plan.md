# 项目总体计划

本项目目标是做一个可演示的机器狗室内取物流程。

## 目标流程

```text
INIT
-> NAV_TO_TABLE
-> SEARCH_OBJECT
-> ALIGN_OBJECT
-> GRASP
-> NAV_TO_HOME
-> PLACE
-> DONE
```

目标物优先使用空瓶、半瓶水或轻水杯，避免超过 D1 机械臂负载。

## 当前总体策略

第一版不追求复杂任意环境抓取，而是优先跑通稳定闭环：

1. 固定室内环境。
2. 固定桌子位置。
3. 固定桌前导航点。
4. 水瓶/水杯放在桌面标记区域。
5. 使用视觉做目标确认和微调。
6. 使用 D1 预设关节序列抓取。

## 代码架构

当前主线代码已经按以下方式落地：

| 目录 | 作用 |
| --- | --- |
| `apps/dogwalk_state_machine/` | 主状态机和可替换后端接口 |
| `apps/sim_visual_demo/` | Isaac Sim 可视化仿真场景 |
| `apps/unitree_hardware_bridge/` | Unitree SLAM、Go2、D1 机械臂实机桥 |
| `configs/task/` | 主状态机统一配置 |
| `configs/sim/` | 仿真场景配置 |

## 里程碑

### M0：项目整理

- [x] 整理目录结构
- [x] 明确 GitHub 上传范围
- [x] 明确主线方案和非主线实验归档位置
- [x] 建立仿真演示代码入口

### M1：仿真演示

- [x] 搭建固定路线仿真演示骨架
- [x] 加入桌子、水瓶和 D1 机械臂代理
- [x] 加入真值辅助水瓶检测代理
- [x] 加入房间、路线点、桌前点和放置区可视化
- [ ] 在 A6000 上运行并录制演示视频
- [ ] 后续替换真实 D1 USD 或更精细道具资产

### M2：实机单项测试

- [ ] 网络检查脚本稳定通过
- [ ] Go2 SportClient 运动测试可运行
- [ ] D1 机械臂固定动作测试可运行
- [ ] Jetson 摄像头取图可运行
- [ ] MID-360 与 Jetson 网络连通

### M3：SLAM 导航

- [ ] Jetson 安装或确认 `/unitree/module/unitree_slam/`
- [ ] 配置 `lidar_type: mid360` 和 `robot_type: Go2`
- [ ] 手动遥控建图并保存地图
- [ ] 加载地图并导航到桌前目标点
- [ ] 导航返回原点或放置点

### M4：视觉识别

- [ ] Jetson 安装 PyTorch/OpenCV/YOLO 推理环境
- [ ] 获取前置相机或外接相机图像
- [ ] 检测 `bottle` / `cup`
- [ ] 输出 bbox 中心、面积和置信度

### M5：完整实机 demo

- [ ] 状态机联调
- [ ] 每个状态加入超时和失败处理
- [ ] 加入人工接管和急停流程
- [ ] 录制仿真和实机演示视频

## 当前主线

第一版主线固定为：

```text
Unitree SLAM + MID-360 建图/导航
轻量 YOLO / TensorRT 识别 bottle/cup
固定点导航 + D1 预设抓取
```

非主线实验记录统一放在 `experiments/`。
