# 仿真视觉演示

本目录是 Isaac Sim 仿真演示入口，用于先跑通“固定地点导航、识别水瓶、机械臂抓取、返回放置”的画面流程。

## 文件说明

| 文件 | 作用 |
| --- | --- |
| `dogwalk_demo_logic.py` | 不依赖 Isaac Sim 的纯逻辑层，包含状态枚举、航点插值、真值检测代理等 |
| `dogwalk_visual_demo.py` | Isaac Sim 场景入口，创建房间、路线标记、Go2、桌子、水瓶和 D1 机械臂代理并播放演示流程 |

## 运行方式

从项目根目录运行：

```bash
./scripts/run_dogwalk_visual_demo.sh
```

仿真参数位于：

```text
configs/sim/dogwalk_visual_demo.example.json
```

## 当前边界

当前版本用于演示任务流程，不追求真实物理抓取闭环。

1. Go2 导航使用固定航点插值。
2. 水瓶识别使用仿真真值代理，后续可替换为相机和 YOLO。
3. D1 机械臂先使用几何代理表达抓取动作，后续可替换为 D1 URDF/USD。
4. 放置点已配置为可视化区域，演示结尾会把水瓶放回指定位置。
