# 仿真演示计划

仿真阶段的目标是先证明任务流程，不在第一版解决所有真实抓取误差。

## 当前仿真实现

当前仿真演示已经按以下方式组织：

```text
apps/sim_visual_demo/dogwalk_demo_logic.py
apps/sim_visual_demo/dogwalk_visual_demo.py
configs/sim/dogwalk_visual_demo.example.json
scripts/run_dogwalk_visual_demo.sh
```

演示流程：

```text
初始化 -> 固定路线到桌前 -> 真值代理识别水瓶 -> D1 代理机械臂抓取
-> 返回原点 -> 放置水瓶 -> 结束
```

画面包含：

1. 简化室内房间边界。
2. 固定路线点。
3. 起点、桌前导航点和放置区标记。
4. 桌子、水瓶、Go2 和 D1 机械臂代理。

## 当前实现边界

1. Go2 使用固定航点插值表达导航结果。
2. 水瓶检测使用仿真真值代理，输出结构参考后续 YOLO 检测结果。
3. D1 机械臂使用几何代理表达抓取动作节奏。
4. 当前不做真实 SLAM 全量仿真，不做复杂物理抓取闭环。
5. 仿真配置集中在 `configs/sim/dogwalk_visual_demo.example.json`。

## 运行方式

检查环境：

```bash
./scripts/check_sim_env.sh
./scripts/check_visual_demo_assets.sh
```

运行视觉演示：

```bash
./scripts/run_dogwalk_visual_demo.sh
```

如果只想验证 IsaacLab 和 Go2 任务是否可用：

```bash
./scripts/run_go2_random_headless_check.sh
```

## 本机渲染问题

当前 RTX 4060 笔记本在 Isaac Sim GUI 中会崩溃，崩溃栈集中在：

```text
librtx.scenedb.plugin.so
libcarb.scenerenderer-rtx.plugin.so
libomni.hydra.rtx.plugin.so
```

已经尝试过：

1. 清理 Isaac 渲染缓存。
2. 禁用多 GPU。
3. 降低分辨率。
4. 强制 NVIDIA Vulkan ICD。
5. 关闭 NVIDIA Aftermath。
6. 将 NVIDIA 驱动从 `595.58.03` 升级到 `595.71.05`。

结果仍然崩溃。因此这台笔记本只作为代码整理和 headless 检查机器，视觉演示建议放到实验室 A6000 上运行。

## A6000 迁移步骤

复制项目后，在 A6000 上恢复 IsaacLab 和 Isaac Sim：

```bash
git clone https://github.com/isaac-sim/IsaacLab.git third_party/IsaacLab
cd third_party/IsaacLab
git checkout v2.3.2
ln -s /path/to/isaacsim _isaac_sim
TERM=xterm ./isaaclab.sh --install
```

回到项目根目录运行：

```bash
./scripts/check_sim_env.sh
./scripts/check_visual_demo_assets.sh
./scripts/run_dogwalk_visual_demo.sh
```

## 后续增强

1. 将 D1 URDF 转换为 USD，替换当前机械臂几何代理。
2. 增加真实相机渲染和图像检测流程，替换真值检测代理。
3. 制作更接近实验环境的桌子、房间、水瓶资产。
4. 录制完整仿真演示视频。
