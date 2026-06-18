# 第三方依赖恢复说明

`third_party/` 目录只上传本说明文件，不上传第三方大仓库本体。

## IsaacLab

用于 Isaac Sim 仿真、Go2 资产和已有 RL 实验记录。

```bash
git clone https://github.com/isaac-sim/IsaacLab.git third_party/IsaacLab
cd third_party/IsaacLab
git checkout v2.3.2
```

## Isaac Sim

Isaac Sim 体积较大，不进入 GitHub。安装后有两种接入方式。

方式一：建立软链接：

```bash
cd third_party/IsaacLab
ln -s /path/to/isaacsim _isaac_sim
```

方式二：运行前指定环境变量：

```bash
export ISAACSIM_PATH=/path/to/isaacsim
```

安装 IsaacLab 依赖：

```bash
cd third_party/IsaacLab
TERM=xterm ./isaaclab.sh --install
```

## Unitree SDK2

用于 Go2 高层运动控制测试。

```bash
git clone https://github.com/unitreerobotics/unitree_sdk2.git third_party/unitree_sdk2
```

本项目自己的 Go2 测试代码放在 `apps/go2_motion_tests/`，不建议直接依赖 SDK 示例目录作为主线入口。

## D1 机械臂 SDK 和 URDF

D1 机械臂资料来自本机已有配套包，建议恢复到：

```text
third_party/Robot_arm/
```

仿真和后续 USD 转换至少需要：

```text
third_party/Robot_arm/URDF/d1_description/urdf/d1_description.urdf
third_party/Robot_arm/URDF/d1_description/meshes/
```

实机测试需要 D1 SDK 中的 JSON 控制示例。

## 本机已有修改

本机曾对 IsaacLab Go2 配置和 Unitree SDK2 示例做过少量修改。正式上传时不上传第三方目录本体，必要修改应整理成 `apps/` 下的项目代码或单独补丁说明。
