# Unitree GO2 强化学习训练优化总结

> 任务：使用 Isaac Lab 训练 Unitree GO2 机器狗以正常的四足姿态向前行走，并能上楼梯。
> 修改文件：`IsaacLab/source/isaaclab_tasks/isaaclab_tasks/manager_based/locomotion/velocity/config/go2/rough_env_cfg.py`

---

## 一、问题演进与诊断

### 问题 1：机器狗倒退或侧着走

**训练命令：**

```bash
./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/train.py \
    --task Isaac-Velocity-Rough-Unitree-Go2-v0 \
    --num_envs 2048 --max_iterations 1000 --headless
```

**根本原因：**
原始配置中速度命令的范围对前后左右一视同仁：

- `lin_vel_x = (-1.0, 1.0)`：前/后等概率
- `lin_vel_y = (-1.0, 1.0)`：左/右与前后同等权重
- `heading_command = True`：通过 yaw 间接控制朝向，机器狗可以原地转向后退着走完成"x 方向速度"任务

策略陷入了局部最优：靠侧步或后退就能得到奖励，没有动力学正确的前进策略。

### 问题 2：第一次修改后机器狗趴着走，且不会上楼梯

第一次修复了方向问题，但策略发现了另一个 bug：**趴下来贴着地面拖行**也能拿到速度跟踪奖励，因为：

- 没有身高约束 → 趴下不被惩罚
- `undesired_contacts` 被禁用 → 大腿小腿蹭地不被惩罚
- `feet_air_time` 权重仅 0.01 → 抬腿奖励几乎为零
- 没有 `feet_slide` 惩罚 → 脚滑行不被惩罚

趴着走的另一后果是**完全无法上楼梯**——身体贴地，腿没有抬起的动作模式，遇到台阶就被卡住。

---

## 二、解决方案：分阶段调整策略

## 阶段 1：修正速度命令分布与方向

```python
# ---- 命令空间偏向前进 ----
self.commands.base_velocity.ranges.lin_vel_x = (0.5, 1.5)   # 只采样正向速度
self.commands.base_velocity.ranges.lin_vel_y = (-0.3, 0.3)  # 收窄横向速度
self.commands.base_velocity.ranges.ang_vel_z = (-0.5, 0.5)
self.commands.base_velocity.heading_command = False         # 关闭 heading 控制
self.commands.base_velocity.rel_standing_envs = 0.02
self.commands.base_velocity.rel_heading_envs = 0.0
```

**作用：** 训练样本主要是"前进"指令，让策略只能学会向前走。

### 阶段 2：引入正常步态约束（关键改动）

#### (1) 速度跟踪奖励加重

```python
self.rewards.track_lin_vel_xy_exp.weight = 2.0   # 1.0 → 2.0
self.rewards.track_ang_vel_z_exp.weight  = 1.0   # 0.5 → 1.0
```

#### (2) 新增 base_height_l2（最重要：防止趴着走）

```python
self.rewards.base_height_l2 = RewTerm(
    func=mdp_core.base_height_l2,
    weight=-10.0,
    params={
        "target_height": 0.34,                     # GO2 标准站立高度 ≈ 0.34m
        "asset_cfg": SceneEntityCfg("robot"),
        "sensor_cfg": SceneEntityCfg("height_scanner"),  # 用高度扫描适配地形
    },
)
```

> `sensor_cfg` 的作用：在崎岖地面上动态调整目标身高，避免楼梯/起伏地形上误罚。

#### (3) 加重身体水平惩罚

```python
self.rewards.flat_orientation_l2.weight = -2.0   # 0.0 → -2.0
```

#### (4) 大幅提升 feet_air_time（鼓励抬腿）

```python
self.rewards.feet_air_time.params["sensor_cfg"].body_names = ".*_foot"
self.rewards.feet_air_time.params["threshold"] = 0.4   # 0.5 → 0.4
self.rewards.feet_air_time.weight = 0.5                 # 0.01 → 0.5
```

#### (5) 新增 feet_slide 惩罚（禁止脚滑行）

```python
self.rewards.feet_slide = RewTerm(
    func=mdp.feet_slide,
    weight=-0.5,
    params={
        "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_foot"),
        "asset_cfg":  SceneEntityCfg("robot",          body_names=".*_foot"),
    },
)
```

#### (6) 恢复并扩展 undesired_contacts（禁止大腿/小腿触地）

```python
self.rewards.undesired_contacts = RewTerm(
    func=mdp_core.undesired_contacts,
    weight=-1.0,
    params={
        "sensor_cfg": SceneEntityCfg("contact_forces", body_names=[".*_thigh", ".*_calf"]),
        "threshold": 1.0,
    },
)
```

#### (7) 新增 joint_deviation_l1（保持站立姿态）

```python
self.rewards.joint_deviation_l1 = RewTerm(
    func=mdp_core.joint_deviation_l1,
    weight=-0.2,
    params={"asset_cfg": SceneEntityCfg("robot")},
)
```

#### (8) 启用 dof_pos_limits（关节极限保护）

```python
self.rewards.dof_pos_limits.weight = -1.0   # 0.0 → -1.0
```

#### (9) 其它正则化项

```python
self.rewards.lin_vel_z_l2.weight   = -2.0
self.rewards.ang_vel_xy_l2.weight  = -0.1
self.rewards.dof_torques_l2.weight = -0.0002
self.rewards.dof_acc_l2.weight     = -2.5e-7
self.rewards.action_rate_l2.weight = -0.01
```

---

## 三、奖励项一览表

| #  | 奖励项                   | 权重             | 作用                   |
| -- | ------------------------ | ---------------- | ---------------------- |
| 1  | `track_lin_vel_xy_exp` | **+2.0**   | 跟踪线速度（前进任务） |
| 2  | `track_ang_vel_z_exp`  | **+1.0**   | 跟踪角速度（转向任务） |
| 3  | `base_height_l2`       | **−10.0** | 维持 0.34m 站立高度    |
| 4  | `flat_orientation_l2`  | −2.0            | 身体水平，不歪不倾     |
| 5  | `feet_air_time`        | **+0.5**   | 鼓励抬腿摆动           |
| 6  | `feet_slide`           | −0.5            | 禁止脚在地面滑行       |
| 7  | `undesired_contacts`   | −1.0            | 禁止大腿/小腿触地      |
| 8  | `joint_deviation_l1`   | −0.2            | 关节贴近默认姿态       |
| 9  | `dof_pos_limits`       | −1.0            | 关节极限保护           |
| 10 | `lin_vel_z_l2`         | −2.0            | 抑制垂直晃动           |
| 11 | `ang_vel_xy_l2`        | −0.1            | 抑制 roll/pitch        |
| 12 | `dof_torques_l2`       | −2e-4           | 节能                   |
| 13 | `dof_acc_l2`           | −2.5e-7         | 平滑加速度             |
| 14 | `action_rate_l2`       | −0.01           | 平滑动作               |

---

## 四、设计原则总结

1. **任务奖励 vs. 风格惩罚平衡**：任务奖励（速度跟踪）必须够大才能学到动作，但单纯放大任务奖励会让策略寻找"作弊"路径（趴着走、侧步）；风格类惩罚必须显式施加。
2. **身高约束是四足训练的灵魂**：没有 `base_height_l2`，策略一定会找到摩擦前进的捷径。
3. **抬腿奖励 + 滑行惩罚配对使用**：单独 `feet_air_time` 不够，必须同时禁止脚拖行。
4. **地形感知的身高目标**：使用 `sensor_cfg=height_scanner` 让目标高度跟着地形走，避免上楼梯时因身高异常被惩罚。
5. **命令空间分布很重要**：训练命令的范围决定策略的"工作范围"，把负 x 移除是从源头杜绝倒退。

---

## 五、推荐训练命令

```bash
./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/train.py \
    --task Isaac-Velocity-Rough-Unitree-Go2-v0 \
    --num_envs 2048 --max_iterations 1500 --headless
```

> 迭代次数从 1000 提升到 **1500**：新增多项约束后策略空间变窄，需要更多迭代收敛。

播放训练好的策略：

```bash
./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/play.py \
    --task Isaac-Velocity-Rough-Unitree-Go2-v0 --num_envs 32
```

---

## 六、后续可调方向

如果训练后仍有问题，可按以下方向微调：

| 现象               | 调整建议                                                                        |
| ------------------ | ------------------------------------------------------------------------------- |
| 步频过低、慢吞吞   | 提高 `feet_air_time.weight`（如 0.5→1.0），降低 `threshold`（如 0.4→0.3） |
| 仍有少量蹬地拖行   | 加重 `feet_slide.weight`（如 −0.5→−1.0）                                   |
| 身体晃动过大       | 加重 `flat_orientation_l2`（如 −2.0→−5.0）                                 |
| 上楼梯时身体撞台阶 | 适当降低 `base_height_l2.weight`（如 −10.0→−5.0），让策略有空间抬高身体    |
| 步态僵硬           | 减小 `joint_deviation_l1.weight`（如 −0.2→−0.05）                          |
| 策略震荡           | 加重 `action_rate_l2.weight`（如 −0.01→−0.05）                             |

---

**修改日期：** 2026-05-07
**修改文件：** `IsaacLab/source/isaaclab_tasks/isaaclab_tasks/manager_based/locomotion/velocity/config/go2/rough_env_cfg.py`
