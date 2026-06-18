# D1 机械臂测试

本目录保存 D1 机械臂的单项测试代码，用于后续实机抓取调试。

## 文件说明

| 文件 | 作用 |
| --- | --- |
| `d1_grasp_sequence_example.cpp` | 机械臂使能、上电、归零、移动、夹爪开合、断电的示例流程 |
| `get_arm_joint_angle.cpp` | 读取机械臂关节角反馈 |
| `arm_zero_control.cpp` | 控制机械臂归零 |
| `multiple_joint_angle_control.cpp` | 多关节角度控制示例 |

## 使用说明

机械臂实机测试通常在 Go2 机载 Ubuntu 上运行：

```bash
ssh ubuntu@192.168.123.100
cd ~/marm_code/build
./test
```

第一版抓取建议使用固定桌前位姿和预设关节序列，不先追求复杂逆解。
