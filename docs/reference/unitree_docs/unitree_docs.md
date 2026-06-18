# Unitree Go2 EDU 开发参考文档

> 本文档为 AI 开发助手的上下文提示词，概括了 Go2 EDU + D1 机械臂 + MID-360 雷达完整开发所需的关键信息。
> 目标任务：状态机 —— 导航到桌子 → 视觉识别水瓶 → 抓取 → 导航回来放下

---

## 1. 硬件拓扑与网络

### 1.1 设备清单

| 设备             | 型号            | IP 地址                      | 说明                            |
| ---------------- | --------------- | ---------------------------- | ------------------------------- |
| 机器狗运动控制板 | Go2 EDU 内置    | 192.168.123.161              | 底层运动控制、SportMode         |
| 狗背主控板       | Go2 内置 Ubuntu | 192.168.123.100              | 网关，机械臂代码运行处          |
| Jetson 拓展坞    | Orin NX/Nano    | 192.168.123.18               | 高算力：跑 YOLO、SLAM、导航决策 |
| 开发 PC          | Ubuntu          | 192.168.123.222 (有线) / .37 | 编译、调试、SSH                 |
| D1 机械臂        | D1-550          | 通过 .100 主控板 DDS 控制    | 6DOF + 1 夹爪                   |
| LiDAR            | MID-360         | 192.168.123.20               | SLAM 导航用                     |

### 1.2 网络连接

```
开发PC (.222/.37) ──── RJ45 ────┐
                                 ├── Go2 内部网络 (192.168.123.0/24)
Jetson (.18) ──── 拓展坞RJ45 ───┤
MID-360 (.20) ──── 以太网 ──────┤
D1 机械臂 ──── 通过 .100 ──────┤
运动控制板 (.161) ──────────────┘
```

### 1.3 登录凭证

- **Jetson SSH**: `ssh unitree@192.168.123.18`，密码 `123`
- **狗背主控**: `ssh ubuntu@192.168.123.100`，密码 `123`

---

## 2. Jetson 拓展坞环境

### 2.1 当前状态

| 项目       | 值                                        |
| ---------- | ----------------------------------------- |
| 系统       | Ubuntu 20.04, L4T R35.3.1 (JetPack 5.1.1) |
| CPU        | aarch64 (ARM Cortex-A78AE)                |
| 内存       | 16GB LPDDR5，可用 ~13GB                   |
| 硬盘       | 234GB NVMe，可用 203GB                    |
| TensorRT   | 8.5.2.2 (已装)                            |
| Python     | 3.8.10                                    |
| ROS2       | Foxy (/opt/ros/foxy)                      |
| CycloneDDS | 已编译 (/home/unitree/cyclonedds_ws/)     |

### 2.2 待安装项 (开发前必须完成)

- [ ] **SLAM 导航模块**: `/unitree/module/unitree_slam/` 不存在，需从拓展坞 Web 界面 (http://192.168.123.18) 刷入 SLAM 固件包 (`GO2_SLAM*.zip`)
- [ ] **PyTorch (aarch64)**: Jetson 需装 JetPack 对应版本，参考 NVIDIA 官方 whl
- [ ] **Ultralytics (YOLOv8)**: `pip3 install ultralytics`（依赖 PyTorch）
- [ ] **OpenCV**: 确认 `python3 -c "import cv2; print(cv2.__version__)"` 是否可用，不行则装

### 2.3 DDS 配置

- 配置文件: `/home/unitree/cyclonedds_ws/cyclonedds.xml`
- 网卡接口名: Jetson 上为 `eth0`
- **重要**: unitree_sdk2 与 ROS2 的 CycloneDDS 冲突，不能同时 source ROS2 环境和用 SDK2

---

## 3. 运动控制 (SportClient - 高层接口)

### 3.1 初始化

```cpp
#include <unitree/robot/go2/sport/sport_client.hpp>
ChannelFactory::Instance()->Init(0, "enp5s0"); // PC网卡名
SportClient sc;
sc.SetTimeout(10.0f);
sc.Init();
```

### 3.2 核心 API

| 方法                            | 说明                                                |
| ------------------------------- | --------------------------------------------------- |
| `Move(vx, vy, vyaw)`          | 速度控制: vx 前后 m/s, vy 左右 m/s, vyaw 旋转 rad/s |
| `StandUp()` / `StandDown()` | 站立/趴下                                           |
| `RecoveryStand()`             | 从任意姿态恢复站立                                  |
| `BalanceStand()`              | 平衡站立                                            |
| `Sit()` / `RiseSit()`       | 坐下/起立                                           |
| `Damp()`                      | 关节阻尼（急停）                                    |
| `StopMove()`                  | 停止运动                                            |
| `Euler(roll, pitch, yaw)`     | 调整身体姿态角                                      |
| `SpeedLevel(level)`           | 0=慢 1=中 2=快                                      |
| `TrajectoryFollow(points)`    | 跟踪路径点序列                                      |

### 3.3 运动状态 (SportModeState_)

- **Topic**: `rt/sportmodestate`
- **关键字段**:
  - `position[3]`: 里程计位置 [x, y, z] (惯性系)
  - `velocity[3]`: 速度 [vx, vy, vz] (体坐标系)
  - `yaw_speed`: 偏航角速度
  - `imu_state.rpy[3]`: 滚转/俯仰/偏航角 (rad)
  - `foot_force[4]`: 足端力
  - `mode`: 运动模式 (0=idle, 1=balanceStand, 3=locomotion, 5=lieDown, 7=damping...)
  - `gait_type`: 步态 (0=idle, 1=trot, 2=run, 3=climb...)

### 3.4 使用前提

- 在 App 中**关闭** `advance_sport`, `ai_sport` 服务
- **打开** `sport_mode` 服务
- 编译运行: `sudo ./app enp5s0` (需要 sudo)

---

## 4. 避障控制 (ObstaclesAvoidClient)

### 4.1 API

```cpp
#include <unitree/robot/go2/obstacles_avoid/obstacles_avoid_client.hpp>
ObstaclesAvoidClient sc;
sc.SetTimeout(5.0f);
sc.Init();
sc.SwitchSet(true);                    // 开启避障
sc.UseRemoteCommandFromApi(true);      // 夺取遥控器控制权（必须！）
sc.Move(vx, vy, vyaw);                // 带避障的速度控制
sc.MoveToIncrementPosition(x, y, yaw); // 增量位移 (各±2m, yaw±1.57rad)
sc.MoveToAbsolutePosition(x, y, yaw);  // 绝对位置 (世界坐标系)
// 完成后释放控制权:
sc.UseRemoteCommandFromApi(false);
sc.SwitchSet(false);
```

### 4.2 速度限制

- vx: [-1.5, +1.5] m/s
- vy: [-1.0, +1.0] m/s
- vyaw: [-1.57, +1.57] rad/s

---

## 5. SLAM 导航服务

### 5.1 前置条件

- 必须有 **Jetson 拓展坞** + **MID-360 或 XT16 雷达** (已满足)
- SLAM 模块需安装到 Jetson: `/unitree/module/unitree_slam/`
- 配置文件: `/unitree/module/unitree_slam/config/slam_interfaces_server_config/param.yaml`
  - 设置 `lidar_type: mid360`, `robot_type: Go2`

### 5.2 MID-360 在机体坐标系中的位姿

- 位置: (0.1870, 0, 0.0803) m
- 旋转: 绕 Y 轴 13 度

### 5.3 服务 API (JSON-RPC 风格)

服务名: `"slam_operate"`, 版本: `"1.0.0.1"`

| API ID         | 功能                  | 输入                                                                                                     |
| -------------- | --------------------- | -------------------------------------------------------------------------------------------------------- |
| **1801** | 开始建图              | `{"data": {"slam_type": "indoor"}}`                                                                    |
| **1802** | 结束建图并保存        | `{"data": {"address": "/home/unitree/map.pcd"}}`                                                       |
| **1804** | 初始化定位 (加载地图) | `{"data": {"x":0,"y":0,"z":0,"q_x":0,"q_y":0,"q_z":0,"q_w":1,"address":"/home/unitree/map.pcd"}}`      |
| **1102** | 导航到目标点          | `{"data": {"targetPose": {"x":2,"y":0,"z":0,"q_x":0,"q_y":0,"q_z":0,"q_w":1}, "mode":0, "speed":0.5}}` |
| **1201** | 暂停导航              | `{"data": {}}`                                                                                         |
| **1202** | 恢复导航              | `{"data": {}}`                                                                                         |
| **1901** | 关闭 SLAM             | `{"data": {}}`                                                                                         |

### 5.4 导航参数说明

- `mode`: 0=遇障碍绕行, 1=遇障碍停下
- `speed`: Go2 范围 0.2~0.8 m/s
- 单次导航距离限制: ≤10m 直线距离
- 最小可检测障碍物高度: 20cm

### 5.5 实时数据 Topic

| Topic                               | 类型          | 内容                       |
| ----------------------------------- | ------------- | -------------------------- |
| `rt/slam_info`                    | String (JSON) | 实时位姿、电池、电机温度等 |
| `rt/slam_key_info`                | String (JSON) | 导航任务结果反馈           |
| `rt/unitree/slam_mapping/odom`    | Odometry_     | 建图时的里程计             |
| `rt/unitree/slam_mapping/points`  | PointCloud2_  | 建图时的点云               |
| `rt/unitree/slam_relocation/odom` | Odometry_     | 定位时的里程计             |

### 5.6 关键 JSON 消息结构

**位姿信息 (rt/slam_info, type="pos_info")**:

```json
{
  "type": "pos_info",
  "data": {
    "currentPose": {"x":1.5, "y":1.5, "z":0, "q_x":0, "q_y":0, "q_z":0, "q_w":1},
    "pcdName": "map_name",
    "address": "/home/unitree/map.pcd"
  }
}
```

**导航状态 (rt/slam_info, type="ctrl_info")**:

```json
{
  "type": "ctrl_info",
  "data": {
    "is_arrived": false,
    "progress": {"completion_percentage": 0.12, "used_time": 12.3},
    "stateMachine": {"state": "follow", "vx": 0.5, "vy": 0, "vyaw": 0}
  }
}
```

**任务完成 (rt/slam_key_info, type="task_result")**:

```json
{
  "type": "task_result",
  "data": {"targetNodeName": 9999, "is_arrived": true}
}
```

### 5.7 使用注意

- 建图时**关闭避障模式** (头灯应为蓝色)
- 建图时不要用高速运动
- 连续使用不超过 30 分钟 (CPU 过热降频)
- 雷达**不可热插拔**

---

## 6. D1 机械臂控制

### 6.1 规格

| 参数       | 值                                                           |
| ---------- | ------------------------------------------------------------ |
| 型号       | D1-550                                                       |
| 自由度     | 6 轴 + 1 夹爪 (servo 0~6)                                    |
| 负载       | 500g (含夹爪重量)                                            |
| 最大臂展   | 550mm (不含爪), 670mm (含爪)                                 |
| 控制频率   | 10Hz                                                         |
| 通信方式   | DDS (RJ45 以太网)                                            |
| 夹爪行程   | 0~65mm                                                       |
| 各关节范围 | J0:±135, J1:±90, J2:±90, J3:±135, J4:±90, J5:±135 (度) |

### 6.2 DDS Topics

| Topic                   | 方向      | 消息类型          | 说明             |
| ----------------------- | --------- | ----------------- | ---------------- |
| `rt/arm_Command`      | → 机械臂 | ArmString_ (JSON) | 发送控制指令     |
| `rt/arm_Feedback`     | ← 机械臂 | ArmString_ (JSON) | 状态/错误反馈    |
| `current_servo_angle` | ← 机械臂 | PubServoInfo_     | 7 个舵机实时角度 |

### 6.3 JSON 指令协议

通用格式: `{"seq": N, "address": 1, "funcode": FC, "data": {...}}`

| FunCode     | 功能            | data 字段                                                      |
| ----------- | --------------- | -------------------------------------------------------------- |
| **1** | 单关节角度控制  | `{"id": 0~6, "angle": 度, "delay_ms": 0}`                    |
| **2** | 全关节角度控制  | `{"mode": 1, "angle0":..., "angle1":..., ..., "angle6":...}` |
| **5** | 全关节使能/失能 | `{"mode": 1}` 使能, `{"mode": 0}` 失能                     |
| **6** | 电机电源开关    | `{"power": 1}` 上电, `{"power": 0}` 断电                   |
| **7** | 归零位          | 无 data 字段                                                   |

- **mode 说明** (funcode 2): 0=小幅平滑运动, 1=大幅平滑运动
- **夹爪**: servo 6, angle=0 张开, angle≈50~90 闭合

### 6.4 完整操控流程 (重要!)

```
1. 使能关节:   funcode=5, mode=1
2. 电机上电:   funcode=6, power=1
3. 归零位:     funcode=7          (等待 3s)
4. 运动到目标: funcode=2, 设置所有关节角度  (等待 2s)
5. 闭合夹爪:   funcode=1, id=6, angle=50
6. [执行任务...]
7. 张开夹爪:   funcode=1, id=6, angle=0
8. 归零位:     funcode=7          (等待 3s)
9. 电机断电:   funcode=6, power=0
10. 失能关节:  funcode=5, mode=0
```

### 6.5 反馈消息

| 来源            | address | funcode | 含义                                                |
| --------------- | ------- | ------- | --------------------------------------------------- |
| rt/arm_Feedback | 2       | 1       | 关节角度反馈: angle0~angle6                         |
| rt/arm_Feedback | 2       | 3       | 状态反馈: enable_status, power_status, error_status |
| rt/arm_Feedback | 3       | 1       | 命令接收确认: recv_status                           |
| rt/arm_Feedback | 3       | 2       | 命令执行结果: exec_status                           |

### 6.6 SDK 位置

- D1_SDK 源码: `/home/jiangchen/桌面/dogwalk/Robot_arm/D1_SDK/`
- 运行位置: **狗背主控 192.168.123.100**
  - 路径: `~/marm_code/build/`
  - 测试命令: `cd ~/marm_code/build && ./test`
  - 清除残留进程: `ps -ef | grep -E "test|marm" | grep -v grep | awk '{print $2}' | xargs -r sudo kill -9`

---

## 7. LiDAR 数据接口

### 7.1 头部 4D LiDAR L1 (自带)

| Topic                           | 消息类型      | 说明                                               |
| ------------------------------- | ------------- | -------------------------------------------------- |
| `rt/utlidar/cloud`            | PointCloud2_  | 原始点云 (LiDAR 坐标系, 有运动畸变)                |
| `rt/utlidar/cloud_deskewed`   | PointCloud2_  | 去畸变点云 (世界坐标系)                            |
| `rt/utlidar/height_map_array` | HeightMap_    | 高度图 (空值=1.0e9)                                |
| `rt/utlidar/range_info`       | PointStamped_ | **三方向障碍物距离**: x=前方, y=左方, z=右方 |
| `rt/utlidar/switch`           | String_       | 发送 "ON"/"OFF" 控制开关                           |

### 7.2 MID-360 (SLAM 用)

- 由 SLAM 模块内部驱动 (`mid360_driver`)
- 点云数据在 SLAM 的 mapping/relocation topic 中发布

---

## 8. 视频流 (前置摄像头)

### 8.1 SDK 接口

```cpp
#include <unitree/robot/go2/video/video_client.hpp>
VideoClient vc;
vc.SetTimeout(10.0f);
vc.Init();
std::vector<uint8_t> image_data;
vc.GetImageSample(image_data); // 返回 JPEG 数据
```

### 8.2 相机参数

- 分辨率: 1080P (HD) 15fps 或 720P 15fps
- FOV: 120 度
- 光圈: F2.2
- **无深度信息** (纯 RGB)

### 8.3 YOLOv8 视觉方案 (待部署到 Jetson)

- **运行位置**: Jetson 192.168.123.18
- **检测目标**: 矿泉水瓶 (COCO 预训练模型中的 "bottle" 类，class_id=39)
- **推理引擎**: 建议 TensorRT (Jetson 已装 8.5.2.2) 加速
- **待安装**: PyTorch (aarch64 JetPack 5.1.1 版) + ultralytics

---

## 9. 低层运动控制 (LowCmd/LowState - 一般不用)

### 9.1 Topics

- 发布: `rt/lowcmd` (LowCmd_, 500Hz)
- 订阅: `rt/lowstate` (LowState_, 500Hz)

### 9.2 电机布局 (12 个有效)

| 电机序号  | 关节                         |
| --------- | ---------------------------- |
| 0, 1, 2   | FR 右前腿 (Hip, Thigh, Calf) |
| 3, 4, 5   | FL 左前腿                    |
| 6, 7, 8   | RR 右后腿                    |
| 9, 10, 11 | RL 左后腿                    |

### 9.3 关键常量

```cpp
PosStopF = 2.146E+9f   // 位置停止标志
VelStopF = 16000.0f     // 速度停止标志
MotorMode = 0x01        // 伺服模式
LowCmd Head = {0xFE, 0xEF}
LevelFlag = 0xFF
```

### 9.4 MotorCmd 结构

```cpp
uint8_t mode;   // 0x01 = 伺服模式
float q;        // 目标位置 (rad)
float dq;       // 目标速度 (rad/s)
float tau;      // 目标力矩 (N.m)
float kp;       // 位置刚度
float kd;       // 速度阻尼
```

### 9.5 关节限位

| 关节             | 范围           |
| ---------------- | -------------- |
| Hip (机身)       | -48° ~ +48°  |
| Thigh (前腿大腿) | -200° ~ +90° |
| Thigh (后腿大腿) | -260° ~ +30° |
| Calf (小腿)      | -156° ~ -48° |

---

## 10. 状态机设计参考 (SDK 自带)

### 10.1 架构模板 (example/state_machine/)

```
RobotController<USER_CTRL>
├── SimpleStateMachine (DAMPING → STAND → CTRL)
├── RobotInterface (电机 I/O 抽象)
├── Gamepad (遥控器输入)
└── USER_CTRL (自定义控制逻辑)
```

### 10.2 状态转换

```
DAMPING (kp=0, kd=2.0)
  ↓ (R2 按钮)
STAND (kp=40*ratio, kd=1.0*ratio, ratio 渐增 0→1)
  ↓ (A 按钮, ratio > 0.95)
CTRL (用户自定义控制)
  ↓ (L2+B 或终止条件)
DAMPING
```

---

## 11. 编译与运行

### 11.1 unitree_sdk2 编译

```bash
cd /home/jiangchen/桌面/dogwalk/unitree_sdk2
mkdir -p build && cd build
cmake ..
make
# 可执行文件在 build/bin/ 下
```

### 11.2 添加自定义程序

1. 在 `example/user/` 下写代码
2. 在 `example/CMakeLists.txt` 中添加: `add_executable(my_app user/my_app.cpp)`
3. 重新 make
4. 运行: `sudo ./bin/my_app enp5s0`

### 11.3 D1 机械臂编译 (在 .100 主控上)

```bash
cd ~/marm_code
mkdir -p build && cd build
cmake ..
make
```

---

## 12. 目标状态机 - 整体架构设计

### 12.1 状态流转

```
[INIT] → [NAV_TO_TABLE] → [SEARCH_BOTTLE] → [ALIGN_BOTTLE] → [GRASP] → [NAV_TO_HOME] → [PLACE] → [DONE]
         ↓ 失败              ↓ 未找到          ↓ 对不准        ↓ 抓取失败
         [ERROR]            [ROTATE_SEARCH]   [ADJUST]        [RETRY_GRASP]
```

### 12.2 各状态使用的接口

| 状态          | 主要接口                                          | 运行位置  |
| ------------- | ------------------------------------------------- | --------- |
| NAV_TO_TABLE  | SLAM 导航 (API 1804→1102), 监听 rt/slam_key_info | Jetson    |
| SEARCH_BOTTLE | VideoClient + YOLOv8                              | Jetson    |
| ALIGN_BOTTLE  | Move(vx,vy,vyaw) 微调 + YOLO 实时反馈             | Jetson/PC |
| GRASP         | D1 机械臂 (rt/arm_Command)                        | .100 主控 |
| NAV_TO_HOME   | SLAM 导航 (API 1102 返回原点)                     | Jetson    |
| PLACE         | D1 机械臂放下动作                                 | .100 主控 |

### 12.3 核心难点

1. **视觉定位无深度**: 单目摄像头无法直接获取水瓶 3D 位置，需要：
   - 方案 A: 已知水瓶尺寸，通过 bbox 大小估算距离
   - 方案 B: 走到固定距离后用固定抓取姿态
   - 方案 C: 利用 L1 LiDAR 的 range_info 辅助判断前方距离
2. **跨设备协调**: 状态机主程序在一个节点上，需通过 DDS 协调 .161(运动) + .100(机械臂) + .18(视觉/SLAM)
3. **SLAM→抓取过渡**: 导航到桌子附近后，需要切换到精细视觉对准模式

---

## 13. 重要注意事项

### 13.1 安全

- 旁边必须有人监控
- 用 `Damp()` 或 L2+B 可紧急停止
- 机械臂负载不超过 500g
- 电池电量低于预警时会自动趴下 (10分钟内)

### 13.2 DDS 冲突

- unitree_sdk2 和 ROS2 使用的 CycloneDDS 版本不同，**不能在同一进程中混用**
- 在 Jetson 打开终端时如果弹出选择，选**非 ROS** 环境来运行 SDK2 程序
- 如需 ROS2, 单独 source ROS2 环境并使用 unitree_ros2 封装

### 13.3 服务管理

- 运行自定义运动控制前，需在 App 中：
  - **关闭**: advance_sport, ai_sport
  - **打开**: sport_mode
- SLAM 导航时**关闭避障模式** (建图阶段)

### 13.4 调试工具

- `nmap -sP 192.168.123.0/24` - 扫描在线设备
- Jetson: `http://192.168.123.18` - Web 管理界面 (刷固件)
- ROS2: `ros2 topic list`, `ros2 topic echo /sportmodestate`
- RViz2: 可视化点云 (Fixed Frame: `odom` 或 `utlidar_lidar`)
