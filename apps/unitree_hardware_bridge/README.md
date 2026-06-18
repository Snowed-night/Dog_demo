# Unitree 硬件桥

本目录保存实机接入用的 C++ 桥接程序。

## 文件内容

- `CMakeLists.txt`：构建 `dogwalk_unitree_bridge`。
- `src/dogwalk_unitree_bridge.cpp`：封装 SLAM 导航 API、Go2 高层运动和 D1 机械臂 DDS 指令。

## 使用方式

```bash
cmake -S apps/unitree_hardware_bridge -B build/unitree_hardware_bridge \
  -DUNITREE_SDK2_DIR=$PWD/third_party/unitree_sdk2 \
  -DD1_SDK_DIR=$PWD/third_party/Robot_arm/D1_SDK
cmake --build build/unitree_hardware_bridge -j
```

实机运行示例：

```bash
./build/unitree_hardware_bridge/dogwalk_unitree_bridge --iface enp5s0 slam-load-map /home/unitree/dogwalk_demo.pcd
./build/unitree_hardware_bridge/dogwalk_unitree_bridge --iface enp5s0 slam-nav 2.0 0.0 0.0 0 0 0 1 0.35 0
./build/unitree_hardware_bridge/dogwalk_unitree_bridge --iface enp5s0 arm-home
```

## 注意

运行前确认机器狗、Jetson、MID-360、D1 机械臂都在同一个 `192.168.123.0/24` 网段。

