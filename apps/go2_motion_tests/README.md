# Go2 运动测试

本目录保存 Go2 高层运动控制的单项测试代码。

## 文件说明

| 文件 | 作用 |
| --- | --- |
| `app_height.cpp` | 基于 Unitree SDK2 的 Go2 高度/姿态相关运动测试 |

## 使用说明

当前文件来自早期 SDK 示例整理，实际构建仍依赖：

```text
third_party/unitree_sdk2/
```

构建脚本：

```bash
./scripts/build_unitree_sdk2.sh
```

运行示例：

```bash
sudo ./third_party/unitree_sdk2/build/bin/app enp5s0
```

运行前需要确认机器狗运动模式和网络接口正确，避免和官方运动服务冲突。
