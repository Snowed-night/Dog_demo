# SLAM 测试

本目录用于后续封装 Unitree 官方 SLAM 的单项测试。

## 目标

第一版实机主线不使用 3DGS 做 SLAM，而是使用 Go2 + MID-360 + Unitree SLAM API 完成建图和目标点导航。

## 需要封装的接口

| API ID | 作用 |
| --- | --- |
| `1801` | 开始建图 |
| `1802` | 结束建图并保存地图 |
| `1804` | 加载地图并初始化定位 |
| `1102` | 导航到目标点 |
| `1201` | 暂停导航 |
| `1202` | 继续导航 |
| `1901` | 关闭 SLAM |

## 参考资料

```text
docs/reference/unitree_docs/SLAM.md
docs/reference/unitree_docs/unitree_docs.md
docs/technical_route.md
```
