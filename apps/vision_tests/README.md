# 视觉识别测试

本目录用于后续保存 Jetson 摄像头取图和水瓶/水杯检测的单项测试。

## 技术路线

第一版实机 demo 建议使用轻量 YOLO 或 TensorRT 部署模型识别 `bottle` / `cup`。

YOLO-World 已复现过，但不作为第一版主线，原因见：

```text
experiments/yolo_world/README.md
```

## 第一版测试目标

1. 从 Go2 前置相机或 Jetson 摄像头获取一帧图像。
2. 运行轻量 YOLO 模型。
3. 输出类别、置信度、bbox 中心和 bbox 尺寸。
4. 给主状态机提供“目标是否在画面中心附近”的判断。
