# YOLO-World 实验

本目录保存 YOLO-World 相关复现记录。

## 当前结论

YOLO-World 不进入第一版主线。主线识别使用轻量 YOLO / TensorRT 识别 `bottle` 和 `cup`。

## 原因

- 第一版目标类别明确，不需要开放词汇能力。
- 实机部署更看重帧率、稳定性和 TensorRT 加速。
- YOLO-World 环境较重，调试成本高，容易影响演示稳定性。

## 保留内容

- `notes.md`：YOLO-World 室内物品检测复现记录。

