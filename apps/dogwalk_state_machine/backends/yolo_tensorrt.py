"""YOLO / TensorRT 视觉后端。

文件作用：
从摄像头读取图像并使用 Ultralytics YOLO 模型推理。
模型可以是 `.pt`、`.onnx` 或 TensorRT `.engine`，部署到 Jetson/A6000 后按配置替换即可。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

from ..interfaces import LoggerBackend
from ..models import DetectionResult


@dataclass
class YoloTensorRTVisionBackend:
    """基于 Ultralytics 的检测后端。"""

    model_path: Path
    camera_index: int
    confidence_threshold: float
    logger: LoggerBackend
    image_width: int = 1280
    image_height: int = 720

    def __post_init__(self) -> None:
        try:
            import cv2  # noqa: F401
            from ultralytics import YOLO
        except Exception as exc:
            raise RuntimeError("视觉后端缺少依赖，请安装 opencv-python 和 ultralytics，TensorRT engine 还需要对应 TensorRT 环境") from exc

        self._cv2 = cv2
        self._model = YOLO(str(self.model_path))

    def detect_objects(self, classes: Sequence[str]) -> list[DetectionResult]:
        """读取一帧图像并执行目标检测。"""

        cap = self._cv2.VideoCapture(self.camera_index)
        cap.set(self._cv2.CAP_PROP_FRAME_WIDTH, self.image_width)
        cap.set(self._cv2.CAP_PROP_FRAME_HEIGHT, self.image_height)
        ok, frame = cap.read()
        cap.release()
        if not ok:
            raise RuntimeError(f"无法从摄像头 {self.camera_index} 读取图像")

        results = self._model.predict(frame, conf=self.confidence_threshold, verbose=False)
        wanted = set(classes)
        detections: list[DetectionResult] = []
        for result in results:
            names = result.names
            for box in result.boxes:
                cls_id = int(box.cls[0])
                label = names.get(cls_id, str(cls_id))
                if label not in wanted:
                    continue
                conf = float(box.conf[0])
                x1, y1, x2, y2 = [float(value) for value in box.xyxy[0]]
                detections.append(
                    DetectionResult(
                        label=label,
                        confidence=conf,
                        center_px=((x1 + x2) * 0.5 - self.image_width * 0.5, (y1 + y2) * 0.5 - self.image_height * 0.5),
                        bbox_xyxy=(x1, y1, x2, y2),
                    )
                )
        detections.sort(key=lambda item: item.confidence, reverse=True)
        self.logger.info(f"YOLO 检测到 {len(detections)} 个目标")
        return detections

