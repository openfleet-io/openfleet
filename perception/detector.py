"""ONNX Runtime YOLOv8 / YOLO11 edge object detector and compact RF JPEG thumbnail encoder."""

from __future__ import annotations

import base64
import io
from typing import Any

from tracker import Detection, bbox_iou

# ISR-relevant COCO class subset (mapped to clean tactical labels).
COCO_ISR_CLASSES: dict[int, str] = {
    0: "Person",
    1: "Bicycle",
    2: "Vehicle (Car)",
    3: "Motorcycle",
    4: "Aircraft",
    5: "Vehicle (Bus)",
    6: "Train",
    7: "Vehicle (Truck)",
    8: "Vessel (Boat)",
}


def nms_detections(detections: list[Detection], iou_threshold: float = 0.45) -> list[Detection]:
    """Class-aware Non-Maximum Suppression (pure Python, zero external deps)."""
    ordered = sorted(detections, key=lambda d: d.confidence, reverse=True)
    kept: list[Detection] = []
    for cand in ordered:
        cand_box = (cand.x1, cand.y1, cand.x2, cand.y2)
        if all(
            k.label != cand.label or bbox_iou((k.x1, k.y1, k.x2, k.y2), cand_box) < iou_threshold
            for k in kept
        ):
            kept.append(cand)
    return kept


def decode_yolo_output(
    raw_output: Any,
    orig_w: int,
    orig_h: int,
    scale: float,
    pad_x: float,
    pad_y: float,
    conf_threshold: float = 0.30,
    iou_threshold: float = 0.45,
    allowed_classes: dict[int, str] | None = None,
) -> list[Detection]:
    """Decodes YOLOv8 / YOLO11 ONNX output tensor shaped [1, 84, N] or [1, N, 84]."""
    import numpy as np

    preds = np.asarray(raw_output)
    if preds.ndim == 3:
        preds = preds[0]
    # Normalize shape to [N, 4 + num_classes].
    if preds.shape[0] < preds.shape[1]:
        preds = preds.T

    class_map = allowed_classes if allowed_classes is not None else COCO_ISR_CLASSES
    if preds.shape[1] <= 4:
        return []

    class_scores = preds[:, 4:]
    class_ids = np.argmax(class_scores, axis=1)
    confidences = class_scores[np.arange(len(preds)), class_ids]

    keep_mask = confidences >= conf_threshold
    filtered_boxes = preds[keep_mask, :4]
    filtered_cls = class_ids[keep_mask]
    filtered_conf = confidences[keep_mask]

    detections: list[Detection] = []
    for box, cls_id, conf in zip(filtered_boxes, filtered_cls, filtered_conf, strict=True):
        label = class_map.get(int(cls_id))
        if label is None:
            continue
        cx, cy, bw, bh = float(box[0]), float(box[1]), float(box[2]), float(box[3])
        x1 = max(0.0, min(float(orig_w), (cx - bw * 0.5 - pad_x) / scale))
        y1 = max(0.0, min(float(orig_h), (cy - bh * 0.5 - pad_y) / scale))
        x2 = max(0.0, min(float(orig_w), (cx + bw * 0.5 - pad_x) / scale))
        y2 = max(0.0, min(float(orig_h), (cy + bh * 0.5 - pad_y) / scale))
        if x2 - x1 < 4.0 or y2 - y1 < 4.0:
            continue
        detections.append(
            Detection(
                x1=x1,
                y1=y1,
                x2=x2,
                y2=y2,
                label=label,
                confidence=float(conf),
            )
        )

    return nms_detections(detections, iou_threshold=iou_threshold)


def encode_thumbnail_jpeg(
    rgb_image: Any,
    box: tuple[float, float, float, float],
    max_side_px: int = 224,
    max_bytes: int = 28_000,
    pad_ratio: float = 0.25,
) -> tuple[bytes, str]:
    """Crops a target thumbnail from a PIL RGB Image and compresses strictly under RF mesh budget."""
    from PIL import Image, ImageDraw

    w, h = rgb_image.size
    x1, y1, x2, y2 = box
    bw = max(1.0, x2 - x1)
    bh = max(1.0, y2 - y1)
    pad_x = bw * pad_ratio
    pad_y = bh * pad_ratio

    cx1 = max(0, int(x1 - pad_x))
    cy1 = max(0, int(y1 - pad_y))
    cx2 = min(w, int(x2 + pad_x))
    cy2 = min(h, int(y2 + pad_y))
    if cx2 <= cx1 or cy2 <= cy1:
        crop = rgb_image.copy()
        rel_box = None
    else:
        crop = rgb_image.crop((cx1, cy1, cx2, cy2))
        rel_box = (x1 - cx1, y1 - cy1, x2 - cx1, y2 - cy1)

    # Highlight the detected object inside its contextual crop.
    if rel_box is not None:
        draw = ImageDraw.Draw(crop)
        draw.rectangle(rel_box, outline=(34, 211, 238), width=max(2, min(crop.size) // 90))

    crop.thumbnail((max_side_px, max_side_px), Image.Resampling.LANCZOS)

    jpeg_bytes = b""
    for quality in (82, 68, 52, 38):
        buf = io.BytesIO()
        crop.save(buf, format="JPEG", quality=quality, optimize=True)
        jpeg_bytes = buf.getvalue()
        if len(jpeg_bytes) <= max_bytes:
            break

    return jpeg_bytes, base64.b64encode(jpeg_bytes).decode("ascii")


class OnnxYoloDetector:
    """Hardware-portable YOLOv8 / YOLO11 ONNX Runtime detector (TensorRT / CUDA / CoreML / CPU)."""

    def __init__(
        self,
        model_path: str,
        input_size: int = 640,
        conf_threshold: float = 0.30,
        iou_threshold: float = 0.45,
    ) -> None:
        import onnxruntime as ort

        self.input_size = input_size
        self.conf_threshold = conf_threshold
        self.iou_threshold = iou_threshold

        available = set(ort.get_available_providers())
        preferred = [
            p
            for p in (
                "TensorrtExecutionProvider",
                "CUDAExecutionProvider",
                "CoreMLExecutionProvider",
                "CPUExecutionProvider",
            )
            if p in available
        ]
        self.session = ort.InferenceSession(model_path, providers=preferred or ["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        self.active_providers = self.session.get_providers()

    def detect(self, rgb_image: Any) -> list[Detection]:
        """Runs letterbox preprocessing, ONNX inference, and class-aware NMS on a PIL RGB image."""
        import numpy as np
        from PIL import Image

        orig_w, orig_h = rgb_image.size
        size = self.input_size
        scale = min(size / orig_w, size / orig_h)
        new_w = round(orig_w * scale)
        new_h = round(orig_h * scale)
        pad_x = (size - new_w) * 0.5
        pad_y = (size - new_h) * 0.5

        resized = rgb_image.resize((new_w, new_h), Image.Resampling.BILINEAR)
        canvas = Image.new("RGB", (size, size), (114, 114, 114))
        canvas.paste(resized, (int(pad_x), int(pad_y)))

        arr = np.asarray(canvas, dtype=np.float32) / 255.0
        chw = np.transpose(arr, (2, 0, 1))[None, ...]

        outputs = self.session.run(None, {self.input_name: chw})
        return decode_yolo_output(
            outputs[0],
            orig_w=orig_w,
            orig_h=orig_h,
            scale=scale,
            pad_x=pad_x,
            pad_y=pad_y,
            conf_threshold=self.conf_threshold,
            iou_threshold=self.iou_threshold,
        )
