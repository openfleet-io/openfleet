# OpenFleet Edge AI Perception Sidecar

Decoupled onboard vision pipeline that runs **YOLOv8 / YOLO11 via ONNX Runtime** (CPU, Apple CoreML, CUDA, or NVIDIA Jetson TensorRT), tracks objects stably across frames (`IoUTracker`), projects pixel bounding boxes into real **WGS84 ground coordinates** using the host drone's live Pose and gimbal pitch, crops compact `<= 24 KB` RF-friendly JPEG thumbnails, and publishes fused `Track` entities straight into OpenFleet C2.

## Quickstart

```bash
pip install -r perception/requirements.txt

# Run against an aerial image, MP4 video clip, RTSP gimbal stream, or webcam (0)
python perception/sidecar.py \
  --source path/to/aerial_traffic.mp4 \
  --model perception/models/yolov8n.onnx \
  --drone-id drone-1 \
  --c2 http://127.0.0.1:8080 \
  --pitch-deg -55 \
  --fps 2 \
  --loop
```

## Run Unit Tests

```bash
python -m unittest discover -s perception -v
```
