"""OpenFleet Edge AI Vision Sidecar.

Ingests video/RTSP/image frames, runs ONNX Runtime YOLO detection + persistent IoU tracking,
projects pixel detections through the host drone's live WGS84 Pose + gimbal pitch onto the ground
plane, encodes compact RF JPEG thumbnails, and publishes fused Track entities into OpenFleet C2.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import Any

# Allow importing both sibling perception modules and sdk/python/openfleet_sdk.py directly.
_PERCEPTION_DIR = Path(__file__).resolve().parent
_SDK_DIR = _PERCEPTION_DIR.parent / "sdk" / "python"
for _p in (str(_PERCEPTION_DIR), str(_SDK_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from detector import OnnxYoloDetector, encode_thumbnail_jpeg
from geo_project import CameraModel, DronePose, pixel_to_wgs84
from openfleet_sdk import OpenFleetClient
from tracker import IoUTracker


def fetch_host_drone_pose(
    client: OpenFleetClient,
    drone_id: str,
    fallback_lat: float,
    fallback_lon: float,
    fallback_alt_m: float,
    fallback_heading_deg: float,
) -> tuple[DronePose, float, float]:
    """Reads live aircraft Pose + camera FOV from OpenFleet C2, with safe hover fallback."""
    try:
        snap = client.get_state()
        for ent in snap.get("entities", []):
            if ent.get("id") == drone_id and ent.get("pose"):
                g = ent["pose"].get("global") or {}
                cap = ent.get("capability") or {}
                alt = float(g.get("alt_rel_m", 0.0))
                pose = DronePose(
                    lat_deg=float(g.get("lat_deg", fallback_lat)),
                    lon_deg=float(g.get("lon_deg", fallback_lon)),
                    # If aircraft is still landed on dock during bench testing, use fallback altitude.
                    alt_rel_m=alt if alt >= 5.0 else fallback_alt_m,
                    heading_deg=float(ent["pose"].get("heading_deg", fallback_heading_deg)),
                )
                return (
                    pose,
                    float(cap.get("sensor_hfov_deg", 72.0)),
                    float(cap.get("sensor_vfov_deg", 45.0)),
                )
    except (OSError, ValueError, KeyError) as exc:
        print(f"[OpenFleet Vision] Using fallback pose for {drone_id}: {exc}")
    return (
        DronePose(
            lat_deg=fallback_lat,
            lon_deg=fallback_lon,
            alt_rel_m=fallback_alt_m,
            heading_deg=fallback_heading_deg,
        ),
        72.0,
        45.0,
    )


def iter_frames(source: str, loop: bool = False):
    """Yields PIL RGB frames from an image file, video file, RTSP URL, or webcam index."""
    from PIL import Image

    src_path = Path(source)
    if src_path.is_file() and src_path.suffix.lower() in {".jpg", ".jpeg", ".png", ".webp", ".bmp"}:
        img = Image.open(src_path).convert("RGB")
        while True:
            yield img
            if not loop:
                break
        return

    import cv2

    cap_src: Any = int(source) if source.isdigit() else source
    while True:
        cap = cv2.VideoCapture(cap_src)
        if not cap.isOpened():
            raise RuntimeError(f"Failed to open video/stream source: {source}")
        try:
            while True:
                ok, frame_bgr = cap.read()
                if not ok:
                    break
                frame_rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
                yield Image.fromarray(frame_rgb)
        finally:
            cap.release()
        if not loop:
            break


def run_sidecar(args: argparse.Namespace) -> int:
    client = OpenFleetClient(args.c2)
    detector = OnnxYoloDetector(
        model_path=args.model,
        input_size=args.imgsz,
        conf_threshold=args.conf,
        iou_threshold=args.iou,
    )
    tracker = IoUTracker(iou_threshold=0.25, max_missed=8, min_hits=args.min_hits)
    print(
        f"[OpenFleet Vision] Model={args.model} providers={detector.active_providers} "
        f"drone={args.drone_id} c2={args.c2} pitch={args.pitch_deg}deg"
    )

    frame_period = 1.0 / max(0.5, args.fps)
    published_total = 0
    frame_idx = 0

    for rgb_frame in iter_frames(args.source, loop=args.loop):
        t0 = time.monotonic()
        frame_idx += 1

        pose, hfov, vfov = fetch_host_drone_pose(
            client,
            drone_id=args.drone_id,
            fallback_lat=args.lat,
            fallback_lon=args.lon,
            fallback_alt_m=args.alt_m,
            fallback_heading_deg=args.heading_deg,
        )
        cam = CameraModel(
            width_px=rgb_frame.size[0],
            height_px=rgb_frame.size[1],
            hfov_deg=hfov,
            vfov_deg=vfov,
            pitch_deg=args.pitch_deg,
        )

        detections = detector.detect(rgb_frame)
        tracks = tracker.update(detections)

        for tr in tracks:
            u_px, v_px = tr.ground_contact_uv
            proj = pixel_to_wgs84(u_px, v_px, pose, cam)
            if proj is None:
                continue
            thumb_bytes, thumb_b64 = encode_thumbnail_jpeg(
                rgb_frame,
                (tr.x1, tr.y1, tr.x2, tr.y2),
                max_bytes=args.max_thumb_bytes,
            )
            entity_id = f"vision-{args.drone_id}-{tr.track_id}"
            client.publish_external_track(
                classification=tr.label,
                confidence=tr.confidence,
                lon_deg=proj.lon_deg,
                lat_deg=proj.lat_deg,
                source_sensor=f"{args.drone_id}-yolo",
                entity_id=entity_id,
                position_std_m=proj.position_std_m,
                heading_deg=pose.heading_deg,
                thumbnail_jpeg_b64=thumb_b64,
            )
            published_total += 1
            if frame_idx <= 3 or frame_idx % 10 == 0:
                print(
                    f"  [frame {frame_idx}] {entity_id}: {tr.label} ({tr.confidence:.0%}) "
                    f"@ ({proj.lat_deg:.6f}, {proj.lon_deg:.6f}) +/-{proj.position_std_m:.1f}m "
                    f"thumb={len(thumb_bytes)}B"
                )

        if args.max_frames > 0 and frame_idx >= args.max_frames:
            break

        elapsed = time.monotonic() - t0
        if elapsed < frame_period:
            time.sleep(frame_period - elapsed)

    print(f"[OpenFleet Vision] Finished {frame_idx} frame(s), published {published_total} track update(s).")
    return 0


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="OpenFleet Edge AI Perception Sidecar (ONNX YOLO)")
    p.add_argument("--source", required=True, help="Image path, MP4 video, RTSP URL, or webcam index (0)")
    p.add_argument("--model", required=True, help="Path to YOLOv8 / YOLO11 ONNX model (e.g. yolov8n.onnx)")
    p.add_argument("--drone-id", default="drone-1", help="Host aircraft ID in OpenFleet C2")
    p.add_argument("--c2", default="http://127.0.0.1:8080", help="OpenFleet C2 Gateway base URL")
    p.add_argument("--pitch-deg", type=float, default=-55.0, help="Gimbal pitch (-90 nadir, -45 oblique)")
    p.add_argument("--lat", type=float, default=37.4275, help="Fallback latitude if drone not yet in C2")
    p.add_argument("--lon", type=float, default=-122.1697, help="Fallback longitude if drone not yet in C2")
    p.add_argument("--alt-m", type=float, default=45.0, help="Fallback altitude (m) when testing on dock")
    p.add_argument("--heading-deg", type=float, default=20.0, help="Fallback compass heading (deg)")
    p.add_argument("--imgsz", type=int, default=640, help="YOLO ONNX input resolution")
    p.add_argument("--conf", type=float, default=0.30, help="Minimum detection confidence")
    p.add_argument("--iou", type=float, default=0.45, help="NMS IoU threshold")
    p.add_argument("--min-hits", type=int, default=1, help="Minimum consecutive hits before publishing")
    p.add_argument("--fps", type=float, default=2.0, help="Target perception publish rate (Hz)")
    p.add_argument("--max-thumb-bytes", type=int, default=24000, help="RF mesh JPEG thumbnail budget (bytes)")
    p.add_argument("--max-frames", type=int, default=0, help="Stop after N frames (0 = run until EOF)")
    p.add_argument("--loop", action="store_true", help="Loop image/video continuously for live demos")
    return p.parse_args(argv)


if __name__ == "__main__":
    raise SystemExit(run_sidecar(parse_args()))
