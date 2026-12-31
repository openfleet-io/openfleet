"""Unit tests for the OpenFleet Edge AI Perception pipeline (geo-projection, tracker, YOLO decode)."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from detector import COCO_ISR_CLASSES, nms_detections
from geo_project import METERS_PER_DEG_LAT, CameraModel, DronePose, pixel_to_wgs84
from tracker import Detection, IoUTracker


class PerceptionUnitTests(unittest.TestCase):
    def test_nadir_center_pixel_projects_directly_under_drone(self) -> None:
        pose = DronePose(lat_deg=37.4275, lon_deg=-122.1697, alt_rel_m=50.0, heading_deg=0.0)
        cam = CameraModel(width_px=1280, height_px=720, hfov_deg=72.0, vfov_deg=45.0, pitch_deg=-90.0)
        proj = pixel_to_wgs84(640.0, 360.0, pose, cam)
        self.assertIsNotNone(proj)
        assert proj is not None
        self.assertAlmostEqual(proj.east_offset_m, 0.0, places=3)
        self.assertAlmostEqual(proj.north_offset_m, 0.0, places=3)
        self.assertAlmostEqual(proj.slant_range_m, 50.0, places=3)

    def test_oblique_45_deg_projects_one_altitude_ahead_along_heading(self) -> None:
        cam = CameraModel(width_px=1280, height_px=720, hfov_deg=72.0, vfov_deg=45.0, pitch_deg=-45.0)
        # Facing North (0 deg) -> +50m North, 0m East.
        p_north = pixel_to_wgs84(640.0, 360.0, DronePose(37.4275, -122.1697, 50.0, 0.0), cam)
        assert p_north is not None
        self.assertAlmostEqual(p_north.north_offset_m, 50.0, places=2)
        self.assertAlmostEqual(p_north.east_offset_m, 0.0, places=2)
        self.assertAlmostEqual(p_north.lat_deg - 37.4275, 50.0 / METERS_PER_DEG_LAT, places=6)

        # Facing East (90 deg) -> +50m East, 0m North.
        p_east = pixel_to_wgs84(640.0, 360.0, DronePose(37.4275, -122.1697, 50.0, 90.0), cam)
        assert p_east is not None
        self.assertAlmostEqual(p_east.east_offset_m, 50.0, places=2)
        self.assertAlmostEqual(p_east.north_offset_m, 0.0, places=2)
        self.assertAlmostEqual(p_east.slant_range_m, math.sqrt(50.0**2 + 50.0**2), places=2)

    def test_above_horizon_ray_returns_none(self) -> None:
        # Level camera (0 deg pitch) looking at top pixel -> ray points upward above horizon.
        pose = DronePose(lat_deg=37.4275, lon_deg=-122.1697, alt_rel_m=40.0, heading_deg=0.0)
        cam = CameraModel(width_px=1280, height_px=720, pitch_deg=0.0)
        self.assertIsNone(pixel_to_wgs84(640.0, 50.0, pose, cam))

    def test_iou_tracker_maintains_ids_and_retires_stale_tracks(self) -> None:
        tracker = IoUTracker(iou_threshold=0.25, max_missed=2, min_hits=1)
        f1 = tracker.update(
            [
                Detection(100, 100, 180, 160, "Vehicle (Car)", 0.88),
                Detection(400, 300, 440, 380, "Person", 0.79),
            ]
        )
        self.assertEqual(len(f1), 2)
        id_by_label = {t.label: t.track_id for t in f1}

        # Frame 2: car moves slightly right, person disappears.
        f2 = tracker.update([Detection(112, 102, 192, 162, "Vehicle (Car)", 0.91)])
        self.assertEqual(len(f2), 1)
        self.assertEqual(f2[0].track_id, id_by_label["Vehicle (Car)"])
        self.assertEqual(f2[0].hits, 2)

        # Frame 3..5: no detections -> both tracks eventually expire cleanly.
        for _ in range(3):
            out = tracker.update([])
            self.assertEqual(out, [])

    def test_nms_suppresses_overlapping_duplicates(self) -> None:
        dets = [
            Detection(10, 10, 100, 100, "Vehicle (Truck)", 0.92),
            Detection(14, 12, 102, 98, "Vehicle (Truck)", 0.71),  # duplicate overlap
            Detection(250, 250, 310, 320, "Vehicle (Truck)", 0.85),  # distinct vehicle
        ]
        kept = nms_detections(dets, iou_threshold=0.45)
        self.assertEqual(len(kept), 2)
        self.assertAlmostEqual(kept[0].confidence, 0.92)
        self.assertAlmostEqual(kept[1].confidence, 0.85)
        self.assertIn(7, COCO_ISR_CLASSES)


if __name__ == "__main__":
    unittest.main()
