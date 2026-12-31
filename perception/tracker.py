"""Persistent multi-object IoU tracker for edge vision sidecars."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Detection:
    """Single-frame bounding-box detection in pixel coordinates (x1, y1, x2, y2)."""

    x1: float
    y1: float
    x2: float
    y2: float
    label: str
    confidence: float

    @property
    def ground_contact_uv(self) -> tuple[float, float]:
        """Bottom-center pixel (best approximation of ground contact for vehicles & people)."""
        return ((self.x1 + self.x2) * 0.5, self.y2)


@dataclass
class TrackedObject:
    """Persistent multi-frame track with smoothed bounding box and hit counter."""

    track_id: int
    x1: float
    y1: float
    x2: float
    y2: float
    label: str
    confidence: float
    hits: int = 1
    missed: int = 0

    @property
    def ground_contact_uv(self) -> tuple[float, float]:
        return ((self.x1 + self.x2) * 0.5, self.y2)


def bbox_iou(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    """Computes Intersection-over-Union (IoU) between two (x1, y1, x2, y2) boxes."""
    ix1 = max(a[0], b[0])
    iy1 = max(a[1], b[1])
    ix2 = min(a[2], b[2])
    iy2 = min(a[3], b[3])
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    denom = area_a + area_b - inter
    return inter / denom if denom > 0.0 else 0.0


class IoUTracker:
    """Lightweight deterministic multi-object tracker using class-aware IoU association."""

    def __init__(
        self,
        iou_threshold: float = 0.25,
        max_missed: int = 8,
        min_hits: int = 1,
        ema_alpha: float = 0.65,
    ) -> None:
        self.iou_threshold = iou_threshold
        self.max_missed = max_missed
        self.min_hits = min_hits
        self.ema_alpha = ema_alpha
        self._next_id = 1
        self._tracks: dict[int, TrackedObject] = {}

    def update(self, detections: list[Detection]) -> list[TrackedObject]:
        """Associates detections to active tracks and returns confirmed visible tracks."""
        track_ids = list(self._tracks.keys())
        scored_pairs: list[tuple[float, int, int]] = []

        for t_id in track_ids:
            tr = self._tracks[t_id]
            t_box = (tr.x1, tr.y1, tr.x2, tr.y2)
            for d_idx, det in enumerate(detections):
                iou = bbox_iou(t_box, (det.x1, det.y1, det.x2, det.y2))
                if iou >= self.iou_threshold:
                    # Slight preference for matching same class label.
                    score = iou + (0.05 if tr.label == det.label else 0.0)
                    scored_pairs.append((score, t_id, d_idx))

        scored_pairs.sort(key=lambda item: item[0], reverse=True)
        matched_tracks: set[int] = set()
        matched_dets: set[int] = set()

        for _score, t_id, d_idx in scored_pairs:
            if t_id in matched_tracks or d_idx in matched_dets:
                continue
            matched_tracks.add(t_id)
            matched_dets.add(d_idx)
            tr = self._tracks[t_id]
            det = detections[d_idx]
            a = self.ema_alpha
            tr.x1 = a * det.x1 + (1.0 - a) * tr.x1
            tr.y1 = a * det.y1 + (1.0 - a) * tr.y1
            tr.x2 = a * det.x2 + (1.0 - a) * tr.x2
            tr.y2 = a * det.y2 + (1.0 - a) * tr.y2
            tr.confidence = max(det.confidence, 0.7 * det.confidence + 0.3 * tr.confidence)
            if det.confidence >= tr.confidence - 0.1:
                tr.label = det.label
            tr.hits += 1
            tr.missed = 0

        # Age unmatched tracks and prune expired ones.
        for t_id in list(self._tracks.keys()):
            if t_id not in matched_tracks:
                self._tracks[t_id].missed += 1
                if self._tracks[t_id].missed > self.max_missed:
                    del self._tracks[t_id]

        # Spawn new tracks for unmatched detections.
        for d_idx, det in enumerate(detections):
            if d_idx in matched_dets:
                continue
            tid = self._next_id
            self._next_id += 1
            self._tracks[tid] = TrackedObject(
                track_id=tid,
                x1=det.x1,
                y1=det.y1,
                x2=det.x2,
                y2=det.y2,
                label=det.label,
                confidence=det.confidence,
                hits=1,
                missed=0,
            )

        return [
            tr
            for tr in self._tracks.values()
            if tr.missed == 0 and tr.hits >= self.min_hits
        ]
