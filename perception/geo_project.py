"""Pinhole camera + gimbal ray-casting from pixel coordinates to WGS84 ground coordinates."""

from __future__ import annotations

import math
from dataclasses import dataclass

METERS_PER_DEG_LAT = 111_320.0


@dataclass(frozen=True)
class CameraModel:
    """Intrinsic camera parameters and gimbal mount angle."""

    width_px: int
    height_px: int
    hfov_deg: float = 72.0
    vfov_deg: float = 45.0
    # Gimbal pitch in degrees: -90.0 = straight down (nadir), -45.0 = 45 deg forward-down, 0.0 = horizon.
    pitch_deg: float = -55.0


@dataclass(frozen=True)
class DronePose:
    """Host aircraft WGS84 pose used for ground-plane ray intersection."""

    lat_deg: float
    lon_deg: float
    alt_rel_m: float
    heading_deg: float = 0.0


@dataclass(frozen=True)
class GroundProjection:
    """Geolocated ground target with estimated 1-sigma horizontal error."""

    lat_deg: float
    lon_deg: float
    east_offset_m: float
    north_offset_m: float
    slant_range_m: float
    position_std_m: float


def pixel_to_wgs84(
    u_px: float,
    v_px: float,
    pose: DronePose,
    camera: CameraModel,
    max_slant_range_m: float = 600.0,
) -> GroundProjection | None:
    """Ray-casts an image pixel (u, v) onto the flat ground plane below the drone.

    Image convention:
      - u_px in [0, width_px]: 0 = left edge, width_px = right edge.
      - v_px in [0, height_px]: 0 = top edge, height_px = bottom edge.
    Camera convention:
      - pitch_deg = -90 deg points straight down (nadir, top of image = forward along heading).
      - pitch_deg = -45 deg points 45 deg below the horizontal along heading.

    Returns None if the ray points at or above the horizon, altitude <= 0.5m, or exceeds max_slant_range_m.
    """
    if pose.alt_rel_m <= 0.5 or camera.width_px <= 0 or camera.height_px <= 0:
        return None

    # Normalized image offsets in [-1, 1]: +x_n is right, +y_n is UP in the image.
    x_n = ((u_px / camera.width_px) - 0.5) * 2.0
    y_n = (0.5 - (v_px / camera.height_px)) * 2.0

    tan_half_h = math.tan(math.radians(camera.hfov_deg * 0.5))
    tan_half_v = math.tan(math.radians(camera.vfov_deg * 0.5))

    # Ray in camera optical frame: +forward (optical axis), +right, +up_cam.
    cam_f = 1.0
    cam_r = x_n * tan_half_h
    cam_u = y_n * tan_half_v

    # Rotate camera optical axis by gimbal pitch_deg around the right axis.
    # For pitch = 0: body_fwd = cam_f, body_up = cam_u.
    # For pitch = -90 (nadir): body_fwd = cam_u (top of image points forward), body_up = -cam_f (optical axis down).
    pitch_rad = math.radians(camera.pitch_deg)
    cos_p = math.cos(pitch_rad)
    sin_p = math.sin(pitch_rad)

    body_fwd = cam_f * cos_p - cam_u * sin_p
    body_right = cam_r
    body_up = cam_f * sin_p + cam_u * cos_p

    # Must intersect ground below aircraft (body_up < 0).
    if body_up >= -1e-3:
        return None

    scale = -pose.alt_rel_m / body_up
    horiz_fwd = body_fwd * scale
    horiz_right = body_right * scale
    slant_range = math.sqrt(horiz_fwd * horiz_fwd + horiz_right * horiz_right + pose.alt_rel_m**2)
    if slant_range > max_slant_range_m:
        return None

    # Rotate body (forward, right) by aircraft compass heading_deg (0 = North, 90 = East) into ENU.
    hdg_rad = math.radians(pose.heading_deg)
    sin_h = math.sin(hdg_rad)
    cos_h = math.cos(hdg_rad)

    east_m = horiz_fwd * sin_h + horiz_right * cos_h
    north_m = horiz_fwd * cos_h - horiz_right * sin_h

    lat_deg = pose.lat_deg + (north_m / METERS_PER_DEG_LAT)
    meters_per_deg_lon = METERS_PER_DEG_LAT * max(0.01, math.cos(math.radians(pose.lat_deg)))
    lon_deg = pose.lon_deg + (east_m / meters_per_deg_lon)

    # Uncertainty grows with slant range and oblique grazing angle (approx 1.2 deg attitude error).
    attitude_err_m = slant_range * math.tan(math.radians(1.2))
    position_std_m = max(0.8, min(25.0, math.hypot(0.8, attitude_err_m)))

    return GroundProjection(
        lat_deg=lat_deg,
        lon_deg=lon_deg,
        east_offset_m=east_m,
        north_offset_m=north_m,
        slant_range_m=slant_range,
        position_std_m=position_std_m,
    )
