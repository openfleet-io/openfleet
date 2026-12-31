"""
OpenFleet Python Plugin SDK (v0.1)

Lets AI researchers, robotics engineers, and contributors write custom
onboard detectors, target trackers, and mission behaviors in Python
against the OpenFleet C2 & Zenoh API without touching Rust.
"""

from __future__ import annotations

import json
import urllib.parse
import urllib.request
from dataclasses import dataclass
from typing import Any


@dataclass
class DroneState:
    id: str
    mode: int
    lat: float
    lon: float
    alt_m: float
    battery_pct: float
    time_to_rtb_s: float
    bearer: int


class OpenFleetClient:
    """Zero-dependency HTTP client for scripting missions and perception plugins."""

    def __init__(self, base_url: str = "http://127.0.0.1:8080") -> None:
        self.base_url = base_url.rstrip("/")

    def get_state(self) -> dict[str, Any]:
        with urllib.request.urlopen(f"{self.base_url}/api/state", timeout=5) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def list_drones(self) -> list[DroneState]:
        snap = self.get_state()
        out: list[DroneState] = []
        for e in snap.get("entities", []):
            if e.get("capability") and not e.get("track"):
                pose = (e.get("pose") or {}).get("global") or {}
                power = e.get("power") or {}
                status = e.get("flight_status") or {}
                comms = e.get("comms") or {}
                out.append(
                    DroneState(
                        id=e["id"],
                        mode=int(status.get("mode", 0)),
                        lat=float(pose.get("lat_deg", 0.0)),
                        lon=float(pose.get("lon_deg", 0.0)),
                        alt_m=float(pose.get("alt_rel_m", 0.0)),
                        battery_pct=float(power.get("battery_pct", 0.0)),
                        time_to_rtb_s=float(power.get("time_to_rtb_s", 0.0)),
                        bearer=int(comms.get("bearer", 0)),
                    )
                )
        return out

    def launch_area_search(
        self, polygon: list[tuple[float, float]], lane_spacing_m: float = 45.0
    ) -> dict[str, Any]:
        return self._post(
            "/api/missions/search",
            {"polygon": [[lon, lat] for lon, lat in polygon], "lane_spacing_m": lane_spacing_m},
        )

    def deploy_airborne_relay(self) -> dict[str, Any]:
        return self._post("/api/fleet/deploy-relay", {})

    def set_cellular_enabled(self, enabled: bool) -> dict[str, Any]:
        return self._post("/api/chaos/cellular", {"enabled": enabled})

    def send_command(self, drone_id: str, action: str) -> dict[str, Any]:
        return self._post(f"/api/drones/{drone_id}/command", {"action": action})

    def assign_tracker(self, track_id: str) -> dict[str, Any]:
        return self._post(f"/api/tracks/{track_id}/assign", {})

    def request_lease_handoff(self, target_base_id: str) -> dict[str, Any]:
        return self._post("/api/bases/handoff", {"target_base_id": target_base_id})

    def export_atak_cot(self) -> str:
        with urllib.request.urlopen(f"{self.base_url}/api/interop/cot", timeout=5) as resp:
            return resp.read().decode("utf-8")

    def query_entities(self, component: str = "all") -> list[dict[str, Any]]:
        encoded = urllib.parse.quote(component, safe="")
        with urllib.request.urlopen(
            f"{self.base_url}/api/entities?component={encoded}", timeout=5
        ) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def delete_entity(self, entity_id: str) -> dict[str, Any]:
        encoded = urllib.parse.quote(entity_id, safe="")
        req = urllib.request.Request(
            f"{self.base_url}/api/entities/{encoded}",
            method="DELETE",
        )
        with urllib.request.urlopen(req, timeout=5) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def publish_no_fly_zone(
        self,
        label: str,
        polygon: list[tuple[float, float]],
        min_alt_m: float = 0.0,
        max_alt_m: float = 120.0,
        source_sensor: str = "python-airspace-feed",
    ) -> dict[str, Any]:
        return self._post(
            "/api/entities/publish",
            {
                "source_sensor": source_sensor,
                "geo_shape": {
                    "kind": "KEEP_OUT",
                    "label": label,
                    "polygon": [[lon, lat] for lon, lat in polygon],
                    "min_alt_m": min_alt_m,
                    "max_alt_m": max_alt_m,
                },
            },
        )

    def publish_air_traffic(
        self,
        icao_hex: str,
        callsign: str,
        lon_deg: float,
        lat_deg: float,
        alt_rel_m: float = 95.0,
        heading_deg: float = 240.0,
    ) -> dict[str, Any]:
        return self._post(
            "/api/entities/publish",
            {
                "id": f"adsb-{icao_hex.lower()}",
                "source_sensor": "adsb-in-receiver",
                "air_traffic": {
                    "icao_hex": icao_hex,
                    "callsign": callsign,
                    "lon_deg": lon_deg,
                    "lat_deg": lat_deg,
                    "alt_rel_m": alt_rel_m,
                    "heading_deg": heading_deg,
                },
            },
        )

    def publish_external_track(
        self,
        classification: str,
        confidence: float,
        lon_deg: float,
        lat_deg: float,
        source_sensor: str = "ground-thermal-tower",
        entity_id: str | None = None,
        position_std_m: float | None = None,
        heading_deg: float | None = None,
        thumbnail_jpeg_b64: str | None = None,
    ) -> dict[str, Any]:
        track_body: dict[str, Any] = {
            "classification": classification,
            "confidence": confidence,
            "lon_deg": lon_deg,
            "lat_deg": lat_deg,
        }
        if position_std_m is not None:
            track_body["position_std_m"] = position_std_m
        if heading_deg is not None:
            track_body["heading_deg"] = heading_deg
        if thumbnail_jpeg_b64 is not None:
            track_body["thumbnail_jpeg_b64"] = thumbnail_jpeg_b64
        payload: dict[str, Any] = {
            "source_sensor": source_sensor,
            "track": track_body,
        }
        if entity_id is not None:
            payload["id"] = entity_id
        return self._post("/api/entities/publish", payload)

    def dispatch_task(self, kind: str, **kwargs: Any) -> dict[str, Any]:
        body: dict[str, Any] = {"kind": kind}
        body.update(kwargs)
        return self._post("/api/tasks", body)

    def _post(self, path: str, body: dict[str, Any]) -> dict[str, Any]:
        data = json.dumps(body).encode("utf-8")
        req = urllib.request.Request(
            f"{self.base_url}{path}",
            data=data,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=5) as resp:
            return json.loads(resp.read().decode("utf-8"))
