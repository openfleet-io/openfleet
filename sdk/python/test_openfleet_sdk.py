"""Unit tests for the zero-dependency OpenFleet Python SDK."""

import json
import threading
import unittest
from http.server import BaseHTTPRequestHandler, HTTPServer
from typing import Any, ClassVar

from openfleet_sdk import OpenFleetClient


class _MockGatewayHandler(BaseHTTPRequestHandler):
    requests_log: ClassVar[list[tuple[str, str, Any]]] = []

    def do_GET(self):
        self.__class__.requests_log.append(("GET", self.path, None))
        if self.path == "/api/state":
            payload = {
                "entities": [
                    {
                        "id": "drone-1",
                        "capability": {"kind": 1},
                        "pose": {"global": {"lat_deg": 37.428, "lon_deg": -122.17, "alt_rel_m": 40.0}},
                        "power": {"battery_pct": 91.0, "time_to_rtb_s": 1200.0},
                        "flight_status": {"mode": 5},
                        "comms": {"bearer": 1},
                    }
                ]
            }
            self._send_json(payload)
        elif self.path.startswith("/api/entities?component="):
            self._send_json([{"id": "nfz-1", "geo_shape": {"kind": 2, "label": "Helipad"}}])
        elif self.path == "/api/interop/cot":
            body = b"<events><event uid='drone-1'/></events>"
            self.send_response(200)
            self.send_header("Content-Type", "application/xml")
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        length = int(self.headers.get("Content-Length", "0"))
        body = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}
        self.__class__.requests_log.append(("POST", self.path, body))
        self._send_json({"id": "ext-123456", "status": "published"})

    def do_DELETE(self):
        self.__class__.requests_log.append(("DELETE", self.path, None))
        self._send_json({"deleted": self.path.rsplit("/", 1)[-1]})

    def _send_json(self, obj):
        raw = json.dumps(obj).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(raw)

    def log_message(self, format, *args):
        return


class OpenFleetSdkTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = HTTPServer(("127.0.0.1", 0), _MockGatewayHandler)
        cls.port = cls.server.server_address[1]
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()

    def setUp(self):
        _MockGatewayHandler.requests_log.clear()
        self.client = OpenFleetClient(f"http://127.0.0.1:{self.port}")

    def test_list_drones_and_export_cot(self):
        drones = self.client.list_drones()
        self.assertEqual(len(drones), 1)
        self.assertEqual(drones[0].id, "drone-1")
        self.assertAlmostEqual(drones[0].battery_pct, 91.0)
        cot = self.client.export_atak_cot()
        self.assertIn("<event", cot)

    def test_publish_query_delete_and_dispatch_task(self):
        res = self.client.publish_no_fly_zone(
            label="Test NFZ",
            polygon=[(-122.17, 37.42), (-122.16, 37.42), (-122.16, 37.43)],
        )
        self.assertEqual(res["status"], "published")

        self.client.publish_air_traffic("A4C91F", "MEDEVAC-1", -122.168, 37.429, 95.0)
        self.client.publish_external_track("Thermal Contact", 0.88, -122.169, 37.428)
        self.client.dispatch_task("COMMS_RELAY")

        shapes = self.client.query_entities("geoshape")
        self.assertEqual(len(shapes), 1)

        deleted = self.client.delete_entity("nfz-1")
        self.assertEqual(deleted["deleted"], "nfz-1")

        methods_paths = [(m, p) for m, p, _ in _MockGatewayHandler.requests_log]
        self.assertIn(("POST", "/api/entities/publish"), methods_paths)
        self.assertIn(("POST", "/api/tasks"), methods_paths)
        self.assertIn(("DELETE", "/api/entities/nfz-1"), methods_paths)


if __name__ == "__main__":
    unittest.main()
