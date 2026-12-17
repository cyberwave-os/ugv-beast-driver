"""HTTP fixture for SDK contract tests."""
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time
from urllib.parse import urlsplit

TWIN = "27dca72f-0000-4000-8000-000000000001"
ENVIRONMENT = "27dca72f-0000-4000-8000-000000000002"


def twin_fixture():
    data = dict(uuid=TWIN, name="Isolated UGV", description="Test fixture", asset_uuid="test-asset",
        environment_uuid=ENVIRONMENT, created_at="2026-01-01T00:00:00Z", updated_at="2026-01-01T00:00:00Z",
        glb_file=None, splat_file=None, urdf_file=None, visual_asset_status={}, metadata={},
        capabilities={"sensors": [
            {"id": "front_camera", "name": "calibrated_front", "type": "rgb", "parent_link": "camera_link"},
            {"id": "imu", "name": "imu", "type": "imu"},
            {"id": "lidar", "name": "lidar", "type": "lidar"}]}, fixed_base=False)
    for prefix in ("position", "attach_offset"):
        data.update({f"{prefix}_{axis}": 0. for axis in "xyz"})
    for prefix in ("rotation", "attach_offset_rotation"):
        data.update({f"{prefix}_{axis}": float(axis == "w") for axis in "wxyz"})
    data.update({f"scale_{axis}": 1. for axis in "xyz"})
    return data


class PlatformFixture:
    def __init__(self):
        self.twin = twin_fixture()
        self.requests = []
        self.camera_reports = []
        self.status = 200
        self.delay_s = 0
        outer = self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass
            def respond(self, status, payload):
                encoded = json.dumps(payload).encode()
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(encoded)))
                self.end_headers()
                try:
                    self.wfile.write(encoded)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            def do_GET(self):
                outer.requests.append(("GET", self.path, {}, dict(self.headers)))
                time.sleep(outer.delay_s)
                self.respond(outer.status, outer.twin if outer.status == 200 else {"detail": "workspace_required"})
            def do_POST(self):
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0"))) or b"{}")
                outer.requests.append(("POST", self.path, body, dict(self.headers)))
                path = urlsplit(self.path).path
                if outer.status != 200:
                    self.respond(outer.status, {"detail": "revision conflict"})
                elif path.endswith("/camera-info"):
                    outer.camera_reports.append(body)
                    self.respond(200, {"changed": len(outer.camera_reports) == 1, "sensor": "calibrated_front", "parameters": body})
                elif path.endswith("/driver-schema"):
                    self.respond(200, outer.twin)
                elif path.endswith("/alerts"):
                    self.respond(200, {"uuid": "test-alert", "status": "active"})
                else:
                    self.respond(200, {})
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
