import importlib.util
from pathlib import Path
import pytest
import time
from mqtt_bridge.rest import bound_rest_requests
from cyberwave import Cyberwave
from mqtt_bridge.edge_driver_env import build_twin_config
from mqtt_bridge.camera_info import CameraInfoReporter
from mqtt_bridge.interface import export_interface

spec = importlib.util.spec_from_file_location("ugv_platform_fixture", Path(__file__).parents[1] / "e2e/platform_fixture.py")
fixture_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fixture_module)


@pytest.fixture
def api():
    server = fixture_module.PlatformFixture()
    yield server
    server.close()


def client(api, workspace_id=None):
    return Cyberwave(api_key="isolated-api-test", base_url=api.url, workspace_id=workspace_id,
                     mqtt_host="127.0.0.1", mqtt_port=1883, mqtt_use_tls=False, source_type="edge")


@pytest.mark.parametrize("workspace", [None, "workspace-local"])
def test_shared_sdk_snapshot_uses_auth_and_workspace(api, tmp_path, workspace):
    cw = client(api, workspace)
    try:
        cfg = build_twin_config({"CYBERWAVE_API_KEY": "isolated-api-test", "CYBERWAVE_TWIN_UUID": fixture_module.TWIN},
                                config_dir=tmp_path, client=cw)
        assert cfg.twin_uuid == fixture_module.TWIN
        assert cfg.camera.sensor_id == "front_camera"
        assert cfg.camera.sensor.name == "calibrated_front"
        method, path, _, headers = api.requests[-1]
        assert method == "GET" and headers["Authorization"] == "Bearer isolated-api-test"
        assert ("workspace_uuid=workspace-local" in path) is bool(workspace)
        assert not cw.mqtt.connected
    finally:
        cw.disconnect()


@pytest.mark.parametrize("status", [400, 401, 403, 404, 503])
def test_snapshot_errors_are_diagnostic_and_do_not_create_twins(api, tmp_path, status, caplog):
    api.status = status
    cw = client(api)
    try:
        cfg = build_twin_config({"CYBERWAVE_API_KEY": "isolated-api-test", "CYBERWAVE_TWIN_UUID": fixture_module.TWIN},
                                config_dir=tmp_path, client=cw)
        assert not cfg.twin
        assert "REST fetch failed" in caplog.text
        assert all(request[0] == "GET" for request in api.requests)
        assert "isolated-api-test" not in caplog.text
    finally:
        cw.disconnect()


def test_camera_info_real_sdk_is_async_debounced_and_uses_sensor_name(api):
    cw = client(api, "workspace-local")
    reporter = CameraInfoReporter(cw, fixture_module.TWIN, "calibrated_front", debounce_s=0)
    payload = dict(width=640, height=480, fx=500., fy=500., cx=320., cy=240.)
    try:
        reporter.observe(payload)
        reporter._future.result(timeout=3)
        reporter.observe(payload)
        assert api.camera_reports == [payload]
        _, path, body, headers = api.requests[-1]
        assert "/sensors/calibrated_front/camera-info" in path
        assert "workspace_uuid=workspace-local" in path
        assert body == payload
    finally:
        reporter.close()
        cw.disconnect()


def test_manifest_write_passes_reviewed_revision_and_conflict_is_not_retried(api):
    cw = client(api)
    try:
        manifest = export_interface()
        api.status = 409
        with pytest.raises(Exception):
            cw.twins.set_driver_schema(fixture_module.TWIN, driver_config=manifest, expected_revision="reviewed-revision")
        writes = [r for r in api.requests if r[0] == "POST"]
        assert len(writes) == 1
        assert writes[0][1].split("?")[0].endswith("/driver-schema")
        assert writes[0][2] == dict(driver_config=manifest, merge=True, expected_revision="reviewed-revision")
    finally:
        cw.disconnect()


def test_slow_rest_snapshot_times_out_without_blocking_startup_forever(api, tmp_path):
    cw = client(api)
    bound_rest_requests(cw, connect_s=.1, read_s=.1)
    api.delay_s=.5
    start = time.monotonic()
    try:
        cfg = build_twin_config({"CYBERWAVE_API_KEY":"isolated-api-test","CYBERWAVE_TWIN_UUID":fixture_module.TWIN},
                                config_dir=tmp_path, client=cw)
        assert not cfg.twin
        assert time.monotonic() - start < 3
        assert all(r[0]=="GET" for r in api.requests)
    finally:
        cw.disconnect()
