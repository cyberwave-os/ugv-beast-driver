from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from mqtt_bridge.tests.node_methods import method


@pytest.mark.parametrize("sensor_id", ["front_camera", None])
def test_camera_uses_sdk_capture_clock_identity_and_disables_second_health(sensor_id):
    factory = Mock(return_value=SimpleNamespace(initialize_track=Mock()))
    mqtt = Mock()
    clock = object()
    node = SimpleNamespace(_ros_streamer=None, _cw=SimpleNamespace(mqtt=mqtt), twin_uuid="twin",
        _twin_config=SimpleNamespace(camera=SimpleNamespace(sensor_id=sensor_id)), _time_reference=clock,
        get_parameter=lambda key: SimpleNamespace(value=False if key == "webrtc.force_turn" else 15),
        get_logger=lambda: Mock())
    assert method("_ensure_ros_streamer", ROSCameraStreamer=factory)(node)
    assert factory.call_args.kwargs["client"] is mqtt
    assert factory.call_args.kwargs["time_reference"] is None
    assert factory.call_args.kwargs["camera_name"] is sensor_id
    assert factory.call_args.kwargs["enable_health_check"] is False
    node._ros_streamer.initialize_track.assert_called_once()
    assert method("_ensure_ros_streamer", ROSCameraStreamer=factory)(node)
    factory.assert_called_once()
