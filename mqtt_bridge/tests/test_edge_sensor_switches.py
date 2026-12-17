from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from mqtt_bridge.edge_driver_env import edge_sensor_enabled
from node_methods import method


@pytest.mark.parametrize("kind", ["lidar", "depth"])
def test_optional_sensors_are_off_on_the_physical_rover_by_default(kind):
    assert edge_sensor_enabled({}, kind, environ={}) is False
    assert edge_sensor_enabled(None, kind, environ={}) is False


@pytest.mark.parametrize("value", [True, "true", "1", "on"])
def test_twin_metadata_turns_a_sensor_on(value):
    assert edge_sensor_enabled({"enable_lidar": value}, "lidar", environ={}) is True


def test_driver_param_outranks_twin_metadata():
    metadata = {"enable_lidar": True}
    assert edge_sensor_enabled(metadata, "lidar", environ={"CYBERWAVE_METADATA_ENABLE_LIDAR": "false"}) is False
    assert edge_sensor_enabled({}, "lidar", environ={"CYBERWAVE_METADATA_ENABLE_LIDAR": "true"}) is True


def test_metadata_off_overrides_an_on_default_and_garbage_keeps_the_default():
    assert edge_sensor_enabled({"enable_lidar": False}, "lidar", default=True, environ={}) is False
    assert edge_sensor_enabled({"enable_lidar": "maybe"}, "lidar", environ={}) is False
    assert edge_sensor_enabled({}, "lidar", default=True, environ={}) is True


def test_switches_are_independent():
    metadata = {"enable_lidar": True}
    assert edge_sensor_enabled(metadata, "lidar", environ={}) is True
    assert edge_sensor_enabled(metadata, "depth", environ={}) is False


@pytest.mark.parametrize("enabled", [False, True])
def test_lidar_publisher_follows_the_resolved_switch(enabled, monkeypatch):
    from cyberwave import data
    monkeypatch.setattr(data, "is_mqtt_publish_enabled", lambda: True)
    monkeypatch.setattr(data, "is_zenoh_publish_enabled", lambda: False)
    params = {"sensors.zenoh.enabled": False, "sensors.imu.enabled": False,
              "sensors.lidar.rate_hz": 2.0, "sensors.lidar.max_points": 720}
    node = NS(_lidar_enabled=enabled, _interface=Mock(), get_parameter=lambda name: NS(value=params[name]))
    method("_enable_sensor_publishers", finite=lambda v: v == v and abs(v) != float("inf"),
           TopicSpec=Mock(), CallbackGroup=Mock(), DriverOperationMode=[])(node)
    assert node._interface.add_publisher.called is enabled
