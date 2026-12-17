import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest

from colab_sdk_flow import run_colab_flow


def test_motion_failure_stops_and_disconnects(monkeypatch):
    mqtt = SimpleNamespace(connect=Mock(), disconnect=Mock())
    stop = Mock()
    robot = SimpleNamespace(
        uuid="fixture", policy=SimpleNamespace(ensure_attached=Mock()),
        has_sensor=lambda kind: True,
        capabilities={"sensors": [{"id": "front_camera", "type": "rgb"}]},
        move_forward=Mock(side_effect=RuntimeError("motion failure")),
        locomotion=SimpleNamespace(stop=stop),
    )
    sdk = ModuleType("cyberwave")
    sdk.Cyberwave = lambda **kwargs: SimpleNamespace(mqtt=mqtt)
    classes = ModuleType("cyberwave.twin.classes")
    classes.LocomoteTwin = lambda client, data: robot
    monkeypatch.setitem(sys.modules, "cyberwave", sdk)
    monkeypatch.setitem(sys.modules, "cyberwave.twin.classes", classes)
    monkeypatch.setenv("CYBERWAVE_MQTT_HOST", "broker")
    monkeypatch.delenv("UGV_E2E_TOKEN_FILE", raising=False)
    monkeypatch.setattr("colab_sdk_flow.version", lambda package: "0.7.4")
    with pytest.raises(RuntimeError, match="motion failure"):
        run_colab_flow({}, "", [], [], lambda seconds: None, Mock(), Mock())
    stop.assert_called_once()
    mqtt.disconnect.assert_called_once()


def test_mqtt_stop_waits_for_ros_stop_feedback(monkeypatch):
    messages, velocity = [], []
    topic = 'cyberwave/twin/fixture/command'
    robot = SimpleNamespace(
        uuid='fixture', policy=SimpleNamespace(ensure_attached=Mock()),
        has_sensor=lambda kind: True,
        capabilities={'sensors': [{'id': 'front_camera', 'type': 'rgb'}]},
        locomotion=SimpleNamespace(stop=Mock()), publish_command=Mock(),
    )
    def command(name, axis, sign):
        def send(speed, **kwargs):
            vector = [0., 0.]
            vector[axis] = sign * speed
            velocity.extend([tuple(vector)] * 4)
            messages.extend([(topic, {'command': name, 'source_type': 'tele'})] * 4)
            messages.append((topic, {'command': 'stop', 'source_type': 'tele'}))
        return send
    for name, axis, sign in [('move_forward', 0, 1), ('turn_left', 1, 1),
                             ('move_backward', 0, -1), ('turn_right', 1, -1)]:
        setattr(robot, name, command(name, axis, sign))
    sdk = ModuleType('cyberwave')
    sdk.Cyberwave = lambda **kwargs: SimpleNamespace(mqtt=Mock())
    classes = ModuleType('cyberwave.twin.classes')
    classes.LocomoteTwin = lambda client, data: robot
    monkeypatch.setitem(sys.modules, 'cyberwave', sdk)
    monkeypatch.setitem(sys.modules, 'cyberwave.twin.classes', classes)
    monkeypatch.setenv('CYBERWAVE_MQTT_HOST', 'broker')
    monkeypatch.delenv('UGV_E2E_TOKEN_FILE', raising=False)
    monkeypatch.setattr('colab_sdk_flow.version', lambda package: '0.7.4')
    def wait(predicate, timeout):
        assert not predicate(), 'MQTT stop receipt does not establish ROS completion'
        velocity.append((0., 0.))
        assert predicate()
    def check(name, passed, *detail):
        assert passed, (name, detail)
    run_colab_flow({}, '', messages, velocity, lambda _: None, wait, check)
