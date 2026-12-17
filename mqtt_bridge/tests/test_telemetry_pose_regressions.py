import json
import math
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from mqtt_bridge.cyberwave_mqtt_adapter import CyberwaveAdapter
from mqtt_bridge.plugins.ugv_beast_command_handler import CameraServoHandler
from mqtt_bridge.projections import PosePublisher, joint_sample
from mqtt_bridge.tests.conftest import FakeNode
from sensor_msgs.msg import JointState


def test_camera_final_ros_command_matches_reported_target():
    node = FakeNode()
    handler = CameraServoHandler(node)
    assert handler.handle({"pan": 1.0, "tilt": .5})
    timer = node.timers[-1]
    for _ in range(4):
        timer.run_once()
    command = handler._publishers["joint_states"].messages[-1]
    assert command.position == pytest.approx([1., .5])
    assert command.header.frame_id == "tele"
    report = json.loads(node._mqtt_adapter.published[-1][1])
    assert report["positions"][handler._PAN_JOINT] == command.position[0]
    assert report["positions"][handler._TILT_JOINT] == command.position[1]
    assert timer.cancelled


def test_adapter_delegates_pose_to_public_sdk():
    mqtt = Mock(topic_prefix="test/")
    adapter = CyberwaveAdapter(client=SimpleNamespace(mqtt=mqtt), auto_connect=False)
    position, rotation = {"x": 0., "y": 1., "z": 0.}, {"w": 1., "x": 0., "y": 0., "z": 0.}
    adapter.publish_position("twin", position, rotation)
    mqtt.update_twin_position.assert_called_once_with("twin", position)
    mqtt.update_twin_rotation.assert_called_once_with("twin", rotation)


def test_odometry_preserves_turn_only_and_forward_after_turn():
    mqtt = Mock(topic_prefix="test/")
    publisher = PosePublisher(mqtt, "twin", rate_hz=0)
    rotation = {"w": math.sqrt(.5), "x": 0., "y": 0., "z": math.sqrt(.5)}
    for y in (0., 1.):
        pose = SimpleNamespace(position=SimpleNamespace(x=0., y=y, z=0.), orientation=SimpleNamespace(**rotation))
        publisher.publish(pose, authority="odometry", frame_id="odom", stamp=0)
        _, payload = mqtt.publish.call_args.args
        assert payload["position"] == {"x": 0., "y": y, "z": 0.}
        assert payload["rotation"] == pytest.approx(rotation)
        assert payload["frame_id"] == "odom"
        assert payload["ros_timestamp"] == 0
        mqtt.update_twin_position.assert_called_with("twin", payload["position"])


def test_default_joint_feedback_cannot_reset_commanded_camera_state():
    node = FakeNode()
    handler = CameraServoHandler(node)
    assert handler.handle({"pan": 1., "tilt": .5})
    for _ in range(4):
        node.timers[-1].run_once()
    names = [handler._PAN_JOINT, handler._TILT_JOINT]
    mapping = SimpleNamespace(name_to_mqtt=dict(zip(names, names)), transforms={}, rate_transforms={})
    msg = JointState()
    msg.name, msg.position = names, [0., 0.]
    for _ in range(5):
        positions, _, _ = joint_sample(msg, mapping, handler)
        assert positions == dict(zip(names, [1., .5]))
