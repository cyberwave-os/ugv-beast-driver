import copy
from types import SimpleNamespace
import json
import math
from pathlib import Path

import pytest
import yaml

from mqtt_bridge.mapping import Mapping
from mqtt_bridge.plugins.ugv_beast_command_handler import CommandRegistry
from mqtt_bridge.tests.conftest import FakeNode
from mqtt_bridge.projections import joint_sample
from sensor_msgs.msg import JointState

PAN = "pt_base_link_to_pt_link1"
TILT = "pt_link1_to_pt_link2"


IDENTITY = {"w": 1., "x": 0., "y": 0., "z": 0.}
CANONICAL = {"joints": [
    {"name": PAN, "type": "revolute", "parent_link": "base_link", "child_link": "pt_link1",
     "axis": {"x": 0., "y": 0., "z": 1.}, "pose": {"orientation": IDENTITY}},
    {"name": TILT, "type": "revolute", "parent_link": "pt_link1", "child_link": "pt_link2",
     "axis": {"x": 0., "y": 1., "z": 0.}, "pose": {"orientation": IDENTITY}},
]}
NATIVE = copy.deepcopy(CANONICAL)
NATIVE["joints"][0]["axis"]["z"] = -1.
NATIVE["joints"][1]["axis"] = {"x": 0., "y": 0., "z": 1.}
NATIVE["joints"][1]["pose"]["orientation"] = {"w": math.sqrt(.5), "x": math.sqrt(.5), "y": 0., "z": 0.}


def mapping(schema):
    path = Path(__file__).resolve().parents[2] / "config/mappings/robot_ugv_beast_v1.yaml"
    result = Mapping(str(path))
    result.configure_ugv_camera_schema(schema)
    result.twin_uuid = "00000000-0000-4000-8000-000000000001"
    return result


@pytest.mark.parametrize("command,joint,expected_direction", [
    ("camera_up", TILT, 1),
    ("camera_down", TILT, -1),
    ("camera_left", PAN, 1),
    ("camera_right", PAN, -1),
])
@pytest.mark.parametrize("schema,axis_sign", [(CANONICAL, -1), (NATIVE, 1)])
def test_hardware_and_asset_camera_directions_agree(command, joint, expected_direction, schema, axis_sign):
    node = FakeNode()
    node._mapping = mapping(schema)
    registry = CommandRegistry(node)
    node._command_registry = registry
    assert registry.handle_command("actuation", {"command": command, "source_type": "tele"})
    servo = registry._handlers["camera_servo"]
    timer = servo._interpolation_timer
    for _ in range(servo._interpolation_steps):
        timer.run_once()
    hardware = servo._publishers["joint_states"].messages[-1]
    hardware_angle = dict(zip(hardware.name, hardware.position))[joint]
    hardware_direction = math.sin(hardware_angle) * (1 if joint == TILT else -1)
    assert hardware_direction * expected_direction > 0, "Hardware command direction changed"
    reports = [json.loads(payload) for topic, payload in node._mqtt_adapter.published
               if topic.endswith("/update")]
    angle = reports[-1]["positions"][joint]
    asset_direction = math.sin(angle) * (1 if joint == TILT else -1) * axis_sign
    assert asset_direction * expected_direction > 0, (
        f"{command}: hardware moves correctly but published {joint}={angle} rad "
        "moves the canonical asset in the opposite direction"
    )


@pytest.mark.parametrize("schema,sign", [(CANONICAL, -1), (NATIVE, 1), (None, 1), ({}, 1)])
def test_reverse_mapping_and_reload_preserve_bound_coordinates(schema, sign):
    bound = mapping(schema)
    for _ in range(2):
        for joint in (PAN, TILT):
            assert bound.transforms[joint](.3) == pytest.approx(sign * .3)
        command = bound.remap_mqtt_to_ros({"positions": {PAN: sign * .3, TILT: sign * .2}})
        actual = dict(zip(command.name, command.position))
        assert actual[PAN] == pytest.approx(.3)
        assert actual[TILT] == pytest.approx(.2)
        bound.reload()


@pytest.mark.parametrize("mutate", [
    lambda s: s["joints"][1].pop("pose"),
    lambda s: s["joints"][1].update(type="fixed"),
    lambda s: s["joints"][1].update(axis={"x": 1., "y": 0., "z": 0.}),
    lambda s: s["joints"][0].update(parent_link="unknown_rotated_mount"),
    lambda s: s["joints"][0]["pose"].update(orientation={"w": float("nan"), "x": 0., "y": 0., "z": 0.}),
])
def test_incomplete_or_unrecognized_evidence_never_inverts(mutate):
    schema = copy.deepcopy(CANONICAL)
    mutate(schema)
    bound = mapping(schema)
    assert bound.transforms[PAN](.3) == .3
    assert bound.transforms[TILT](.3) == .3


@pytest.mark.parametrize("schema,sign", [(CANONICAL, -1), (NATIVE, 1)])
def test_repeated_zero_feedback_uses_bound_servo_coordinates(schema, sign):
    bound = mapping(schema)
    servo = SimpleNamespace(_PAN_JOINT=PAN, _TILT_JOINT=TILT, _pan_position=.4, _tilt_position=.3)
    msg = JointState()
    msg.name, msg.position = [PAN, TILT], [0., 0.]
    for _ in range(3):
        positions, _, _ = joint_sample(msg, bound, servo)
        assert positions == pytest.approx({PAN: sign * .4, TILT: sign * .3})


def test_explicit_yaml_calibration_takes_precedence(tmp_path):
    original = mapping(None)
    raw = copy.deepcopy(original.raw)
    for joint in raw["joints"]:
        if joint["ros_name"] in (PAN, TILT):
            joint["transform"] = {"scale": 2., "offset": .1, "invert": False}
    path = tmp_path / "calibrated.yaml"
    path.write_text(yaml.safe_dump(raw))
    calibrated = Mapping(str(path))
    calibrated.configure_ugv_camera_schema(CANONICAL)
    for joint in (PAN, TILT):
        assert calibrated.transforms[joint](.3) == pytest.approx(.7)
        assert calibrated.reverse_transforms[joint](.7) == pytest.approx(.3)


def test_sdk_position_offset_does_not_change_velocity_or_effort():
    bound = mapping(None)
    bound.transforms[PAN] = lambda value: value + 10.
    msg = JointState()
    msg.name, msg.position, msg.velocity, msg.effort = [PAN], [.2], [.4], [.8]
    positions, velocities, efforts = joint_sample(msg, bound)
    assert (positions[PAN], velocities[PAN], efforts[PAN]) == (10.2, .4, .8)


@pytest.mark.parametrize("schema,sign", [(CANONICAL, -1), (NATIVE, 1)])
def test_velocity_and_effort_follow_the_position_direction(schema, sign):
    msg = JointState()
    msg.name, msg.position, msg.velocity, msg.effort = [PAN], [.2], [.4], [.8]
    positions, velocities, efforts = joint_sample(msg, mapping(schema))
    assert (positions[PAN], velocities[PAN], efforts[PAN]) == pytest.approx((sign*.2, sign*.4, sign*.8))


def test_yaml_offset_moves_position_but_not_velocity_or_effort(tmp_path):
    original = mapping(None)
    raw = copy.deepcopy(original.raw)
    for joint in raw["joints"]:
        if joint["ros_name"] == PAN:
            joint["transform"] = {"scale": 2., "offset": .1, "invert": True}
    path = tmp_path / "calibrated.yaml"
    path.write_text(yaml.safe_dump(raw))
    calibrated = Mapping(str(path))
    assert calibrated.transforms[PAN](.3) == pytest.approx(-.5)
    assert calibrated.rate_transforms[PAN](.3) == pytest.approx(-.6)


def test_unsupported_schema_warns_once_and_keeps_yaml(caplog):
    schema = copy.deepcopy(CANONICAL)
    schema['joints'][0]['axis'] = {'x': 1., 'y': 0., 'z': 0.}
    bound = mapping(schema)
    bound.reload()
    assert len(caplog.records) == 1
    assert 'unsupported camera axes' in caplog.text
    assert 'keeping YAML transforms' in caplog.text
    assert bound.transforms[PAN](.3) == pytest.approx(.3)
    bound.configure_ugv_camera_schema(CANONICAL)
    assert bound.transforms[PAN](.3) == pytest.approx(-.3)
    bound.configure_ugv_camera_schema(schema)
    assert len(caplog.records) == 2


@pytest.mark.parametrize('schema,reason', [(None, 'missing bound joint schema'),
                                          ({}, 'missing joint list'),
                                          ({'joints': []}, 'must be revolute')])
def test_missing_schema_is_diagnosable(caplog, schema, reason):
    bound = mapping(schema)
    assert reason in caplog.text
    assert bound.transforms[PAN](.3) == pytest.approx(.3)
