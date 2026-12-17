import asyncio
import json
import math
from types import SimpleNamespace as NS
from unittest.mock import Mock
import pytest
from cyberwave.driver import (CallbackGroup, CommandArgs, CommandOutcome, DriverInterfaceRegistry,
    DriverOperationMode, TopicSpec)
from cyberwave.driver.interface.command_inbox import CommandInbox
from cyberwave.driver.interface.registry import resolve_topic_path
from cyberwave.mqtt.command_response import reply_inbox_topic
from mqtt_bridge.command_transport import RegistryMQTTBinding
from mqtt_bridge.interface import declare_interface, export_interface
from mqtt_bridge.projections import PosePublisher, joint_sample, joint_targets, imu_payload, scan_pointcloud
from mqtt_bridge.camera_info import calibration, CameraInfoReporter
from mqtt_bridge.health import camera_health
from mqtt_bridge.tests.node_methods import method, battery_node
from mqtt_bridge.tests.test_camera_direction_contract import mapping, NATIVE, PAN, TILT
from mqtt_bridge.tests.conftest import FakeNode
from mqtt_bridge.plugins.ugv_beast_command_handler import CameraServoHandler, LightsHandler, CommandRegistry


def test_manifest_keeps_commands_navigation_and_status_distinct():
    manifest = export_interface()
    twin = manifest["mqtt"]["twin"]
    assert set(twin) >= {"command", "navigate/command", "navigate/status", "battery/status"}
    assert twin["command"]["payload_schema_ref"] == "TwinCommandPayload"
    assert twin["navigate/command"]["payload_schema_ref"] == "TwinNavigationCommandSchema"
    supported = {item if isinstance(item, str) else item["name"] for item in manifest["mqtt"]["commands"]["supported"]}
    assert {"stop", "camera_servo", "locomotion_velocity", "lights", "take_photo"} <= supported
    assert not supported & {"gripper", "joint_trajectory", "sit_down", "stand_up", "oled_ctrl"}


def test_runtime_navigation_topic_has_concrete_twin_uuid():
    registry = DriverInterfaceRegistry()
    declare_interface(registry, Mock())
    entries = registry.non_command_listeners_for_mode(DriverOperationMode.NO_OP)
    topics = [resolve_topic_path(e.topic, "paired-twin", prefix="local/") for e in entries]
    assert "local/cyberwave/twin/paired-twin/navigate/command" in topics
    assert all("{" not in t for t in topics)


@pytest.mark.parametrize("name,expected", [("works", "accepted"), ("denied", "denied"), ("unknown", "rejected"), (None, "rejected")])
def test_correlated_dispatch_uses_one_sdk_reply_and_keeps_original_message(name, expected):
    async def run():
        mqtt = Mock(topic_prefix="local/")
        iface = DriverInterfaceRegistry()
        async def callback(envelope, ctx):
            assert ctx.message is message
            assert ctx.correlation_data == b"correlation"
            outcome = CommandOutcome.denied("not permitted") if name == "denied" else CommandOutcome.accept()
            ctx.reply(outcome)
            return outcome
        for command in ("works", "denied"):
            iface.add_listener(TopicSpec(namespace="twin", leaf="command", payload_schema_ref="TwinCommandPayload"),
                CallbackGroup(callback), command=CommandArgs(command), operation_modes=frozenset(DriverOperationMode))
        message = NS(properties=NS(ResponseTopic=reply_inbox_topic("twin", "test", topic_prefix="local/"), CorrelationData=b"correlation"))
        binding = RegistryMQTTBinding(mqtt, "twin", loop=asyncio.get_running_loop())
        binding.wire(iface, DriverOperationMode.NO_OP)
        handler = mqtt.subscribe.call_args.args[1]
        assert mqtt.subscribe.call_args.kwargs["qos"] == 1
        handler({"command": name, "source_type": "tele"}, message)
        await asyncio.sleep(.03)
        mqtt.publish.assert_called_once()
        payload = json.loads(mqtt.publish.call_args.args[1])
        assert payload["contract"] == "twin.command_response.v1"
        assert payload["status"] == expected
        assert mqtt.publish.call_args.kwargs["properties"].CorrelationData == b"correlation"
        binding.close()
        mqtt.unsubscribe.assert_called_once()
    asyncio.run(run())


@pytest.mark.parametrize("source", [None, "edit", "sim_tele", "edge", "bogus"])
def test_physical_command_source_fails_closed(source):
    node = NS()
    outcome = asyncio.run(method("on_robot_command")(node, {"command": "move_forward", "source_type": source}))
    assert outcome.status == "denied"


def test_no_op_and_inactive_never_dispatch_motion():
    registry = Mock()
    node = NS(_hardware_active=True, operation_mode=DriverOperationMode.NO_OP, _command_registry=registry)
    command = {"command": "move_forward", "source_type": "tele", "data": {}}
    assert asyncio.run(method("on_robot_command")(node, command)).status == "denied"
    node._hardware_active = False
    node.operation_mode = DriverOperationMode.TELEOP_REMOTE
    assert asyncio.run(method("on_robot_command")(node, command)).status == "denied"
    registry.handle_command.assert_not_called()


@pytest.mark.parametrize("active,estop,mode", [
    (False, False, DriverOperationMode.TELEOP_REMOTE),
    (True, True, DriverOperationMode.TELEOP_REMOTE),
    (True, False, DriverOperationMode.NO_OP),
])
def test_navigation_motion_obeys_same_lifecycle_mode_and_estop_guards(active, estop, mode):
    bridge = Mock()
    node = NS(_navigation_bridge=bridge, _hardware_active=active, _estop_active=estop,
        operation_mode=mode, twin_uuid="twin")
    nav = {"command":"goto", "source_type":"edge", "action_id":"goal"}
    asyncio.run(method("on_navigation_command")(node, nav))
    bridge._handle_navigation_command.assert_not_called()
    assert bridge._publish_nav_status.call_args.args[:3] == ("twin", "goal", "failed")
    nav["command"] = "stop"
    asyncio.run(method("on_navigation_command")(node, nav))
    bridge._handle_navigation_command.assert_called_once_with("twin", nav)


def test_joint_targets_never_use_velocity_effort_or_unknown_index_zero():
    bound = mapping(NATIVE)
    assert joint_targets({"source_type": "tele", "joint_name": PAN, "joint_state": {"velocity": .8}}, bound) == {}
    assert joint_targets({"source_type": "tele", "positions": {"unknown": .8}}, bound) == {}
    assert joint_targets({"source_type": "edit", "positions": {PAN: .8}}, bound) == {}
    assert joint_targets({"source_type": "tele", "target_positions": {PAN: .2, TILT: float("nan")}}, bound) == {PAN: .2}
    inbox = CommandInbox()
    inbox.submit({PAN: .1}, timestamp=10)
    assert not inbox.submit({PAN: .5}, timestamp=9)
    assert inbox.submit({TILT: .3}, timestamp=10)
    assert inbox.drain() == {PAN: .1, TILT: .3}


def test_partial_joint_sample_has_no_invented_positions():
    bound = mapping(NATIVE)
    msg = NS(name=[PAN, TILT, "unknown"], position=[.2], velocity=[.4, float("nan")], effort=[])
    assert joint_sample(msg, bound) == ({PAN: .2}, {PAN: .4}, {})


def test_pose_authority_zero_stamp_and_monotonic_throttle():
    mqtt = Mock(topic_prefix="")
    publisher = PosePublisher(mqtt, "twin", rate_hz=0, nav_enabled=True)
    pose = NS(position=NS(x=1., y=2., z=0.), orientation=NS(w=1., x=0., y=0., z=0.))
    assert publisher.publish(pose, authority="navigation", frame_id="map", stamp=0., now=1)
    assert not publisher.publish(pose, authority="odometry", frame_id="odom", stamp=0., now=2)
    assert publisher.publish(pose, authority="odometry", frame_id="odom", stamp=0., now=4)
    assert not publisher.publish(pose, authority="odometry", frame_id="odom", stamp=-1, now=5)
    assert mqtt.publish.call_count == 2


def info():
    return NS(header=NS(frame_id="camera"), width=640, height=480,
        k=[500., 0., 320., 0., 500., 240., 0., 0., 1.],
        roi=NS(x_offset=0, y_offset=0, width=0, height=0), binning_x=0, binning_y=0)


@pytest.mark.parametrize("mutation", [lambda m: setattr(m, "k", [0.]*9),
    lambda m: setattr(m, "width", 320), lambda m: setattr(m.roi, "x_offset", 5),
    lambda m: setattr(m, "binning_x", 2), lambda m: setattr(m.header, "frame_id", "other")])
def test_calibration_rejects_uncalibrated_cropped_and_mismatched_images(mutation):
    message = info()
    mutation(message)
    assert calibration(message, frame_id="camera", dimensions=(640, 480)) is None


def test_camera_info_debounce_and_sensor_name_are_independent_of_id():
    client = Mock()
    reporter = CameraInfoReporter(client, "twin", "schema_camera_name", debounce_s=1)
    payload = calibration(info(), frame_id="camera", dimensions=(640, 480))
    reporter.observe(payload, now=0)
    client.twins.report_camera_info.assert_not_called()
    reporter.observe(payload, now=2)
    reporter._future.result(timeout=2)
    reporter.observe(payload, now=3)
    reporter.close()
    client.twins.report_camera_info.assert_called_once_with("twin", "schema_camera_name", **payload)


def test_battery_cache_keeps_acquisition_time_and_expires():
    node = battery_node(NS(percentage=.5, voltage=11.1))
    assert node._battery_payload()["timestamp"] == 123.
    node._battery_acquired_at -= 20
    assert node._battery_payload() is None
    assert not node._publish_battery_status()


def test_health_measures_capture_and_ice_separately():
    track = NS(has_frames=lambda: False, captured_frame_count=4, frame_count=50)
    streamer = NS(streamer=track, pc=NS(connectionState="connected", iceConnectionState="checking"),
        _build_stream_config=lambda: {"kind": "camera", "source": "/image_raw", "resolution": "640x480", "fps": 15.})
    entry = camera_health(streamer, "front")["front"]
    assert not entry["is_healthy"] and entry["is_stale"]
    assert entry["ice_connection_state"] == "checking"
    assert entry["frames_sent"] == 50 and entry["frames_captured"] == 4
    track.has_frames = lambda: True
    assert camera_health(streamer, "front")["front"]["is_healthy"]


@pytest.mark.parametrize("field", ["pan", "tilt", "pan_delta", "tilt_delta"])
@pytest.mark.parametrize("value", [float("nan"), float("inf"), True, "0.1"])
def test_invalid_servo_values_never_start_interpolation(field, value):
    node = FakeNode()
    handler = CameraServoHandler(node)
    assert not handler.handle({field: value})
    assert handler._interpolation_timer is None


@pytest.mark.parametrize("data", [{"pwm": float("nan")}, {"pwm": True}, {"all": float("nan")}, {"leds": [1, float("inf")]}, {"io4": "nan"}])
def test_lights_invalid_all_forms_have_no_hardware_effect(data):
    node = FakeNode()
    handler = LightsHandler(node)
    assert not handler.handle(data)
    assert not handler._publishers["led_ctrl"].messages


def test_lights_clamp_and_toggle_share_actual_state():
    node = FakeNode()
    registry = CommandRegistry(node)
    node._command_registry = registry
    lights = registry._handlers["lights"]
    assert lights.handle({"leds": [999, -1]})
    assert lights._publishers["led_ctrl"].messages[-1].data == [255., 0.]
    assert registry.handle_command("actuation", {"command": "chassis_light_toggle"})
    assert lights._publishers["led_ctrl"].messages[-1].data == [0., 0.]


def test_imu_units_frame_and_scan_budget():
    header = NS(frame_id="lidar", stamp=NS(sec=0, nanosec=0))
    imu = NS(header=header, angular_velocity=NS(x=1., y=0., z=0.), linear_acceleration=NS(x=0., y=0., z=9.81))
    payload = imu_payload(imu, "imu")
    assert payload["gyro"]["x"] == 1 and payload["accel"]["z"] == 9.81
    assert payload["ros_timestamp"] == 0 and payload["units"]["gyro"] == "rad/s"
    scan = NS(ranges=[1., float("nan"), float("inf"), 100., 2.], angle_min=0., angle_increment=math.pi/2,
              range_min=.1, range_max=10.)
    points = scan_pointcloud(scan, max_points=5)
    assert points.shape == (2, 3)
    assert points[0].tolist() == [1., 0., 0.]
    assert len(scan_pointcloud(NS(**{**vars(scan), "ranges": [1.]*10000}), max_points=100)) <= 100


@pytest.mark.parametrize("filename", ["cameras.json", "credentials.json", "environment.json", "edge.json", "fingerprint.json"])
def test_snapshot_cache_invalidates_all_configuration_sources(tmp_path, monkeypatch, filename):
    from mqtt_bridge.edge_driver_env import load_twin_config
    (tmp_path / "twin.json").write_text(json.dumps({"uuid":"twin", "capabilities":{"sensors":[]}}))
    monkeypatch.setenv("CYBERWAVE_TWIN_JSON_FILE", str(tmp_path / "twin.json"))
    monkeypatch.setenv("CYBERWAVE_EDGE_CONFIG_DIR", str(tmp_path))
    first = load_twin_config(force=True)
    assert load_twin_config() is first
    path = tmp_path / filename
    temp = tmp_path / "atomic.json"
    temp.write_text(json.dumps({"generation":2}))
    temp.replace(path)
    assert load_twin_config() is not first


def test_navigation_anchor_matches_rigid_and_legacy_backend_semantics():
    from mqtt_bridge.projections import NavigationAnchor
    position, rotation = {"x":2.,"y":0.,"z":0.}, {"w":1.,"x":0.,"y":0.,"z":0.}
    settings = {"contract_version":1,"anchor_status":"localized","anchor_session_id":"a","odometry_session_id":"a",
                "origin":{"x":10.,"y":0.,"z":0.},"yaw_offset":90.,"scale":2.}
    p,q = NavigationAnchor(settings).to_environment(position, rotation)
    assert p == pytest.approx({"x":10.,"y":1.,"z":0.})
    assert q["z"] == pytest.approx(math.sqrt(.5))
    settings["contract_version"]=2
    assert NavigationAnchor(settings).to_environment(position,rotation)[0] == pytest.approx(p)
    legacy = {"origin":{"x":10.,"y":0.,"z":0.},"yaw_offset":90.,"scale":2.}
    p,q = NavigationAnchor(legacy).to_environment(position, rotation)
    assert p == {"x":-4.,"y":0.,"z":0.}
    assert q["z"] == pytest.approx(-math.sqrt(.5))


def test_unlocalized_anchor_and_missing_odom_tf_never_publish_as_environment():
    mqtt = Mock(topic_prefix="")
    settings = {"contract_version":2,"anchor_status":"localized","anchor_session_id":"old","odometry_session_id":"new"}
    publisher = PosePublisher(mqtt,"twin",anchor=settings)
    pose = NS(position=NS(x=1.,y=0.,z=0.),orientation=NS(w=1.,x=0.,y=0.,z=0.))
    assert not publisher.publish(pose, authority="odometry", frame_id="map")
    settings["odometry_session_id"]="old"
    publisher = PosePublisher(mqtt,"twin",anchor=settings)
    assert not publisher.publish(pose, authority="odometry", frame_id="odom")
    mqtt.publish.assert_not_called()


def test_credentials_workspace_is_forwarded_and_process_override_wins(tmp_path):
    from mqtt_bridge.edge_driver_env import build_twin_config
    (tmp_path/"credentials.json").write_text(json.dumps({"workspace_uuid":"credentials-workspace",
        "envs":{"CYBERWAVE_MQTT_TOPIC_PREFIX":"local/","CYBERWAVE_MQTT_USERNAME":"explicit"}}))
    (tmp_path/"twin.json").write_text(json.dumps({"uuid":"twin"}))
    env = {"CYBERWAVE_TWIN_JSON_FILE":str(tmp_path/"twin.json")}
    snapshot = build_twin_config(env,config_dir=tmp_path)
    assert snapshot.env.workspace_id == "credentials-workspace"
    assert snapshot.env.mqtt_topic_prefix == "local/"
    assert snapshot.env.mqtt_username == "explicit"
    snapshot = build_twin_config({**env,"CYBERWAVE_WORKSPACE_ID":"selected"},config_dir=tmp_path)
    assert snapshot.env.workspace_id == "selected"
