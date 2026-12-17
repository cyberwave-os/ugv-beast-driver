#!/usr/bin/env python3
import asyncio
import base64
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import traceback

import paho.mqtt.client as mqtt
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, JointState, BatteryState, Imu, LaserScan
import yaml

TWIN = "27dca72f-0000-4000-8000-000000000001"
NS = "/ugv_beast_27dca7"
PAN = "pt_base_link_to_pt_link1"
TILT = "pt_link1_to_pt_link2"


def main():
    global TWIN, NS
    transport = sys.argv[1]
    from mqtt_bridge.edge_driver_env import resolve_mqtt_topic_prefix
    from mqtt_bridge.ros_topic_namespace import derive_robot_namespace
    prefix = resolve_mqtt_topic_prefix()
    token = None
    username = None
    if os.getenv("UGV_E2E_TOKEN_FILE"):
        token = json.loads(Path(os.environ["UGV_E2E_TOKEN_FILE"]).read_text())["token"]
        username = "cwh_" + hashlib.sha256(token.encode()).hexdigest()
        os.environ["CYBERWAVE_API_KEY"] = token
    canonical = os.getenv("UGV_E2E_CAMERA_COORDINATES", "native") == "canonical"
    camera_sign = -1 if canonical else 1
    results = {"transport": transport, "camera_coordinates": "canonical" if canonical else "native", "checks": {}, "failures": []}
    config = Path("/tmp/ugv-e2e-config")
    config.mkdir(exist_ok=True)
    twin = {"uuid": TWIN, "environment_uuid": "e2e-local", "asset": {"registry_id": "waveshare/ugv-beast"},
            "capabilities": {"sensors": [{"id": "front_camera", "type": "rgb", "parent_link": "camera_link"}]}}
    identity = {"w": 1., "x": 0., "y": 0., "z": 0.}
    twin["universal_schema"] = {"joints": [
        {"name": PAN, "type": "revolute", "parent_link": "base_link", "child_link": "pt_link1",
         "axis": {"x": 0., "y": 0., "z": 1. if canonical else -1.}, "pose": {"orientation": identity}},
        {"name": TILT, "type": "revolute", "parent_link": "pt_link1", "child_link": "pt_link2",
         "axis": {"x": 0., "y": 1. if canonical else 0., "z": 0. if canonical else 1.},
         "pose": {"orientation": identity if canonical else {"w": math.sqrt(.5), "x": math.sqrt(.5), "y": 0., "z": 0.}}},
    ]}
    if os.getenv("UGV_E2E_TWIN_FILE"):
        twin = json.loads(Path(os.environ["UGV_E2E_TWIN_FILE"]).read_text())
        TWIN = twin["uuid"]
        NS = "/" + derive_robot_namespace(TWIN)
    results["twin_uuid"] = TWIN
    results["topic_prefix"] = prefix
    results["authenticated"] = token is not None
    (config / "twin.json").write_text(json.dumps(twin))
    os.environ.update(CYBERWAVE_TWIN_UUID=TWIN, CYBERWAVE_TWIN_JSON_FILE=str(config / "twin.json"),
                      CYBERWAVE_EDGE_CONFIG_DIR=str(config))
    share = Path(get_package_share_directory("mqtt_bridge"))
    mapping = yaml.safe_load((share / "config/mappings/robot_ugv_beast_v1.yaml").read_text())
    mapping["camera"]["managed_by_bridge"] = False
    mapping["internal_odometry"]["enabled"] = False
    (config / "mapping.yaml").write_text(yaml.safe_dump(mapping))
    messages, velocity, servo = [], [], []
    connected = threading.Event()
    client = mqtt.Client(client_id="e2e-observer-" + transport)
    if token:
        client.username_pw_set(username, token)
    def on_connect(client, userdata, flags, rc):
        if rc == 0:
            client.subscribe(prefix + "cyberwave/#", qos=1)
            connected.set()
    def on_message(client, userdata, message):
        try:
            messages.append((message.topic, json.loads(message.payload)))
        except (ValueError, UnicodeDecodeError):
            pass
    client.on_connect, client.on_message = on_connect, on_message
    for attempt in range(30):
        try:
            client.connect(os.getenv("CYBERWAVE_MQTT_HOST", "broker"), int(os.getenv("CYBERWAVE_MQTT_PORT", "1883")))
            break
        except OSError:
            time.sleep(.2)
    client.loop_start()
    assert connected.wait(5), "Observer MQTT connection failed"
    rclpy.init()
    node = rclpy.create_node("ugv_e2e_simulated_hardware")
    _subscriptions = [
        node.create_subscription(Twist, NS + "/cmd_vel", lambda m: velocity.append((m.linear.x, m.angular.z)), 10),
        node.create_subscription(JointState, NS + "/ugv/joint_states",
                                 lambda m: servo.append(dict(zip(m.name, m.position))) if m.header.frame_id == "tele" else None, 10),
    ]
    joint_pub = node.create_publisher(JointState, NS + "/joint_states", 10)
    odom_pub = node.create_publisher(Odometry, NS + "/odom", 10)
    image_pub = node.create_publisher(Image, NS + "/image_raw", 10)
    battery_pub = node.create_publisher(BatteryState, NS + "/ugv/battery_status", 10)
    imu_pub = node.create_publisher(Imu, NS + "/imu/data_raw", 10)
    scan_pub = node.create_publisher(LaserScan, NS + "/scan", 10)
    log = open("/results/bridge-" + transport + ".log", "w")
    command = ["ros2", "run", "mqtt_bridge", "mqtt_bridge_node", "--ros-args", "-p", "robot_id:=robot_ugv_beast_v1",
               "-p", "mapping_file:=" + str(config / "mapping.yaml"), "-p", "webrtc.auto_start:=false",
               "-p", "broker.use_paho_direct:=" + str(transport == "paho").lower()]
    if token:
        auth_params = config / "auth.yaml"
        auth_params.write_text(yaml.safe_dump({"/**": {"ros__parameters": {
            "broker.username": username, "broker.password": token}}}))
        auth_params.chmod(0o600)
        command += ["--params-file", str(auth_params)]
    bridge = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            if bridge.poll() is not None:
                raise RuntimeError("Bridge exited; inspect bridge log")
            rclpy.spin_once(node, timeout_sec=.03)
    def wait(predicate, seconds=10):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            if predicate():
                return True
            spin(.05)
        return bool(predicate())
    def check(name, passed, detail=None):
        results["checks"][name] = {"passed": bool(passed), "detail": copy.deepcopy(detail)}
        if not passed:
            results["failures"].append(name)
        print(("PASS " if passed else "FAIL ") + name, flush=True)
    def send(command, data=None, source="tele"):
        payload = {"command": command, "data": data or {}, "source_type": source, "timestamp": time.time()}
        client.publish(f"{prefix}cyberwave/twin/{TWIN}/command", json.dumps(payload), qos=1).wait_for_publish(3)
    readiness_sent_at = -math.inf
    def driver_ready():
        nonlocal readiness_sent_at
        if not odom_pub.get_subscription_count() or not image_pub.get_subscription_count():
            return False
        # Wait for an MQTT reply; ROS subscriptions precede SDK wiring.
        if time.monotonic() - readiness_sent_at > .5:
            send("status_query")
            readiness_sent_at = time.monotonic()
        return any(t == f"{prefix}cyberwave/twin/{TWIN}/get_status/status" for t, _ in messages)
    try:
        check("namespaced_driver_ready", wait(driver_ready, 60))
        spin(2)
        check("optional_sensor_subscriptions_disabled_by_default",
              imu_pub.get_subscription_count() == 0 and scan_pub.get_subscription_count() == 0)
        for _ in range(3):
            imu_pub.publish(Imu())
            scan_pub.publish(LaserScan())
            spin(.1)
        sensor_topics = {f"{prefix}cyberwave/twin/{TWIN}/{leaf}" for leaf in ("imu", "pointcloud")}
        check("disabled_sensors_emit_no_cloud_traffic", not any(t in sensor_topics for t, m in messages))
        photo_topic = f"{prefix}cyberwave/twin/{TWIN}/camera/photo"
        photo_status = f"{prefix}cyberwave/twin/{TWIN}/take_photo/status"
        battery_topic = f"{prefix}cyberwave/twin/{TWIN}/battery/status"
        send("take_photo", {"sensor_id": "front_camera"})
        photo_error = wait(lambda: any(t == photo_status and m.get("data", {}).get("status") == "error" for t, m in messages), 3)
        check("photo_without_real_frame_rejected", photo_error and not any(t == photo_topic for t, m in messages))
        battery = BatteryState()
        battery.voltage, battery.percentage = 11.1, .5
        check("battery_ros_subscription_ready", wait(lambda: battery_pub.get_subscription_count() > 0))
        for _ in range(4):
            battery_pub.publish(battery)
            spin(.15)
        messages.clear()
        send("battery_check")
        battery_ok = wait(lambda: any(t == battery_topic and abs(m.get("percentage", -99) - 50.) < 1e-6 for t, m in messages), 3)
        check("battery_check_uses_percent_contract", battery_ok and any(t == battery_topic and m.get("source_type") == "edge" and abs(m.get("voltage", 0) - 11.1) < .001 for t, m in messages))
        battery.percentage = float("nan")
        for _ in range(4):
            battery_pub.publish(battery)
            spin(.15)
        messages.clear()
        send("battery_check")
        spin(.5)
        check("unknown_battery_never_reports_placeholder", not any(t == battery_topic for t, m in messages))
        send("remoteoperate")
        spin(1)
        send("move_forward", {"speed": .2})
        check("tele_command_reaches_namespaced_ros", wait(lambda: any(x > 0 for x, z in velocity)))
        velocity.clear()
        send("turn_left")
        check("turn_command_reaches_namespaced_ros", wait(lambda: any(abs(z) > 0 for x, z in velocity)), velocity)
        send("stop")
        spin(1)
        velocity.clear()
        send("move_forward", {"speed": .2}, source="sim_tele")
        spin(1)
        check("sim_tele_never_actuates_hardware", not any(abs(x) + abs(z) > 1e-9 for x, z in velocity), velocity)
        send("camera_servo", {"pan": .4, "tilt": .3})
        exact = lambda: any(abs(p.get(PAN, -9) - .4) < 1e-9 and abs(p.get(TILT, -9) - .3) < 1e-9 for p in servo)
        check("exact_final_servo_target_reaches_ros", wait(exact, 3), servo[-3:])
        spin(.5)
        messages.clear()
        zero = JointState()
        zero.name, zero.position = [PAN, TILT], [0., 0.]
        for _ in range(15):
            zero.header.stamp = node.get_clock().now().to_msg()
            joint_pub.publish(zero)
            spin(.12)
        positions = []
        for topic, message in messages:
            if topic.startswith(f"{prefix}cyberwave/joint/{TWIN}/") and message.get("source_type") == "edge":
                if message.get("positions"):
                    positions.append(message["positions"])
                elif message.get("joint_name") and "position" in message.get("joint_state", {}):
                    positions.append({message["joint_name"]: message["joint_state"]["position"]})
        seen = {name for position in positions for name in position}
        check("default_zero_feedback_does_not_reset_servo", {PAN, TILT} <= seen and all(
            abs(p.get(PAN, camera_sign * .4) - camera_sign * .4) < 1e-9 and abs(p.get(TILT, camera_sign * .3) - camera_sign * .3) < 1e-9 for p in positions), positions[-3:])
        odom = Odometry()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = 1.25
        odom.pose.pose.position.y = -0.75
        odom.pose.pose.orientation.z = math.sin(math.pi / 4)
        odom.pose.pose.orientation.w = math.cos(math.pi / 4)
        messages.clear()
        for _ in range(12):
            odom.header.stamp = node.get_clock().now().to_msg()
            odom_pub.publish(odom)
            spin(.15)
        pose_messages = {t.rsplit("/", 1)[-1]: p for t, p in messages if t in (
            f"{prefix}cyberwave/twin/{TWIN}/position", f"{prefix}cyberwave/twin/{TWIN}/rotation", f"{prefix}cyberwave/twin/{TWIN}/pose")}
        p, q = pose_messages.get("position", {}), pose_messages.get("rotation", {})
        if transport == "paho":
            p = q = pose_messages.get("pose", {})
            check("atomic_pose_frame_is_renderable", p.get("frame_id") == "odom", p)
        check("translation_contract", p.get("source_type") == "edge" and p.get("position", {}).get("x") == 1.25
              and p.get("position", {}).get("y") == -.75, p)
        check("rotation_contract", q.get("source_type") == "edge" and abs(q.get("rotation", {}).get("z", -9) - math.sin(math.pi / 4)) < 1e-9, q)
        velocity.clear()
        send("move_forward")
        moved = wait(lambda: any(x > 0 for x, z in velocity))
        linear = next((x for x, z in velocity if x > 0), 0.)
        odom.pose.pose.position.y += linear
        messages.clear()
        for _ in range(8):
            odom.header.stamp = node.get_clock().now().to_msg()
            odom_pub.publish(odom)
            spin(.15)
        pose_topic = f"{prefix}cyberwave/twin/{TWIN}/" + ("pose" if transport == "paho" else "position")
        reported = [m.get("position", {}) for t, m in messages if t == pose_topic]
        check("forward_after_turn_preserves_heading_feedback", moved and any(
            p.get("x") == 1.25 and abs(p.get("y", -9) - (-.75 + linear)) < 1e-9 for p in reported), reported[-1:])
        send("stop")
        from mqtt_bridge.plugins.ros_camera import ROSVideoStreamTrack
        track = ROSVideoStreamTrack(node, topic=NS + "/image_raw", width=16, height=16)
        async def capture_waits_for_real_frame(stream, timeout=.2):
            try:
                await asyncio.wait_for(stream.recv(), timeout=timeout)
                return False
            except asyncio.TimeoutError:
                return stream.frame_count == 0
        check("absent_capture_does_not_generate_grey_video", asyncio.run(capture_waits_for_real_frame(track, timeout=6)))
        frame = Image()
        frame.width, frame.height, frame.encoding, frame.step = 16, 16, "rgb8", 52
        frame.data = list((bytes([220, 40, 10]) * 16 + bytes([0, 0, 0, 0])) * 16)
        for _ in range(8):
            image_pub.publish(frame)
            spin(.15)
        capture_timer = node.create_timer(.1, lambda: image_pub.publish(frame))
        messages.clear()
        if os.getenv("UGV_E2E_COLAB_SDK") == "1":
            from colab_sdk_flow import run_colab_flow
            run_colab_flow(twin, prefix, messages, velocity, spin, wait, check)
        else:
            send("take_photo", {"sensor_id": "front_camera"})
        photo_received = wait(lambda: any(t == photo_topic for t, m in messages), 5)
        photos = [m for t, m in messages if t == photo_topic]
        photo = photos[-1] if photos else {}
        import cv2
        import numpy as np
        jpeg = cv2.imdecode(np.frombuffer(base64.b64decode(photo.get("image", "")), dtype=np.uint8), cv2.IMREAD_COLOR) if photo_received else None
        check("snapshot_preserves_sensor_and_pixels", photo.get("sensor_id") == "front_camera" and photo.get("source_type") == "edge" and jpeg is not None and jpeg.shape[:2] == (16, 16) and float(jpeg[:, :, 2].mean()) > 150)
        messages.clear()
        send("actuation", {"command": "take_photo", "data": {"sensor_id": "another_camera"}})
        wrong_sensor_error = wait(lambda: any(t == photo_status and m.get("data", {}).get("status") == "error" for t, m in messages), 3)
        check("snapshot_wrong_sensor_rejected", wrong_sensor_error and not any(t == photo_topic for t, m in messages))
        node.destroy_timer(capture_timer)
        for _ in range(8):
            image_pub.publish(frame)
            spin(.15)
        decoded = track.get_latest_frame_bgr()
        check("padded_ros_image_decodes", decoded is not None and decoded.shape == (16, 16, 3)
              and tuple(decoded[0, 0]) == (10, 40, 220), None if decoded is None else list(decoded.shape))
        if decoded is not None:
            video_frame = asyncio.run(track.recv())
            check("ros_track_produces_av_video_frame", video_frame.width == 16 and video_frame.height == 16)
            async def loopback():
                from aiortc import RTCConfiguration, RTCPeerConnection, RTCRtpSender
                sender = RTCPeerConnection(RTCConfiguration(iceServers=[]))
                receiver = RTCPeerConnection(RTCConfiguration(iceServers=[]))
                received = asyncio.get_running_loop().create_future()
                tasks = []
                @receiver.on("track")
                def receive(remote):
                    async def consume():
                        try:
                            result = await remote.recv()
                            if not received.done():
                                received.set_result(result)
                        except Exception as exc:
                            if not received.done():
                                received.set_exception(exc)
                    tasks.append(asyncio.create_task(consume()))
                sender.addTrack(track)
                h264 = [codec for codec in RTCRtpSender.getCapabilities("video").codecs
                        if codec.mimeType.lower() == "video/h264"]
                assert h264, "Installed aiortc must support production H264 video"
                sender.getTransceivers()[0].setCodecPreferences(h264)
                try:
                    await sender.setLocalDescription(await sender.createOffer())
                    await receiver.setRemoteDescription(sender.localDescription)
                    await receiver.setLocalDescription(await receiver.createAnswer())
                    await sender.setRemoteDescription(receiver.localDescription)
                    sdp = receiver.localDescription.sdp.lower()
                    check("webrtc_negotiates_production_h264", "h264/90000" in sdp and "vp8/90000" not in sdp)
                    return await asyncio.wait_for(received, timeout=15)
                finally:
                    await sender.close()
                    await receiver.close()
                    for task in tasks:
                        task.cancel()
                    await asyncio.gather(*tasks, return_exceptions=True)
            received_frame = asyncio.run(loopback())
            pixel = received_frame.to_ndarray(format="rgb24").mean(axis=(0, 1))
            check("real_webrtc_loopback_preserves_frame_identity", received_frame.width == 16
                  and received_frame.height == 16 and pixel[0] > 150 and pixel[1] < 90 and pixel[2] < 90,
                  [float(v) for v in pixel])
        recovery_track = ROSVideoStreamTrack(node, topic=NS + "/image_raw", width=16, height=16)
        spin(.3)
        for _ in range(4):
            image_pub.publish(frame)
            spin(.15)
        spin(10.2)
        check("stale_capture_does_not_replay_video", recovery_track.get_latest_frame_bgr() is None and asyncio.run(capture_waits_for_real_frame(recovery_track)))
        messages.clear()
        send("take_photo", {"sensor_id": "front_camera"})
        stale_error = wait(lambda: any(t == photo_status and m.get("data", {}).get("status") == "error" for t, m in messages), 3)
        check("stale_snapshot_rejected", stale_error and not any(t == photo_topic for t, m in messages))
        frame.data = list((bytes([10, 210, 20]) * 16 + bytes([0, 0, 0, 0])) * 16)
        for _ in range(4):
            image_pub.publish(frame)
            spin(.15)
        recovered = asyncio.run(asyncio.wait_for(recovery_track.recv(), timeout=2))
        recovered_pixel = recovered.to_ndarray(format="rgb24").mean(axis=(0, 1))
        check("camera_resumes_with_new_pixels_after_capture_loss", recovered_pixel[1] > 150 and recovered_pixel[0] < 90)
        recovery_track.stop()
        hold_until = time.monotonic() + float(os.getenv("UGV_E2E_HOLD_SECONDS", "0"))
        while time.monotonic() < hold_until:
            odom.header.stamp = node.get_clock().now().to_msg()
            odom_pub.publish(odom)
            joint_pub.publish(zero)
            spin(.25)
        track.stop()
        log.flush()
        log_text = Path(log.name).read_text()
        check("requested_transport_used", "Connected to Cyberwave servers" in log_text if transport == "sdk"
              else "Forcing paho-mqtt direct connection" in log_text)
    except Exception:
        results["failures"].append("harness_execution_error")
        results["exception"] = traceback.format_exc()
        raise
    finally:
        bridge.terminate()
        try:
            bridge.wait(timeout=10)
        except subprocess.TimeoutExpired:
            bridge.kill()
            bridge.wait()
        log.close()
        if token:
            log_path = Path(log.name)
            log_path.write_text(log_path.read_text().replace(token, "[redacted]").replace(token[:8], "[redacted]"))
        client.disconnect()
        client.loop_stop()
        node.destroy_node()
        rclpy.shutdown()
        Path("/results/" + transport + ".json").write_text(json.dumps(results, indent=2))
    assert not results["failures"], results["failures"]


if __name__ == "__main__":
    main()
