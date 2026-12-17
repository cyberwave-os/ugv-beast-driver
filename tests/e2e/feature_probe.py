#!/usr/bin/env python3
import json
import math
import os
import signal
import socket
from pathlib import Path
import subprocess
import threading
import time
import traceback

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose, FollowPath
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import Float32MultiArray
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from cyberwave import Cyberwave
import yaml
from ament_index_python.packages import get_package_share_directory
from platform_fixture import PlatformFixture, TWIN

NS = "/ugv_beast_27dca7"


def wait(predicate, timeout=6):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(.03)
    return bool(predicate())


def main():
    zenoh_router = None
    zenoh_enabled = os.getenv("UGV_E2E_ZENOH") == "1"
    if zenoh_enabled:
        import zenoh
        with socket.socket() as listener:
            listener.bind(("127.0.0.1",0))
            port=listener.getsockname()[1]
        cfg=zenoh.Config()
        cfg.insert_json5("mode", '"peer"')
        cfg.insert_json5("listen/endpoints", json.dumps([f"tcp/127.0.0.1:{port}"]))
        cfg.insert_json5("scouting/multicast/enabled", "false")
        zenoh_router=zenoh.open(cfg)
        os.environ.update(ZENOH_CONNECT=f"tcp/127.0.0.1:{port}", ZENOH_MODE="client",
                          CYBERWAVE_DATA_BACKEND="zenoh", CYBERWAVE_PUBLISH_MODE="dual")
    platform = PlatformFixture()
    config = Path("/tmp/ugv-feature-config")
    config.mkdir(exist_ok=True)
    platform.twin["controller_policy_uuid"] = "fixture-remote-controller"
    (config / "twin.json").write_text(json.dumps(platform.twin))
    (config / "environment.json").write_text(json.dumps({"uuid":platform.twin["environment_uuid"],
        "settings":{"navigation":{"contract_version":2,"anchor_status":"localized",
            "anchor_session_id":"test-session","odometry_session_id":"test-session",
            "origin":{"x":10.,"y":0.,"z":0.},"yaw_offset":90.,"scale":1.}}}))
    share = Path(get_package_share_directory("mqtt_bridge"))
    mapping = yaml.safe_load((share / "config/mappings/robot_ugv_beast_v1.yaml").read_text())
    mapping["camera"]["managed_by_bridge"] = False
    mapping["internal_odometry"]["enabled"] = False
    (config / "mapping.yaml").write_text(yaml.safe_dump(mapping))
    env = {**os.environ, "CYBERWAVE_BASE_URL": platform.url, "CYBERWAVE_TWIN_UUID": TWIN,
           "CYBERWAVE_TWIN_JSON_FILE": str(config / "twin.json"), "CYBERWAVE_EDGE_CONFIG_DIR": str(config),
           "CYBERWAVE_WORKSPACE_ID": "workspace-local"}
    log = open("/results/features-bridge.log", "w")
    bridge = subprocess.Popen(["ros2", "run", "mqtt_bridge", "mqtt_bridge_node", "--ros-args",
        "-p", "mapping_file:=" + str(config / "mapping.yaml"), "-p", "webrtc.auto_start:=false",
        "-p", "mapping_reload_on_change:=true", "-p", "sensors.imu.enabled:=true", "-p", "sensors.lidar.enabled:=true", "-p", "sensors.zenoh.enabled:="+str(zenoh_enabled).lower()], env=env, stdout=log, stderr=log, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("ugv_feature_hardware")
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    messages, velocity, leds, joints, goals = [], [], [], [], []
    subscriptions = [node.create_subscription(Twist, NS + "/cmd_vel", lambda m: velocity.append((m.linear.x, m.angular.z)), 10),
        node.create_subscription(Float32MultiArray, NS + "/ugv/led_ctrl", lambda m: leds.append(list(m.data)), 10),
        node.create_subscription(JointState, NS + "/ugv/joint_states", lambda m: joints.append(dict(zip(m.name, m.position))), 10)]
    def execute(handle):
        goals.append(handle.request)
        for _ in range(100):
            if handle.is_cancel_requested:
                handle.canceled()
                return NavigateToPose.Result() if isinstance(handle.request, NavigateToPose.Goal) else FollowPath.Result()
            time.sleep(.03)
        handle.succeed()
        return NavigateToPose.Result() if isinstance(handle.request, NavigateToPose.Goal) else FollowPath.Result()
    servers = [ActionServer(node, NavigateToPose, NS + "/navigate_to_pose", execute_callback=execute,
        cancel_callback=lambda _: CancelResponse.ACCEPT,
        goal_callback=lambda goal: GoalResponse.REJECT if goal.pose.pose.position.x == 99 else GoalResponse.ACCEPT),
        ActionServer(node, FollowPath, NS + "/follow_path", execute_callback=execute,
        cancel_callback=lambda _: CancelResponse.ACCEPT)]
    odom_pub = node.create_publisher(Odometry, NS + "/odom", 10)
    image_pub = node.create_publisher(Image, NS + "/image_raw", 10)
    info_pub = node.create_publisher(CameraInfo, NS + "/camera_info", 10)
    imu_pub = node.create_publisher(Imu, NS + "/imu/data_raw", 10)
    scan_pub = node.create_publisher(LaserScan, NS + "/scan", 10)
    cw = Cyberwave(api_key="local-feature-only", base_url=platform.url,
        mqtt_host=os.environ["CYBERWAVE_MQTT_HOST"], mqtt_port=1883, mqtt_use_tls=False, source_type="tele")
    prefix = cw.mqtt.topic_prefix
    cw.mqtt.subscribe(prefix + "cyberwave/#", lambda payload, *args: None, subscriber_key="unused")
    for leaf in ("navigate/status", "camera/photo", "edge_health", "imu", "pointcloud", "telemetry", "lights/status", "get_status/status", "webrtc-offer", "position", "rotation"):
        topic = f"{prefix}cyberwave/twin/{TWIN}/{leaf}"
        cw.mqtt.subscribe(topic, lambda payload, leaf=leaf: messages.append((leaf, payload)), subscriber_key="features:"+leaf)
    cw.mqtt.connect()
    checks = {}
    def check(name, ok, detail=None):
        checks[name] = {"passed": bool(ok), "detail": detail}
        print(("PASS " if ok else "FAIL ") + name, flush=True)
    def request(name, data=None, source="tele"):
        return cw.mqtt.request_command(TWIN, name, data, source_type=source, timeout_s=5)
    def navigation(payload):
        cw.mqtt.publish(f"{prefix}cyberwave/twin/{TWIN}/navigate/command", payload, qos=1)
    def nav_status(action, status):
        return any(leaf == "navigate/status" and p.get("action_id") == action and p.get("status") == status for leaf, p in messages)
    timers = []
    sensor_subscriptions = []
    zenoh_subscriptions = []
    try:
        check("installed_ros_driver_ready", wait(lambda: image_pub.get_subscription_count() and cw.mqtt.connected, 30))
        time.sleep(1)
        check("mqtt_v5_correlated_accept", request("remoteoperate")["status"] == "accepted")
        check("unknown_command_correlated_rejection", request("not_implemented")["status"] == "rejected")
        velocity.clear()
        check("sim_source_denied", request("move_forward", {"linear_x": .2}, "sim_tele")["status"] == "denied")
        time.sleep(.2)
        check("denied_command_has_no_motion", not any(abs(x)+abs(z) > 0 for x,z in velocity))
        check("velocity_sdk_request_actuates", request("move_forward", {"linear_x": .2})["status"] == "accepted" and wait(lambda: any(x > 0 for x,z in velocity)))
        check("estop_executes_local_twist_stop", request("estop", {"activate": True})["status"] == "accepted" and wait(lambda: velocity[-1] == (0., 0.)))
        check("estop_latches_motion_guard", request("move_forward", {"linear_x":.2})["status"]=="denied")
        check("estop_explicit_release", request("estop", {"activate":False})["status"]=="accepted")
        check("servo_nan_rejected", request("camera_servo", {"pan": "nan"})["status"] == "rejected")
        pan, tilt = "pt_base_link_to_pt_link1", "pt_link1_to_pt_link2"
        cw.mqtt.update_joints_state(TWIN, {pan: .2, tilt: .1}, source_type="tele", as_targets=True, timestamp=time.time())
        check("sdk_set_joints_reaches_exact_ros_target", wait(lambda: any(abs(p.get(pan, -9)-.2)<1e-9 and abs(p.get(tilt,-9)-.1)<1e-9 for p in joints)))
        check("lights_normalize_and_clamp", request("lights", {"leds": [999, -1]})["status"] == "accepted" and wait(lambda: leds and leds[-1] == [255., 0.]))
        check("toggle_uses_absolute_light_state", request("chassis_light_toggle")["status"] == "accepted" and wait(lambda: leds[-1] == [0.,0.]))
        check("unimplemented_capability_rejected", request("gripper", {"position": 1})["status"] == "rejected")
        check("start_video_request_accepted", request("start_video", {"recording":False})["status"]=="accepted")
        check("stop_video_during_capture_wait", request("stop_video")["status"]=="accepted")
        # SDK stop needs 0.5s to settle before capture restarts.
        time.sleep(.8)
        image = Image()
        image.header.frame_id="camera_link"
        image.width, image.height, image.encoding, image.step = 16,16,"rgb8",48
        image.data = list(bytes([200,30,10])*256)
        info = CameraInfo()
        info.header.frame_id="camera_link"
        info.width, info.height = 16,16
        info.k = [10.,0.,8.,0.,10.,8.,0.,0.,1.]
        timers.append(node.create_timer(.1, lambda: image_pub.publish(image)))
        time.sleep(.4)
        check("stopped_capture_wait_emits_no_late_offer", not any(l=="webrtc-offer" for l,p in messages))
        check("video_restarts_after_pending_start_cancel", request("start_video", {"recording":False})["status"]=="accepted" and
            wait(lambda: any(l=="webrtc-offer" for l,p in messages), 6))
        check("stop_video_during_answer_wait", request("stop_video")["status"]=="accepted")
        time.sleep(.8)
        info_timer = node.create_timer(.1, lambda: info_pub.publish(info))
        timers.append(info_timer)
        check("camera_info_reaches_sdk_rest_endpoint", wait(lambda: len(platform.camera_reports) == 1, 6))
        time.sleep(1)
        check("camera_info_report_is_debounced", len(platform.camera_reports) == 1)
        report_paths = [r[1] for r in platform.requests if "/camera-info" in r[1]]
        check("camera_info_uses_schema_name_and_workspace", bool(report_paths) and "/calibrated_front/" in report_paths[0] and "workspace_uuid=workspace-local" in report_paths[0])
        info.k[0] = 11.
        check("changed_calibration_follows_success_without_retry_delay",
            wait(lambda: len(platform.camera_reports)==2 and platform.camera_reports[-1]["fx"]==11., 4))
        info.k = [0.]*9
        time.sleep(.4)
        check("uncalibrated_camera_info_not_reported", len(platform.camera_reports) == 2)
        rover = cw.twins.get(TWIN)
        sdk_imu, sdk_clouds = [], []
        sensor_subscriptions = [rover.imu["imu"].on_update(lambda p: sdk_imu.append(dict(p))),
                                rover.lidar["lidar"].on_pointcloud(sdk_clouds.append)]
        zenoh_imu, zenoh_clouds = [], []
        if zenoh_enabled:
            zenoh_subscriptions = [cw.data_bus_for(TWIN).subscribe("imu", zenoh_imu.append),
                cw.data_bus_for(TWIN,sensor_name="lidar").subscribe("pointcloud", zenoh_clouds.append)]
        imu = Imu()
        imu.header.frame_id="imu_link"
        imu.angular_velocity.z=.25
        imu.linear_acceleration.z=9.81
        scan = LaserScan()
        scan.header.frame_id="laser"
        scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max = 0., math.pi/2, .1, 10.
        scan.ranges=[1.,2.,float("inf"),float("nan")]
        for _ in range(10):
            imu_pub.publish(imu)
            scan_pub.publish(scan)
            time.sleep(.1)
        check("imu_opt_in_uses_sdk_consumer_contract", wait(lambda: any(l=="imu" and p.get("gyro",{}).get("z")==.25 for l,p in messages)))
        check("imu_public_sdk_handle_receives", wait(lambda: sdk_imu and sdk_imu[-1]["gyro"]["z"]==.25))
        decoded = sdk_clouds[-1] if sdk_clouds else None
        check("lidar_ros_to_sdk_pointcloud", decoded is not None and decoded.shape==(2,3) and np.allclose(decoded[0],[1,0,0]))
        if zenoh_enabled:
            check("zenoh_imu_public_databus", wait(lambda: zenoh_imu and zenoh_imu[-1]["gyro"]["z"]==.25))
            check("zenoh_lidar_public_databus", wait(lambda: zenoh_clouds and zenoh_clouds[-1].shape==(2,3)))
            zenoh_router.close()
            zenoh_router=None
            imu.angular_velocity.z=.75
            for _ in range(5):
                imu_pub.publish(imu)
                scan_pub.publish(scan)
                time.sleep(.1)
            check("zenoh_failure_preserves_mqtt_stream", wait(lambda: any(l=="imu" and p.get("gyro",{}).get("z")==.75 for l,p in messages)))
            check("zenoh_failure_preserves_commands", request("stop")["status"]=="accepted")
        odom = Odometry()
        odom.header.frame_id="map"
        odom.pose.pose.position.x=1.
        odom.pose.pose.orientation.w=1.
        for _ in range(4):
            odom_pub.publish(odom)
            time.sleep(.25)
        check("ros_pose_uses_environment_anchor", wait(lambda: any(l=="position" and
            abs(p.get("position",{}).get("x",0)-10.)<1e-6 and abs(p.get("position",{}).get("y",0)-1.)<1e-6 for l,p in messages)))
        check("status_query_uses_namespaced_cache", request("status_query", {"target":"odom"})["status"]=="accepted" and
            wait(lambda: any(l=="get_status/status" and p.get("data",{}).get("status")=="success" for l,p in messages)))
        action = {"source_type":"edge", "command":"goto", "action_id":"backend-goto", "nav_frame_coords":True,
                  "reference_frame":"map", "coordinate_frame":{"kind":"cartesian","frame_id":"map","linear_units":"m"},
                  "position":{"x":1.,"y":2.,"z":0.}, "rotation":[math.sqrt(.5),0.,0.,math.sqrt(.5)]}
        navigation(action)
        check("backend_edge_navigation_reaches_nav2", wait(lambda: nav_status("backend-goto","running")))
        check("backend_wxyz_orientation_preserved", bool(goals) and abs(goals[-1].pose.pose.orientation.z-math.sqrt(.5))<1e-9)
        navigation({"source_type":"edge","command":"pause","action_id":"backend-pause"})
        check("pause_waits_for_nav2_cancel_confirmation", wait(lambda: nav_status("backend-pause","completed")))
        navigation({"source_type":"edge","command":"resume","action_id":"backend-resume"})
        check("resume_preserves_goal_and_new_action_id", wait(lambda: nav_status("backend-resume","running")))
        navigation({"source_type":"sim_tele","command":"stop","action_id":"cross-runtime-stop"})
        check("navigation_stop_exception_is_honored", wait(lambda: nav_status("cross-runtime-stop","completed")))
        navigation({**action, "command":"path", "action_id":"backend-path", "waypoints":[
            {"position":{"x":1.,"y":0.,"z":0.},"yaw":0.},
            {"position":{"x":2.,"y":0.,"z":0.},"yaw":90.}],
            "coordinate_frame":{"kind":"cartesian","frame_id":"map","linear_units":"m","yaw_units":"deg"}})
        check("backend_path_reaches_follow_path", wait(lambda: nav_status("backend-path","running")) and len(goals[-1].path.poses)==2)
        check("path_explicit_degree_orientation", abs(goals[-1].path.poses[-1].pose.orientation.z-math.sqrt(.5))<1e-9)
        navigation({"source_type":"edge","command":"stop","action_id":"path-stop"})
        check("path_cancel_confirmed", wait(lambda: nav_status("path-stop","completed")))
        navigation({**action, "action_id":"backend-cancelled"})
        check("cancel_target_reaches_nav2", wait(lambda: nav_status("backend-cancelled","running")))
        navigation({"source_type":"edge","command":"stop"})  # the backend's cancel_navigation: no action_id
        check("platform_cancel_reports_goal_cancelled", wait(lambda: nav_status("backend-cancelled","cancelled"))
              and not nav_status("backend-cancelled","completed"))
        navigation({**action,"action_id":"backend-rejected","position":{"x":99.,"y":0.,"z":0.}})
        check("nav2_goal_rejection_is_reported", wait(lambda: nav_status("backend-rejected","failed")))
        navigation({**action,"action_id":"bad-frame","reference_frame":"other", "coordinate_frame":{"kind":"geodetic"}})
        check("geodetic_navigation_is_explicitly_rejected", wait(lambda: nav_status("bad-frame","failed")))
        count = len(goals)
        navigation({**action,"action_id":"sim-goto","source_type":"sim_tele"})
        time.sleep(.3)
        check("simulation_navigation_never_reaches_nav2", len(goals)==count)
        check("controller_removal_selects_no_op", request("controller-changed", source="edge")["status"]=="accepted")
        check("no_op_blocks_manual_motion", request("move_forward", {"linear_x":.2})["status"]=="denied")
        count = len(goals)
        navigation({**action,"action_id":"no-op-goto"})
        check("no_op_blocks_nav2_goal", wait(lambda: nav_status("no-op-goto","failed")) and len(goals)==count)
        check("remoteoperate_restores_operation", request("remoteoperate")["status"]=="accepted")
        services = node.get_service_names_and_types()
        service = next(name for name,_ in services if name.endswith("/mqtt_bridge_node/change_state"))
        lifecycle = node.create_client(ChangeState, service)
        def transition(value):
            req = ChangeState.Request()
            req.transition.id = value
            future = lifecycle.call_async(req)
            return wait(future.done, 8) and future.result().success
        request("move_forward", {"linear_x":.15})
        check("lifecycle_deactivate_stops_before_inactive", transition(Transition.TRANSITION_DEACTIVATE) and velocity[-1]==(0.,0.))
        check("inactive_driver_denies_actuation", request("move_forward", {"linear_x":.2})["status"]=="denied")
        check("lifecycle_reactivate", transition(Transition.TRANSITION_ACTIVATE))
        check("reactivated_driver_actuates_once", request("move_forward", {"linear_x":.15})["status"]=="accepted" and wait(lambda: velocity[-1][0]>.1))
        request("stop")
        check("one_camera_info_subscription_after_reactivate", info_pub.get_subscription_count()==1)
        check("single_sdk_health_owner", wait(lambda: any(l=="edge_health" and p.get("streams",{}).get("front_camera",{}).get("frames_captured",0)>0 for l,p in messages), 7))
        check("no_catalog_write_during_startup", not any(r[0]=="POST" and "/driver-schema" in r[1] for r in platform.requests))
        offers_before_refresh = sum(leaf=="webrtc-offer" for leaf,payload in messages)
        check("video_active_during_snapshot_refresh", request("start_video", {"recording":False})["status"]=="accepted" and
            wait(lambda: sum(leaf=="webrtc-offer" for leaf,payload in messages)>offers_before_refresh))
        changed = json.loads((config/"twin.json").read_text())
        changed["capabilities"]["sensors"][0]["id"]="refreshed_camera"
        temp=config/"twin.new"
        temp.write_text(json.dumps(changed))
        temp.replace(config/"twin.json")
        time.sleep(1.3)
        check("active_refresh_preserves_camera_identity", request("take_photo", {"sensor_id":"front_camera"})["status"]=="accepted")
        check("refresh_waits_for_deactivate_reactivate", transition(Transition.TRANSITION_DEACTIVATE) and transition(Transition.TRANSITION_ACTIVATE))
        time.sleep(.4)
        check("refreshed_camera_identity_applied", request("take_photo", {"sensor_id":"refreshed_camera"})["status"]=="accepted")
        check("old_camera_identity_rejected_after_refresh", request("take_photo", {"sensor_id":"front_camera"})["status"]=="rejected")
        (config/"twin.json").write_text("{")
        time.sleep(1.3)
        check("malformed_refresh_keeps_last_valid_snapshot", request("take_photo", {"sensor_id":"refreshed_camera"})["status"]=="accepted")
        check("refresh_does_not_duplicate_capture_subscription", image_pub.get_subscription_count()==1)
        request("move_forward", {"linear_x":.15})
        node.destroy_timer(info_timer)
        timers.remove(info_timer)
    except Exception:
        checks["harness_error"]={"passed":False,"detail":traceback.format_exc()}
        raise
    finally:
        os.killpg(bridge.pid, signal.SIGTERM)
        try:
            bridge.wait(timeout=15)
        except subprocess.TimeoutExpired:
            bridge.kill()
            bridge.wait()
        def group_exited():
            try:
                os.killpg(bridge.pid, 0)
                return False
            except ProcessLookupError:
                return True
        wait(group_exited, 10)
        time.sleep(.3)
        checks["shutdown_stops_with_valid_ros_context"]={"passed":bool(velocity) and velocity[-1]==(0.,0.) and "publisher\'s context is invalid" not in Path("/results/features-bridge.log").read_text()}
        checks["session_closed_on_shutdown"]={"passed":any(l=="telemetry" and p.get("type")=="telemetry_end" for l,p in messages)}
        for timer in timers:
            node.destroy_timer(timer)
        for sub in zenoh_subscriptions:
            sub.close()
        for sub in sensor_subscriptions:
            sub.cancel()
        cw.disconnect()
        for sub in subscriptions:
            node.destroy_subscription(sub)
        for server in servers:
            server.destroy()
        executor.shutdown(timeout_sec=3)
        node.destroy_node()
        rclpy.shutdown()
        platform.close()
        if zenoh_router:
            zenoh_router.close()
        log.close()
        Path("/results/features.json").write_text(json.dumps(checks, indent=2))
    failed = [name for name,value in checks.items() if not value["passed"]]
    assert not failed, failed


if __name__=="__main__":
    main()
