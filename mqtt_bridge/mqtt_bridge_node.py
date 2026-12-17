"""UGV Beast hardware adapter on Cyberwave SDK 0.7.4's ROS2 driver lifecycle."""
from __future__ import annotations

import asyncio
import math
import os
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import threading
import signal
import subprocess
import time
from typing import Any, Dict, Optional
from types import SimpleNamespace

import rclpy
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, CameraInfo, Imu, JointState, LaserScan
from std_msgs.msg import Float32
from std_srvs.srv import Trigger

from cyberwave.driver import (CallbackGroup, CommandOutcome, DriverOperationMode, TopicSpec)
from cyberwave.driver.interface.command_inbox import CommandInbox
from cyberwave.driver.ros2 import BaseROS2Driver, Ros2TopicSpec
from cyberwave.sensor.peer_close import close_budget_s
from cyberwave.twin.factory import create_twin
from cyberwave_geometry import Quaternion, Vector3, Transform, quaternion, transform

from .cyberwave_mqtt_adapter import CyberwaveAdapter
from .edge_driver_env import (load_twin_config, log_twin_config, resolve_broker_settings,
    apply_resolved_mqtt_to_environ, resolve_mqtt_topic_prefix, edge_sensor_enabled)
from .interface import declare_interface, ALIASES, export_registry
from .command_transport import TIMEOUT_ERRORS, RegistryMQTTBinding
from .mapping import Mapping
from .rest import bound_rest_requests
from .ros_topic_namespace import resolve_ros_namespace, resolve_ros_topic as _resolve_ros_topic_absolute
from .twin_resolver import TwinResolver
from .projections import (PosePublisher, finite, imu_payload, joint_sample, joint_targets,
    ros_stamp, scan_pointcloud, validate_battery)
from .battery import battery_payload_with_diagnostics
from .camera_info import CameraInfoReporter, calibration
from .health import camera_health
from .audio import AudioConfig, UGVMicrophone
from .speaker import SpeakerConfig, UGVSpeaker
from .plugins.internal_odometry import InternalOdometry
from .plugins.navigation_bridge import NavigationBridge
from .plugins.ros_camera import ROSCameraStreamer
from .plugins.camera_device_manager import (CameraDeviceManager, FormatValidationError,
    URDF_RGB_CAMERA_LINK, static_tf_command, decide_recovery, RECOVERY_NONE,
    RECOVERY_RESTART, RECOVERY_RECONFIGURE, RECOVERY_RERESOLVE)
from .plugins.ugv_beast_command_handler import CommandRegistry

SOURCE_TYPE_EDGE = "edge"
SOURCE_TYPE_TELE = "tele"


class MQTTBridgeNode(BaseROS2Driver):
    REGISTRY_ID = "waveshare/ugv-beast"
    DEFAULT_NODE_NAME = "mqtt_bridge_node"
    auto_register_interface = False
    TICK_RATE_HZ = 50.0
    RECONNECT_MAX_ATTEMPTS = 0  # SDK owns reconnects.

    def define_interface(self, iface):
        declare_interface(iface, self)

    def __init__(self, node_name="mqtt_bridge_node", manifest_path=None):
        # Keep ROS service paths; namespace hardware topics separately.
        os.environ.setdefault("CW_ROS2_NAMESPACE", "")
        super().__init__(node_name, manifest_path, auto_register_interface=False)
        self._configured_bridge = self._callbacks_registered = self._hardware_active = False
        self._closed = False
        self._device_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="ugv-camera-device")
        self._camera_device_lock = threading.RLock()
        self._camera_watchdog_future = None
        self._estop_active = False
        self._camera_alerted = False
        self._start_time = time.monotonic()
        self._twin_config = load_twin_config()
        self._edge_env = self._twin_config.env
        defaults = {
            "broker.host": "", "broker.port": 8883, "broker.username": "", "broker.password": "",
            "broker.use_cyberwave": True, "broker.use_paho_direct": False,
            "cyberwave_token": "", "topic_prefix": "", "ros_namespace": "", "robot_id": "robot_ugv_beast_v1",
            "mapping_file": "", "mapping_require_digital_twin": True, "mapping_reload_on_change": False,
            "ros2mqtt_rate_limit": float(os.getenv("MQTT_PUBLISH_RATE_LIMIT", "5")),
            "disable_all_upstream": False, "disable_edge_joint_updates": False, "mqtt_command_qos": 1,
            "debug_logs": self._edge_env.debug_logs_enabled, "prevent_duplicate_offers": True,
            "webrtc.auto_start": False, "webrtc.auto_start_delay_sec": 10.0, "webrtc.auto_start_retry_sec": 5.0,
            "webrtc.fps": 15.0, "webrtc.force_turn": False,
            "camera.pixel_format": "", "camera.image_width": 0, "camera.image_height": 0, "camera.fps": 0,
            "battery.max_age_s": 15.0, "pose.internal_fallback": False,
            "sensors.imu.enabled": False, "sensors.imu.rate_hz": 10.0, "sensors.imu.topic": "/imu/data_raw",
            "sensors.lidar.enabled": False, "sensors.lidar.rate_hz": 2.0, "sensors.lidar.topic": "/scan",
            "sensors.lidar.max_points": 720, "sensors.zenoh.enabled": False,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        if self.get_parameter("broker.use_paho_direct").value or not self.get_parameter("broker.use_cyberwave").value:
            raise ValueError("Direct paho has been retired. Use the Cyberwave SDK transport (broker.use_paho_direct=false).")
        token = self.get_parameter("cyberwave_token").value or self._edge_env.api_key
        settings = resolve_broker_settings(self._edge_env,
            host_param=self.get_parameter("broker.host").value, port_param=self.get_parameter("broker.port").value)
        apply_resolved_mqtt_to_environ(settings.host, settings.port, api_key=token, use_tls=settings.use_tls)
        self._set_topic_prefixes(resolve_mqtt_topic_prefix(
            mqtt_topic_prefix=self.get_parameter("topic_prefix").value or self._edge_env.mqtt_topic_prefix or None,
            environment=self._edge_env.environment or None))
        self._mqtt_adapter = CyberwaveAdapter(broker=settings.host, port=settings.port, api_token=token,
            base_url=self._edge_env.base_url or None, mqtt_use_tls=settings.use_tls,
            mqtt_username=self.get_parameter("broker.username").value or self._edge_env.mqtt_username or None,
            workspace_id=self._edge_env.workspace_id or None,
            topic_prefix=self.topic_prefix, auto_connect=False)
        self._cw = self._mqtt_adapter._cw
        bound_rest_requests(self._cw)
        self._twin_config = load_twin_config(client=self._cw, force=not bool(self._twin_config.twin))
        self._edge_env = self._twin_config.env
        self._internal_odom = None
        self._load_mapping()
        uuid = TwinResolver(edge_config=self._edge_env, mapping=self._mapping, logger=self.get_logger()).resolve()
        if not uuid:
            raise ValueError("An existing CYBERWAVE_TWIN_UUID or edge-core twin snapshot is required")
        if self._twin_config.twin.get("uuid") and self._twin_config.twin["uuid"] != uuid:
            raise ValueError("Twin snapshot UUID does not match the paired rover")
        self._mapping.twin_uuid = uuid
        self._twin = create_twin(self._cw, {**self._twin_config.twin, "uuid": uuid,
            "environment_uuid": self._twin_config.environment_uuid or ""})
        self._twin_prebound = True
        self._async_loop = self._start_driver_loop()
        self._disable_all_upstream = self.get_parameter("disable_all_upstream").value
        # Lidar/depth stay off on the rover unless twin metadata enables them (read at startup).
        self._lidar_enabled = edge_sensor_enabled(
            self._twin_config.metadata, "lidar", default=bool(self.get_parameter("sensors.lidar.enabled").value))
        self.get_logger().info(f"LiDAR streaming {'enabled' if self._lidar_enabled else 'disabled'} (twin metadata enable_lidar)")
        if edge_sensor_enabled(self._twin_config.metadata, "depth"):
            self.get_logger().warning(
                "enable_depth is set, but this driver has no depth pipeline yet; the depth camera stays off")
        self._disable_edge_joint_updates = self.get_parameter("disable_edge_joint_updates").value
        self._ros2mqtt_rate_hz = float(self.get_parameter("ros2mqtt_rate_limit").value)
        self._ros2mqtt_rate_interval = 1 / self._ros2mqtt_rate_hz if self._ros2mqtt_rate_hz > 0 else 0
        self._last_publish_time = {}
        self._ros_state_cache = {}
        self._last_battery_msg = None
        self._battery_acquired_at = None
        self._battery_wall_time = None
        self._joint_inbox = CommandInbox()
        self._joint_feedback_arrivals = {}
        self._command_registry = None
        self._navigation_bridge = None
        self._ros_streamer = None
        self._camera_manager = None
        self._camera_frame_bridge_proc = None
        self._webrtc_start_future = None
        self._webrtc_stop_event = None
        self._video_stopping = False
        self._video_stop_revision = 0
        self._video_start_revision = None
        self._video_closed = asyncio.Event()
        self._video_closed.set()
        self._auto_start_timer = None
        self._last_image_time = time.time()
        self._last_image_monotonic = time.monotonic()
        self._last_camera_check_time = 0
        self._usb_cam_available = False
        self._device_started = False
        self._apply_camera_param_overrides()
        self._tf_buffer = self._tf_listener = None
        self._pose_publisher = PosePublisher(self._cw.mqtt, uuid, rate_hz=self._ros2mqtt_rate_hz,
            anchor=self._twin_config.environment_settings.get("navigation"), to_nav_frame=self._pose_to_nav_frame)
        self._camera_reporter = None
        self._refresh_pending = None
        self._last_invalid_snapshot = None
        self._mapping_reload_pending = False
        self._mapping_mtime = Path(self._mapping.path).stat().st_mtime_ns
        self._sensor_publish_mqtt, self._sensor_publish_zenoh = True, False
        self._zenoh_failed = False
        self._audio = UGVMicrophone(self._audio_config(self._twin_config), self._cw.mqtt, uuid)
        # Started only by start_speaker, never on activate.
        self._speaker = UGVSpeaker(self._speaker_config(self._twin_config), self._cw.mqtt, uuid)
        self._speaker_stop_future = None
        self._audio_auto_start = True
        self._audio_start_future = self._audio_stop_future = None
        self._audio_retry_at = 0.0
        log_twin_config(self.get_logger(), self._twin_config)

    def configure(self):
        if self._configured_bridge:
            return
        self._configured_bridge = True
        self._command_registry = CommandRegistry(self)
        self._command_registry.set_mqtt_context(self._mqtt_adapter,
            f"{self.topic_prefix}cyberwave/twin/{self.twin_uuid}/command")
        self._navigation_bridge = NavigationBridge(self)
        self._pose_publisher.nav_enabled = bool(self.get_parameter("navigation.pose_topic").value)
        self._pose_publisher.nav_frame_id = self.get_parameter("navigation.frame_id").value or "map"
        for topic, cls in (("/ugv/battery_status", BatteryState), ("/voltage", Float32)):
            self._interface.add_publisher(
                TopicSpec(topic_slug="cyberwave/twin/{twin_uuid}/battery/status", payload_schema_ref="twin.battery.v1",
                          rate_hz=1.0), CallbackGroup(self._battery_from_ros),
                from_ros=Ros2TopicSpec(topic=self.resolve_ros_topic(topic), msg_type=cls,
                                      qos_profile=qos_profile_sensor_data),
                operation_modes=frozenset(DriverOperationMode))
        self._enable_sensor_publishers()
        self.create_service(Trigger, "~/reload_mapping", self._on_reload_mapping)
        self.create_service(Trigger, "~/start_video", self._on_start_video)
        self.create_service(Trigger, "~/stop_video", self._on_stop_video)

    def connect_to_device(self):
        if self._device_started:
            return
        if self._mapping_reload_pending:
            old_mapping = self._mapping
            try:
                self._load_mapping()
                self._mapping.twin_uuid = self.twin_uuid
                self._apply_camera_param_overrides()
                self._mapping_mtime = Path(self._mapping.path).stat().st_mtime_ns
                self._mapping_reload_pending = False
            except Exception:
                self._mapping = old_mapping
                raise
        if self._refresh_pending is not None:
            self._wait_camera_stream_stopped()
            if self._ros_streamer and self._ros_streamer.streamer:
                self._ros_streamer.streamer.close()
            self._ros_streamer = None
            if self._camera_reporter:
                self._camera_reporter.close()
                self._camera_reporter = None
            self._twin_config = self._refresh_pending
            self._refresh_pending = None
            self._mapping.configure_ugv_camera_schema(self._camera_schema(self._twin_config))
            self._apply_camera_param_overrides()
            self._pose_publisher = PosePublisher(self._cw.mqtt, self.twin_uuid,
                rate_hz=self._ros2mqtt_rate_hz, anchor=self._twin_config.environment_settings.get("navigation"),
                nav_enabled=bool(self.get_parameter("navigation.pose_topic").value),
                nav_frame_id=self.get_parameter("navigation.frame_id").value or "map", to_nav_frame=self._pose_to_nav_frame)
        self._device_started = True
        cfg = self._mapping.raw.get("camera", {})
        if cfg.get("managed_by_bridge"):
            cam = self._twin_config.camera
            self._camera_manager = CameraDeviceManager(cfg, log=self.get_logger(),
                namespace=self._resolve_ros_namespace(), camera_name=cam.sensor_id,
                frame_id=cam.frame_id, video_device=cam.video_device)
            self._camera_manager.start(*self._default_camera_format())
            self._start_camera_frame_bridge()
            self._usb_cam_available = True

    def register_callbacks(self):
        if self._callbacks_registered:
            return
        self._callbacks_registered = True
        from tf2_ros import Buffer, TransformListener
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)
        self._joint_command_pub = self.create_publisher(JointState, self.resolve_ros_topic("/ugv/joint_states"), 10)
        for topic in ("/joint_states", "/ugv/joint_states"):
            resolved = self.resolve_ros_topic(topic)
            self.create_subscription(JointState, resolved,
                lambda msg, topic=resolved: self._on_joint_feedback(msg, topic), qos_profile_sensor_data)
        self.create_subscription(Odometry, self.resolve_ros_topic("/odom"), self._on_odometry, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.resolve_ros_topic("/camera_info"), self._on_camera_info, qos_profile_sensor_data)
        if self._lidar_enabled:
            self.create_subscription(LaserScan, self.resolve_ros_topic(self.get_parameter("sensors.lidar.topic").value),
                                     self._on_scan, qos_profile_sensor_data)
        self.create_timer(1.0, self._maintenance)

    def activate(self):
        self._hardware_active = True
        self._audio.config = self._audio_config(self._twin_config)
        self._speaker.config = self._speaker_config(self._twin_config)
        self._audio_auto_start = True
        self._audio_retry_at = 0.0
        self._maybe_start_audio()
        self._ensure_ros_streamer()
        if self.get_parameter("webrtc.auto_start").value and self._auto_start_timer is None:
            self._auto_start_timer = self.create_timer(
                max(.01, float(self.get_parameter("webrtc.auto_start_delay_sec").value)), self._maybe_auto_start_webrtc)

    def deactivate(self):
        self._stop_hardware()
        self._hardware_active = False
        self.stop_camera_stream()
        if getattr(self, "_audio", None):
            self._audio_stop_future = asyncio.run_coroutine_threadsafe(self._audio.stop(), self._async_loop)
        if getattr(self, "_speaker", None):
            self._speaker_stop_future = asyncio.run_coroutine_threadsafe(self._speaker.stop(), self._async_loop)
        with self._camera_device_lock:
            if self._camera_manager:
                self._camera_manager.stop()
        self._device_started = False

    def _stop_hardware(self):
        self._joint_inbox.reset()
        if self._command_registry:
            actuation = self._command_registry._handlers["actuation"]
            actuation.handle({"command": "stop"})
            actuation._locomotion_stop.cancel()
            servo = self._command_registry._handlers.get("camera_servo")
            if servo and servo._interpolation_timer:
                servo._interpolation_timer.cancel()
        if self._navigation_bridge:
            self._navigation_bridge.stop_all()

    async def on_exit_operation(self):
        self._stop_hardware()

    async def _on_stop_cmd(self, envelope, ctx=None):
        if envelope.get("source_type") != "tele":
            return CommandOutcome.denied("Physical commands require source_type=tele")
        self._stop_hardware()
        # Key-up stop must preserve operation mode and video.
        return CommandOutcome.accept()

    async def _on_remoteoperate_cmd(self, envelope, ctx=None):
        if envelope.get("source_type") != "tele":
            return CommandOutcome.denied("remoteoperate requires source_type=tele")
        await super()._on_remoteoperate_cmd(envelope)
        return CommandOutcome.accept()

    async def _on_teleoperate_cmd(self, envelope, ctx=None):
        if envelope.get("source_type") != "tele":
            return CommandOutcome.denied("teleoperate requires source_type=tele")
        await super()._on_teleoperate_cmd(envelope)
        return CommandOutcome.accept()

    async def _on_controller_changed_cmd(self, envelope, ctx=None):
        if envelope.get("source_type") != "edge":
            return CommandOutcome.denied("controller-changed requires the backend edge channel")
        await super()._on_controller_changed_cmd(envelope)
        return CommandOutcome.accept()

    async def on_robot_command(self, envelope, ctx=None):
        if not isinstance(envelope, dict) or envelope.get("source_type") != "tele":
            return CommandOutcome.denied("Physical commands require source_type=tele")
        name = envelope.get("command")
        data = envelope.get("data", {})
        if not isinstance(data, dict):
            return CommandOutcome.rejected("data must be an object")
        if not self._hardware_active:
            return CommandOutcome.denied("ROS lifecycle is inactive")
        effective_name = data.get("command") if name == "actuation" else name
        allowed_idle = {"status_query", "get_status", "stop", "take_photo", "battery_check", "start_video", "stop_video", "start_audio", "stop_audio",
                        "start_speaker", "stop_speaker", "set_volume", "set_camera_format", "estop"}
        if getattr(self, "_estop_active", False) and effective_name not in allowed_idle:
            return CommandOutcome.denied("Emergency stop is active")
        if self.operation_mode == DriverOperationMode.NO_OP and effective_name not in allowed_idle:
            return CommandOutcome.denied("Driver is NO_OP; assign a controller or send remoteoperate first")
        if name == "oled_ctrl" and not self.count_subscribers(self.resolve_ros_topic("/ugv/oled_ctrl")):
            return CommandOutcome.rejected("No OLED hardware consumer is installed")
        try:
            if name in ("start_audio", "stop_audio"):
                if name == "start_audio" and self._disable_all_upstream:
                    return CommandOutcome.denied("Upstream streaming is disabled (disable_all_upstream)")
                self._audio_auto_start = name == "start_audio"
                await self._audio.command(name)
                return CommandOutcome.accept()
            if name in ("start_speaker", "stop_speaker", "set_volume"):
                try:
                    await self._speaker.command(name, data)
                except (TypeError, ValueError) as exc:
                    return CommandOutcome.rejected(str(exc))
                return CommandOutcome.accept()
            if name == "actuation":
                handler, payload = "actuation", data
            elif name == "get_status":
                handler, payload = name, data
            elif name in ALIASES or name in ("move_forward", "move_backward", "turn_left", "turn_right", "locomotion_velocity"):
                handler, payload = "actuation", envelope
            elif name == "status_query":
                handler, payload = "get_status", data
            else:
                handler, payload = name, data
            if effective_name in ("start_video", "set_camera_format"):
                success = await asyncio.to_thread(self._command_registry.handle_command, handler, payload)
            else:
                success = self._command_registry.handle_command(handler, payload)
        except TIMEOUT_ERRORS:
            return CommandOutcome.timed_out("Hardware operation timed out")
        except Exception as exc:
            self.get_logger().error(f"Command {name} failed ({type(exc).__name__})")
            return CommandOutcome.rejected("Hardware operation failed")
        if success:
            return CommandOutcome.accept()
        if effective_name == "start_video":
            if self._disable_all_upstream:
                return CommandOutcome.denied("Upstream streaming is disabled (disable_all_upstream)")
            if getattr(self, "_camera_busy", False):
                return CommandOutcome.rejected("Camera busy (recovery or format change in progress); retry shortly")
        return CommandOutcome.rejected("Invalid or unsupported hardware request")

    async def on_navigation_command(self, envelope):
        if self._navigation_bridge and isinstance(envelope, dict):
            halt = envelope.get("command") in ("stop", "pause")
            reason = None
            if not self._hardware_active:
                reason = "ROS lifecycle is inactive"
            elif self._estop_active:
                reason = "Emergency stop is active"
            elif self.operation_mode == DriverOperationMode.NO_OP:
                reason = "Driver is NO_OP; assign a controller first"
            if reason and not halt:
                self._navigation_bridge._publish_nav_status(self.twin_uuid, envelope.get("action_id", ""), "failed", reason)
                return
            try:
                self._navigation_bridge._handle_navigation_command(self.twin_uuid, envelope)
            except (ValueError, TypeError, OverflowError):
                if isinstance(envelope, dict) and envelope.get("action_id"):
                    self._navigation_bridge._publish_nav_status(self.twin_uuid, envelope["action_id"], "failed", "Invalid navigation coordinates")

    def on_joint_command(self, envelope):
        if not self._hardware_active or self._estop_active or self.operation_mode == DriverOperationMode.NO_OP:
            return
        targets = joint_targets(envelope, self._mapping)
        # Stock UART accepts position targets only for pan/tilt.
        servo = self._command_registry._handlers.get("camera_servo")
        supported = {servo._PAN_JOINT, servo._TILT_JOINT} if servo else set()
        targets = {name: value for name, value in targets.items() if name in supported}
        stamp = envelope.get("timestamp", envelope.get("ts"))
        if stamp is not None and not finite(stamp):
            return
        if targets:
            self._joint_inbox.submit(targets, timestamp=stamp)

    def tick(self):
        binding = getattr(self, "_mqtt_binding", None)
        if binding and binding.poll_connection() is False:
            self._stop_hardware()
        targets = self._joint_inbox.drain()
        if targets and self._hardware_active and not self._estop_active and self.operation_mode != DriverOperationMode.NO_OP:
            servo = self._command_registry._handlers["camera_servo"]
            servo.handle({key: targets[name] for key, name in (("pan", servo._PAN_JOINT), ("tilt", servo._TILT_JOINT)) if name in targets})

    async def _wire_interface_from_registry(self):
        self._mqtt_binding = RegistryMQTTBinding(self._cw.mqtt, self.twin_uuid,
            loop=asyncio.get_running_loop(), qos=int(self.get_parameter("mqtt_command_qos").value))
        self._mqtt_binding.wire(self._interface, self.operation_mode)
        await self._wire_zenoh_from_registry()

    async def _unwire_interface_from_registry(self):
        binding = getattr(self, "_mqtt_binding", None)
        if binding:
            binding.close()
        await super()._unwire_interface_from_registry()

    def get_driver_manifest(self, *, compiled=False):
        if compiled:
            raise ValueError("Driver manifests are compiled by the backend")
        return export_registry(self._interface)

    def _on_joint_feedback(self, msg, topic):
        if msg.header.frame_id == "tele":
            return
        self._ros_state_cache[topic] = msg
        now = time.monotonic()
        primary = self.resolve_ros_topic("/joint_states")
        if topic != primary and now - self._joint_feedback_arrivals.get(primary, -math.inf) < 2:
            return
        self._joint_feedback_arrivals[topic] = now
        if self._internal_odom:
            self._internal_odom.update(msg)
        if self._disable_all_upstream or self._disable_edge_joint_updates or not self._mapping.should_publish_topic("joint"):
            return
        if now - self._last_publish_time.get("joints", -math.inf) < self._ros2mqtt_rate_interval:
            return
        self._last_publish_time["joints"] = now
        servo = self._command_registry._handlers.get("camera_servo") if self._command_registry else None
        positions, velocities, efforts = joint_sample(msg, self._mapping, servo)
        if positions:
            self._cw.mqtt.update_joints_state(self.twin_uuid, positions, velocities=velocities,
                efforts=efforts, timestamp=time.time(), source_type="edge",
                source_subtype="ros_feedback_with_servo_estimates" if servo else "ros_feedback")
        self._touch_edge_health()
        if self._internal_odom and self.get_parameter("pose.internal_fallback").value:
            pose = self._internal_odom.get_pose()
            self._pose_publisher.publish(SimpleNamespace(position=SimpleNamespace(x=pose["x"], y=pose["y"], z=0.),
                orientation=quaternion.from_yaw(pose["theta"])),
                authority="internal", frame_id="wheel_odom", stamp=ros_stamp(msg.header))

    def _pose_to_nav_frame(self, pose, frame_id, stamp):
        if self._tf_buffer is None:
            return None
        try:
            from rclpy.time import Time
            tf = self._tf_buffer.lookup_transform(self._pose_publisher.nav_frame_id, frame_id,
                Time(seconds=stamp if stamp is not None else 0.))
            parent = Transform(translation=Vector3(**{k: getattr(tf.transform.translation, k) for k in "xyz"}),
                rotation=Quaternion(**{k: getattr(tf.transform.rotation, k) for k in "wxyz"}))
            child = Transform(translation=Vector3(**{k: getattr(pose.position, k) for k in "xyz"}),
                rotation=Quaternion(**{k: getattr(pose.orientation, k) for k in "wxyz"}))
            result = transform.compose(parent, child)
            return SimpleNamespace(position=result.translation, orientation=result.rotation)
        except Exception:
            return None  # Never relabel an untransformed pose.

    def _on_odometry(self, msg):
        self._ros_state_cache[self.resolve_ros_topic("/odom")] = msg
        if not self._disable_all_upstream and self._mapping.should_publish_topic("pose"):
            self._pose_publisher.publish(msg.pose.pose, authority="odometry", frame_id=msg.header.frame_id,
                                         stamp=ros_stamp(msg.header))

    def publish_servo_state(self, servo):
        msg = JointState()
        msg.name = [servo._PAN_JOINT, servo._TILT_JOINT]
        msg.position = [servo._pan_position, servo._tilt_position]
        positions, _, _ = joint_sample(msg, self._mapping)
        if not self._disable_all_upstream and not self._disable_edge_joint_updates:
            self._cw.mqtt.update_joints_state(self.twin_uuid, positions, source_type="edge", timestamp=time.time(),
                                             source_subtype="commanded_servo_estimate")

    def _battery_from_ros(self, msg):
        self._last_battery_msg = msg
        self._battery_acquired_at, self._battery_wall_time = time.monotonic(), time.time()
        topic = "/ugv/battery_status" if hasattr(msg, "percentage") else "/voltage"
        self._ros_state_cache[self.resolve_ros_topic(topic)] = msg
        return self._battery_payload()

    def _battery_payload(self):
        if self._disable_all_upstream or self._battery_acquired_at is None:
            return None
        if time.monotonic() - self._battery_acquired_at > float(self.get_parameter("battery.max_age_s").value):
            return None
        payload = battery_payload_with_diagnostics(self, self._last_battery_msg)
        if payload:
            payload["timestamp"] = self._battery_wall_time
            return validate_battery(payload)
        return None

    def _publish_battery_status(self):
        payload = self._battery_payload()
        if payload is None:
            return False
        return self.publish(f"{self.topic_prefix}cyberwave/twin/{self.twin_uuid}/battery/status", payload)

    def _on_camera_info(self, msg):
        cam = self._twin_config.camera
        track = self._ros_streamer.streamer if self._ros_streamer else None
        if not cam.sensor or not track or not track.has_frames():
            return
        if self._camera_reporter is None:
            self._camera_reporter = CameraInfoReporter(self._cw, self.twin_uuid, cam.sensor.name, logger=self.get_logger())
        # Calibrate capture dimensions, not the adapted video.
        self._camera_reporter.observe(calibration(msg, frame_id=cam.frame_id,
            dimensions=(track.actual_width, track.actual_height)))

    def _imu_from_ros(self, msg, sensor_id):
        topic = self.resolve_ros_topic(self.get_parameter("sensors.imu.topic").value)
        self._ros_state_cache[topic] = msg
        return None if self._disable_all_upstream else imu_payload(msg, sensor_id)

    def _enable_sensor_publishers(self):
        from cyberwave.data import is_mqtt_publish_enabled, is_zenoh_publish_enabled
        self._sensor_publish_mqtt = is_mqtt_publish_enabled()
        self._sensor_publish_zenoh = bool(self.get_parameter("sensors.zenoh.enabled").value) and is_zenoh_publish_enabled()
        if not self._sensor_publish_mqtt and not self._sensor_publish_zenoh and (
                self.get_parameter("sensors.imu.enabled").value or self._lidar_enabled):
            raise ValueError("zenoh_only requires sensors.zenoh.enabled=true and cyberwave[zenoh]")
        if self.get_parameter("sensors.imu.enabled").value:
            sensor = next((s for s in self._twin_config.sensors if s.type == "imu"), None)
            if not sensor:
                raise ValueError("IMU export requires a declared capabilities.sensors IMU")
            rate = float(self.get_parameter("sensors.imu.rate_hz").value)
            if not finite(rate) or not 0 < rate <= 100:
                raise ValueError("IMU publish rate must be in (0, 100] Hz")
            self._interface.add_publisher(TopicSpec(topic_slug="cyberwave/twin/{twin_uuid}/imu", payload_schema_ref="source_type.envelope.v1",
                rate_hz=rate, enable_mqtt=self._sensor_publish_mqtt, enable_zenoh=self._sensor_publish_zenoh, zenoh_channel="imu"),
                CallbackGroup(lambda msg: self._imu_from_ros(msg, sensor.id)),
                from_ros=Ros2TopicSpec(topic=self.resolve_ros_topic(self.get_parameter("sensors.imu.topic").value),
                    msg_type=Imu, qos_profile=qos_profile_sensor_data), operation_modes=frozenset(DriverOperationMode))
        if self._lidar_enabled:
            rate = float(self.get_parameter("sensors.lidar.rate_hz").value)
            count = int(self.get_parameter("sensors.lidar.max_points").value)
            if not finite(rate) or not 0 < rate <= 20 or not 1 <= count <= 4096:
                raise ValueError("LiDAR rate must be (0,20] Hz and max_points in [1,4096]")
            self._interface.add_publisher(TopicSpec(topic_slug="cyberwave/twin/{twin_uuid}/pointcloud",
                payload_schema_ref="PointCloudPayload", enable_mqtt=self._sensor_publish_mqtt,
                enable_zenoh=self._sensor_publish_zenoh, zenoh_channel="pointcloud", wire_format="ndarray"),
                CallbackGroup(), operation_modes=frozenset(DriverOperationMode))

    def _on_scan(self, msg):
        if self._disable_all_upstream:
            return
        now = time.monotonic()
        rate = float(self.get_parameter("sensors.lidar.rate_hz").value)
        if rate <= 0 or now - self._last_publish_time.get("scan", -math.inf) < 1 / rate:
            return
        sensor = next((s for s in self._twin_config.sensors if s.type in ("lidar_3d", "lidar2d", "lidar_2d")), None)
        if not sensor:
            return
        self._last_publish_time["scan"] = now
        cloud = scan_pointcloud(msg, max_points=max(1, int(self.get_parameter("sensors.lidar.max_points").value)))
        if self._sensor_publish_mqtt:
            self._cw.mqtt.publish_pointcloud(self.twin_uuid, cloud, timestamp=time.time(), sensor_id=sensor.id)
        if self._sensor_publish_zenoh:
            try:
                self._cw.data_bus_for(self.twin_uuid, sensor_name=sensor.name).publish("pointcloud", cloud,
                    metadata={"frame_id": msg.header.frame_id, "units": "m"})
                self._zenoh_failed = False
            except Exception as exc:
                if not self._zenoh_failed:
                    self.get_logger().warning(f"Optional Zenoh pointcloud unavailable ({type(exc).__name__})")
                self._zenoh_failed = True

    def edge_health_extras(self):
        streams = camera_health(self._ros_streamer, self._twin_config.camera.sensor_id)
        # Only a microphone meant to be running can be reported stale.
        if (getattr(self, "_audio", None) and getattr(self, "_audio_auto_start", False)
                and not getattr(self, "_disable_all_upstream", False)):
            streams.update(self._audio.health())
        if getattr(self, "_speaker", None):
            streams.update(self._speaker.health())
        healthy = sum(bool(s["is_healthy"]) for s in streams.values())
        return {"streams": streams, "stream_count": len(streams), "healthy_streams": healthy,
                "mqtt_connected": bool(self._cw.mqtt.connected), "operation_mode": self.operation_mode.value}

    def _camera_watchdog(self):
        with self._camera_device_lock:
            if self._hardware_active:
                self._check_camera_status()

    def _maintenance(self):
        self._maybe_start_audio()
        if self._ros_streamer and time.monotonic() - self._start_time > 15:
            track = self._ros_streamer.streamer
            fresh = bool(track and track.has_frames())
            from cyberwave.driver.cloud.alerts import AlertCode, create_camera_failure_alert
            # A deactivated driver stopped the camera on purpose.
            if not fresh and not self._camera_alerted and self._hardware_active:
                self._alert_manager.raise_alert(create_camera_failure_alert(
                    component="camera", camera_id=self._twin_config.camera.sensor_id or "undeclared",
                    reason="No fresh ROS capture frames"))
                self._camera_alerted = True
            elif fresh and self._camera_alerted:
                self._alert_manager.resolve_alert("camera", AlertCode.CAMERA_FAILURE, "ROS capture resumed")
                self._camera_alerted = False
        if self._usb_cam_available and self._hardware_active:
            if self._camera_watchdog_future is None or self._camera_watchdog_future.done():
                self._camera_watchdog_future = self._device_worker.submit(self._camera_watchdog)
        if not self.get_parameter("mapping_reload_on_change").value:
            return
        try:
            if Path(self._mapping.path).stat().st_mtime_ns != self._mapping_mtime:
                self._mapping_reload_pending = True
        except OSError:
            pass
        candidate = load_twin_config()
        if candidate is self._twin_config:
            return
        if (not candidate.twin or candidate.twin_uuid != self.twin_uuid
                or "unreadable" in candidate.source_files.values()):
            if candidate is not self._last_invalid_snapshot:
                self.get_logger().warning("Ignoring invalid or mismatched refreshed twin snapshot")
            self._last_invalid_snapshot = candidate
            return
        if (candidate.camera != self._twin_config.camera or
                self._audio_config(candidate) != self._audio_config(self._twin_config) or
                self._speaker_config(candidate) != self._speaker_config(self._twin_config) or
                candidate.twin.get("universal_schema") != self._twin_config.twin.get("universal_schema") or
                candidate.environment_settings != self._twin_config.environment_settings):
            self._refresh_pending = candidate
            return
        self._twin_config = candidate

    def _on_reload_mapping(self, request, response):
        if self._hardware_active:
            response.success, response.message = False, "Deactivate the driver before changing calibration or camera identity"
        else:
            old = self._mapping
            try:
                self._load_mapping()
                self._mapping.twin_uuid = self.twin_uuid
                self._apply_camera_param_overrides()
                response.success, response.message = True, "Mapping reloaded"
            except Exception as exc:
                self._mapping = old
                response.success, response.message = False, str(exc)
        return response

    def _on_start_video(self, request, response):
        response.success = bool(self.start_camera_stream())
        if response.success:
            response.message = "Video start scheduled"
        elif self._disable_all_upstream:
            response.message = "Upstream streaming is disabled (disable_all_upstream)"
        elif getattr(self, "_camera_busy", False):
            response.message = "Camera busy (recovery or format change in progress); retry shortly"
        else:
            response.message = "Video not started (driver inactive or stream stopping)"
        return response

    def _on_stop_video(self, request, response):
        self.stop_camera_stream()
        response.success, response.message = True, "Video stop scheduled"
        return response

    def publish(self, topic, message, qos=0, *, properties=None):
        if self._disable_all_upstream:
            return False
        return self._mqtt_adapter.publish(topic, message, qos, properties=properties)

    def subscribe(self, topic, callback, qos=0, *, subscriber_key=None, no_local=False):
        return self._cw.mqtt.subscribe(topic, callback, qos=qos, subscriber_key=subscriber_key, no_local=no_local)

    def _ensure_ros_streamer(self):
        if self._ros_streamer:
            self._ros_streamer.initialize_track()
            return True
        from .edge_driver_env import resolve_ice_servers
        try:
            if not self._twin_config.camera.sensor_id:
                self.get_logger().warning("No RGB sensor in capabilities.sensors; recording and snapshots are unavailable")
            self._ros_streamer = ROSCameraStreamer(node=self, client=self._cw.mqtt, twin_uuid=self.twin_uuid,
                camera_name=self._twin_config.camera.sensor_id, fps=self.get_parameter("webrtc.fps").value,
                time_reference=None, turn_servers=resolve_ice_servers(),
                force_relay=bool(self.get_parameter("webrtc.force_turn").value), enable_health_check=False)
            self._ros_streamer.initialize_track()
            return True
        except Exception as exc:
            self.get_logger().error(f"Camera initialization failed ({type(exc).__name__}): {exc}")
            return False

    def _maybe_auto_start_webrtc(self):
        if self._auto_start_timer is None:
            return
        revision = self._video_stop_revision
        self._auto_start_timer.cancel()
        self._auto_start_timer = None
        if (not self.start_camera_stream() and self._hardware_active and not self._disable_all_upstream
                and revision == self._video_stop_revision):
            self._auto_start_timer = self.create_timer(
                max(.01, float(self.get_parameter("webrtc.auto_start_retry_sec").value)), self._maybe_auto_start_webrtc)

    def start_camera_stream(self, recording=True, fps=None, pixel_format=None, width=None, height=None):
        # Non-blocking: also called on the ROS executor thread, which must not wait.
        self._camera_busy = not self._camera_device_lock.acquire(blocking=False)
        if self._camera_busy:
            return False
        try:
            if not self._hardware_active or self._disable_all_upstream or getattr(self, "_video_stopping", False):
                return False
            revision = self._video_stop_revision
            if any(value is not None for value in (pixel_format, width, height)):
                if self.set_camera_format(pixel_format=pixel_format, width=width, height=height, fps=fps,
                                          recording=recording).get("status") == "error":
                    return False
            if not self._ensure_ros_streamer():
                return False
            if revision != self._video_stop_revision:
                return False
            if self._webrtc_start_future and not self._webrtc_start_future.done():
                return self._video_start_revision == revision
            self._ros_streamer._should_record = recording and bool(self._twin_config.camera.sensor_id)
            if fps is not None:
                self._ros_streamer.fps = fps
                if self._ros_streamer.streamer:
                    self._ros_streamer.streamer.set_quality(fps=fps)
            self._webrtc_stop_event = asyncio.Event()
            self._video_closed = asyncio.Event()
            streamer, closed = self._ros_streamer, self._video_closed
            async def run_video():
                try:
                    if revision != self._video_stop_revision:
                        return
                    await streamer.run_with_auto_reconnect(
                        stop_event=self._webrtc_stop_event, subscribe_to_commands=False)
                finally:
                    self._video_stopping = True
                    # Cancel pending capture/signaling before it emits a late offer.
                    try:
                        await streamer.stop()
                    finally:
                        # SDK stop closes capture; recreate it for photos and health.
                        if self._hardware_active and not self._closed and self._ros_streamer is streamer:
                            streamer.initialize_track()
                        closed.set()
                        self._video_stopping = False
            self._video_start_revision = revision
            self._webrtc_start_future = asyncio.run_coroutine_threadsafe(run_video(), self._async_loop)
            return True
        finally:
            self._camera_device_lock.release()

    def stop_camera_stream(self, *, preserve_request=False):
        if not preserve_request:
            self._video_stop_revision += 1
            if self._auto_start_timer:
                self._auto_start_timer.cancel()
                self._auto_start_timer = None
        event = self._webrtc_stop_event
        if event:
            self._async_loop.call_soon_threadsafe(event.set)
        future = getattr(self, "_webrtc_start_future", None)
        if future and not future.done():
            self._video_stopping = True
            future.cancel()
        elif not event and self._ros_streamer:
            asyncio.run_coroutine_threadsafe(self._ros_streamer.stop(), self._async_loop)

    def _wait_camera_stream_stopped(self):
        if not self._video_stopping:
            return
        # A cancelled concurrent future does not mean peer teardown has finished.
        async def wait_closed():
            await asyncio.wait_for(self._video_closed.wait(), timeout=close_budget_s())
        waiter = asyncio.run_coroutine_threadsafe(wait_closed(), self._async_loop)
        try:
            waiter.result(timeout=close_budget_s() + 1)
        finally:
            if not waiter.done():
                waiter.cancel()

    async def _run_shutdown(self):
        # The SDK awaits this unguarded before flushing alerts and disconnecting: never raise.
        try:
            self._stop_hardware()
            self._hardware_active = False
            await self._audio.stop()
            await self._speaker.stop()
            self.stop_camera_stream()
            if self._video_stopping:
                await asyncio.wait_for(self._video_closed.wait(), timeout=close_budget_s())
            elif self._ros_streamer:
                await self._ros_streamer.stop()
        except Exception as exc:
            self.get_logger().warning(f"Stream teardown did not finish ({type(exc).__name__})")
        finally:
            self.shutdown()

    def shutdown(self):
        if self._closed:
            return
        self.request_shutdown()
        self._closed = True
        self._hardware_active = False
        # A stuck audio stop must not skip the cleanup below.
        try:
            if self._audio.active or (self._audio_start_future and not self._audio_start_future.done()):
                future = asyncio.run_coroutine_threadsafe(self._audio.stop(), self._async_loop)
                if threading.current_thread() is not self._driver_loop_thread:
                    future.result(timeout=10)
            elif self._audio_stop_future and not self._audio_stop_future.done():
                if threading.current_thread() is not self._driver_loop_thread:
                    self._audio_stop_future.result(timeout=10)
        except Exception as exc:
            self.get_logger().warning(f"Microphone stop did not finish during shutdown ({type(exc).__name__})")
        try:
            if self._speaker.active or (self._speaker_stop_future and not self._speaker_stop_future.done()):
                future = asyncio.run_coroutine_threadsafe(self._speaker.stop(), self._async_loop)
                if threading.current_thread() is not self._driver_loop_thread:
                    future.result(timeout=10)
        except Exception as exc:
            self.get_logger().warning(f"Speaker stop did not finish during shutdown ({type(exc).__name__})")
        self._device_worker.shutdown(wait=True, cancel_futures=True)
        self._stop_hardware()
        if self._camera_reporter:
            self._camera_reporter.close()
        if self._ros_streamer and self._ros_streamer.streamer:
            self._ros_streamer.streamer.close()
        if self._camera_manager:
            self._camera_manager.stop()
        if self._tf_listener:
            self._tf_listener.unregister()
        if self._camera_frame_bridge_proc:
            self._camera_frame_bridge_proc.terminate()
            try:
                self._camera_frame_bridge_proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self._camera_frame_bridge_proc.kill()
                self._camera_frame_bridge_proc.wait()
        super().shutdown()

    def _audio_config(self, snapshot):
        """The twin's microphone settings, or a disabled microphone when they are invalid."""
        try:
            config = AudioConfig.from_snapshot(snapshot)
        except (TypeError, ValueError) as exc:
            if str(exc) != getattr(self, "_audio_config_error", None):
                self.get_logger().warning(f"Microphone disabled: {exc}")
            self._audio_config_error = str(exc)
            return AudioConfig()
        self._audio_config_error = None
        return config

    def _speaker_config(self, snapshot):
        """The twin's speaker settings, or a disabled speaker when they are invalid."""
        try:
            config = SpeakerConfig.from_snapshot(snapshot)
        except (TypeError, ValueError) as exc:
            if str(exc) != getattr(self, "_speaker_config_error", None):
                self.get_logger().warning(f"Speaker disabled: {exc}")
            self._speaker_config_error = str(exc)
            return SpeakerConfig()
        self._speaker_config_error = None
        return config

    def _maybe_start_audio(self):
        # disable_all_upstream also silences the microphone.
        if (self._closed or self._disable_all_upstream or not self._hardware_active
                or not self._audio_auto_start or not self._audio.config.enabled
                or self._audio.active or time.monotonic() < self._audio_retry_at
                or (self._audio_start_future and not self._audio_start_future.done())
                or (self._audio_stop_future and not self._audio_stop_future.done())):
            return
        self._audio_retry_at = time.monotonic() + 15
        self._audio_start_future = asyncio.run_coroutine_threadsafe(self._start_audio(), self._async_loop)

    async def _start_audio(self):
        if not self._closed and self._hardware_active and self._audio_auto_start:
            try:
                await self._audio.start()
            except Exception as exc:
                self.get_logger().warning(f"Microphone unavailable; retrying in 15 seconds ({type(exc).__name__})")

    def run(self):
        try:
            super().run()
        finally:
            self.shutdown()
            self.destroy_node()
            if self._driver_loop and self._driver_loop.is_running():
                self._driver_loop.call_soon_threadsafe(self._driver_loop.stop)
            if self._driver_loop_thread:
                self._driver_loop_thread.join(timeout=3)

    def _start_edge_health(self):
        if not self._disable_all_upstream:
            super()._start_edge_health()

    def _start_driver_telemetry_session(self):
        if not self._disable_all_upstream:
            super()._start_driver_telemetry_session()

    def _publish_driver_telemetry_payload(self, payload):
        if not getattr(self, "_disable_all_upstream", False):
            super()._publish_driver_telemetry_payload(payload)

    def request_shutdown(self):
        # Wake the SDK asyncio loop from the ROS thread.
        self._stop_hardware()
        self._hardware_active = False
        loop = getattr(self, "_driver_loop", None)
        if loop and loop.is_running():
            loop.call_soon_threadsafe(super().request_shutdown)
        else:
            super().request_shutdown()

    def _set_topic_prefixes(self, prefix: str) -> None:
        """Set ``topic_prefix`` and ``ros_prefix`` together for ``{prefix}cyberwave/...``."""
        self.topic_prefix = prefix
        self.ros_prefix = self.topic_prefix
        example_topic = f"{self.topic_prefix}cyberwave/twin/<uuid>/command"
        self.get_logger().info(
            f"MQTT topic prefix: '{self.topic_prefix}' "
            f"(ros_prefix='{self.ros_prefix}', example: {example_topic})"
        )

    def _resolve_ros_namespace(self) -> str:
        """Resolve the per-robot ROS namespace (explicit ros_namespace param, else ugv_beast_<first6 of twin uuid> from CYBERWAVE_TWIN_UUID; empty -> global)."""
        try:
            configured = str(self.get_parameter("ros_namespace").value or "")
        except Exception:
            configured = ""
        # Mirror master_beast.launch.py precedence so bridge and hardware nodes agree:
        # explicit ros_namespace param > CYBERWAVE_ROS_NAMESPACE env > derived from CYBERWAVE_TWIN_UUID
        override = os.getenv("CYBERWAVE_ROS_NAMESPACE", "").strip().strip("/")
        twin_uuid = os.getenv("CYBERWAVE_TWIN_UUID", "") or getattr(getattr(self, "_mapping", None), "twin_uuid", "")
        return resolve_ros_namespace(
            configured_namespace=configured or override,
            twin_uuid=twin_uuid or None,
        )

    def resolve_ros_topic(self, topic_name: str) -> str:
        """Return a fully-qualified ABSOLUTE topic in the per-robot namespace. Must stay ABSOLUTE: this bridge runs in the global namespace while hardware nodes run under <ns>, so a relative name would resolve to /topic and never reach the driver."""
        return _resolve_ros_topic_absolute(topic_name, self._resolve_ros_namespace())

    def _load_mapping(self) -> None:
        # Prefer explicit mapping_file param, otherwise robot_id -> default file
        mapping_file = self.get_parameter("mapping_file").value or ""
        robot_id = self.get_parameter("robot_id").value or ""
        pkg_share = get_package_share_directory("mqtt_bridge")
        mappings_dir = os.path.join(pkg_share, "config", "mappings")

        if mapping_file:
            path = mapping_file
        elif robot_id:
            path = os.path.join(mappings_dir, f"{robot_id}.yaml")
        else:
            path = os.path.join(mappings_dir, "default.yaml")

        # Make relative paths relative to package share
        if not os.path.isabs(path):
            path = (
                os.path.join(mappings_dir, path)
                if not path.startswith(mappings_dir)
                else path
            )

        try:
            self._mapping = Mapping(path)
            twin_config = getattr(self, "_twin_config", None)
            if twin_config is not None:
                self._mapping.configure_ugv_camera_schema(self._camera_schema(twin_config))
            self.get_logger().info(f"Loaded mapping from {path}")

            camera_cfg = self._mapping.raw.get("camera", {})
            if camera_cfg:
                self.get_logger().info(
                    f"Camera Config: {camera_cfg.get('image_width')}x{camera_cfg.get('image_height')} "
                    f"@{camera_cfg.get('fps')}fps, format={camera_cfg.get('format')}, "
                    f"encoding={camera_cfg.get('encoding')}"
                )
            else:
                self.get_logger().warn("No camera configuration found in mapping!")

            if self._mapping.internal_odometry.get("enabled"):
                self._internal_odom = InternalOdometry(self._mapping.internal_odometry)
                self.get_logger().info("Initialized internal odometry plugin")
            else:
                self._internal_odom = None

            if self._edge_env.twin_uuid:
                self._mapping.twin_uuid = self._edge_env.twin_uuid
            elif self._twin_config.twin_uuid:
                self._mapping.twin_uuid = self._twin_config.twin_uuid
            elif os.getenv("CYBERWAVE_TWIN_UUID"):
                self._mapping.twin_uuid = os.getenv("CYBERWAVE_TWIN_UUID")
                self.get_logger().info(
                    f"twin_uuid set from CYBERWAVE_TWIN_UUID env var: "
                    f"{self._mapping.twin_uuid}"
                )

            try:
                require_uuid = bool(
                    self.get_parameter("mapping_require_digital_twin").value
                )
            except Exception:
                require_uuid = False
            uuid = getattr(self._mapping, "twin_uuid", None)
            if not uuid and require_uuid:
                raise ValueError(
                    f"Mapping {path} missing 'twin_uuid'. "
                    "Set it in the mapping YAML or export CYBERWAVE_TWIN_UUID."
                )
        except Exception:
            self._mapping = None
            raise

    @staticmethod
    def _camera_schema(twin_config):
        """The twin's own schema, else its asset's: the one source for startup and twin edits."""
        schema = twin_config.twin.get("universal_schema")
        return twin_config.asset.get("universal_schema") if schema is None else schema

    def _apply_camera_param_overrides(self) -> None:
        """Merge params.yaml `camera:` overrides onto the mapping (sentinels ""/0 = skip)."""
        if not (hasattr(self, "_mapping") and self._mapping):
            return
        try:
            cam = self._mapping.raw.setdefault("camera", {})
        except Exception:
            return

        def _p(name):
            try:
                return self.get_parameter(name).value
            except Exception:
                return None

        changed: Dict[str, Any] = {}
        pf = _p("camera.pixel_format")
        if pf:
            cam["pixel_format"] = pf
            changed["pixel_format"] = pf
        w = _p("camera.image_width")
        if w and int(w) > 0:
            cam["image_width"] = int(w)
            changed["image_width"] = int(w)
        h = _p("camera.image_height")
        if h and int(h) > 0:
            cam["image_height"] = int(h)
            changed["image_height"] = int(h)
        fps = _p("camera.fps")
        if fps and int(fps) > 0:
            cam["capture_fps"] = int(fps)
            cam["stream_fps"] = min(int(cam.get("stream_fps", fps) or fps), int(fps))
            changed["fps"] = int(fps)
        if changed:
            self.get_logger().info(
                f"Camera params.yaml overrides applied over mapping: {changed}"
            )

    def _start_camera_frame_bridge(self) -> None:
        """Static TF pt_camera_link -> twin frame_id so camera_info stays reachable in TF.

        No-op when the twin frame_id already matches the URDF RGB link.
        """
        if getattr(self, "_camera_frame_bridge_proc", None) is not None:
            return
        frame_id = self._twin_config.camera.frame_id
        if not frame_id or frame_id == URDF_RGB_CAMERA_LINK:
            return
        self.get_logger().warning(
            f"Twin camera frame_id '{frame_id}' (from sensor.parent_link) does not "
            f"match the ROS URDF RGB link '{URDF_RGB_CAMERA_LINK}'; publishing a "
            f"static TF '{URDF_RGB_CAMERA_LINK}' -> '{frame_id}' to keep TF valid "
            f"(twin-URDF vs ROS-URDF naming drift)."
        )
        try:
            cmd = static_tf_command(
                URDF_RGB_CAMERA_LINK, frame_id, namespace=self._resolve_ros_namespace()
            )
            self._camera_frame_bridge_proc = subprocess.Popen(cmd, start_new_session=True)
            self.get_logger().info(f"Camera frame bridge started: {' '.join(cmd)}")
        except Exception as exc:
            self.get_logger().warning(f"Failed to start camera frame bridge: {exc}")

    def set_camera_format(self, **kwargs):
        with self._camera_device_lock:
            return self._set_camera_format(**kwargs)

    def _set_camera_format(
        self,
        pixel_format: Optional[str] = None,
        width: Optional[int] = None,
        height: Optional[int] = None,
        fps: Optional[int] = None,
        recording: Optional[bool] = None,
    ) -> Dict[str, Any]:
        """Switch capture format at runtime: validate -> stop stream -> reconfigure usb_cam -> restart. Returns {"status": "ok"|"error", "applied": {...}}."""
        mgr = self._camera_manager
        if mgr is None:
            return {"status": "error", "message": "camera not managed by bridge"}

        # Fill unspecified fields from the current/default config.
        cam_cfg = self._mapping.raw.get("camera", {}) if self._mapping else {}
        cur = mgr.current or (
            cam_cfg.get("pixel_format", "mjpeg2rgb"),
            int(cam_cfg.get("image_width", 1920)),
            int(cam_cfg.get("image_height", 1080)),
            int(cam_cfg.get("capture_fps", 30)),
        )
        pf = pixel_format or cur[0]
        w = int(width or cur[1])
        h = int(height or cur[2])
        cap_fps = int(fps or cur[3])

        try:
            mgr.validate(pf, w, h, cap_fps)
        except FormatValidationError as exc:
            return {"status": "error", "message": str(exc)}

        was_streaming = bool(self._webrtc_start_future and not self._webrtc_start_future.done())
        revision = self._video_stop_revision
        if recording is None:
            recording = getattr(self._ros_streamer, "_should_record", True)
        self.get_logger().info(
            f"set_camera_format -> {pf} {w}x{h}@{cap_fps} (was_streaming={was_streaming})"
        )

        if was_streaming:
            self.stop_camera_stream(preserve_request=True)
        self._wait_camera_stream_stopped()

        try:
            if self._ros_streamer and self._ros_streamer.streamer:
                self._ros_streamer.streamer.invalidate_capture()
            mgr.reconfigure(pf, w, h, cap_fps)   # kill -> reap -> device-free -> relaunch
        except FormatValidationError as exc:
            return {"status": "error", "message": str(exc)}
        except Exception as exc:
            self.get_logger().error(f"Camera reconfigure failed: {exc}")
            return {"status": "error", "message": f"reconfigure failed: {exc}"}

        cam_cfg.update(pixel_format=pf, image_width=w, image_height=h, capture_fps=cap_fps)
        if self._ros_streamer:
            self._ros_streamer._pixel_format = pf
            self._ros_streamer._capture_w, self._ros_streamer._capture_h = w, h
        applied = {"pixel_format": pf, "width": w, "height": h, "fps": cap_fps}
        if was_streaming and revision == self._video_stop_revision:
            self.start_camera_stream(recording=recording, fps=fps)
        return {"status": "ok", "applied": applied}

    def _check_camera_status(self) -> None:
        """Periodic check of the camera availability and settings."""
        now = time.monotonic()

        # 1. Resolve device path (managed camera: manager path; mapping may be "auto")
        managed = self._camera_manager is not None
        if managed:
            video_device = self._camera_manager.video_device
        else:
            video_device = "/dev/video0"
            if hasattr(self, "_mapping") and self._mapping:
                video_device = self._mapping.raw.get("camera", {}).get(
                    "video_device", video_device
                )

        device_exists = os.path.exists(video_device)

        # 2. Are we receiving images?
        is_receiving = (now - self._last_image_monotonic) < 5.0
        silent_secs = now - self._last_image_monotonic

        # 3. Is the usb_cam node in the graph? (managed: also trust the process)
        node_names = self.get_node_names()
        usb_cam_running = any("usb_cam" in name for name in node_names)
        if managed:
            usb_cam_running = usb_cam_running or self._camera_manager.is_running()

        streaming = (
            getattr(self, "_ros_streamer", None) is not None
            and getattr(self._ros_streamer, "streamer", None) is not None
            and getattr(self._ros_streamer, "pc", None) is not None
        )

        # 4. Decide + execute recovery (managed camera only); else just log.
        action = decide_recovery(
            managed=managed,
            device_exists=device_exists,
            usb_cam_running=usb_cam_running,
            receiving=is_receiving,
            streaming=streaming,
            silent_secs=silent_secs,
        )

        if action != RECOVERY_NONE:
            self._recover_camera(action, video_device)
            return

        if not is_receiving and not managed:
            self.get_logger().warn(
                f"CAMERA WATCHDOG: {video_device} exists but NO IMAGES on /image_raw (unmanaged)"
            )
        elif is_receiving and now - self._last_camera_check_time > 60.0:
            self.get_logger().info(
                f"CAMERA WATCHDOG: Camera OK ({video_device} active, streaming at /image_raw)"
            )
            track = (
                getattr(self._ros_streamer, "streamer", None)
                if getattr(self, "_ros_streamer", None)
                else None
            )
            if track is not None:
                tf, ts = track.get_quality() if hasattr(track, "get_quality") else (track.fps, 1.0)
                self.get_logger().info(
                    f"CAMERA STATS: {track.actual_width}x{track.actual_height} "
                    f"send_fps={tf} scale={ts} encoding={track.encoding}"
                )
            self._last_camera_check_time = now

    def _default_camera_format(self):
        cam = self._mapping.raw.get("camera", {}) if self._mapping else {}
        return (
            cam.get("pixel_format", "mjpeg2rgb"),
            int(cam.get("image_width", 1920)),
            int(cam.get("image_height", 1080)),
            int(cam.get("capture_fps", cam.get("fps", 30))),
        )

    def _recover_camera(self, action: str, device: str) -> None:
        """Execute a watchdog recovery action against the managed camera."""
        mgr = self._camera_manager
        if mgr is None:
            return
        try:
            if action == RECOVERY_RERESOLVE:
                newdev = mgr.reresolve_device()
                self.get_logger().error(
                    f"CAMERA WATCHDOG: device {device} missing; re-resolved to {newdev}"
                )
                if os.path.exists(newdev):
                    mgr.start(*(mgr.current or self._default_camera_format()))
            elif action == RECOVERY_RESTART:
                self.get_logger().error(
                    "CAMERA WATCHDOG: usb_cam not running; restarting managed camera"
                )
                mgr.start(*(mgr.current or self._default_camera_format()))
            elif action == RECOVERY_RECONFIGURE:
                self.get_logger().error(
                    "CAMERA WATCHDOG: no frames for >10s; reconfiguring camera (clean device cycle)"
                )
                mgr.reconfigure(*(mgr.current or self._default_camera_format()))
        except Exception as exc:
            self.get_logger().error(f"CAMERA WATCHDOG recovery ({action}) failed: {exc}")



def main(args=None):
    from cyberwave.driver.ros2.entrypoint import run_driver_main
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    def sigterm(_signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, sigterm)
    signal.signal(signal.SIGINT, sigterm)
    try:
        run_driver_main(MQTTBridgeNode, argv=None)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
