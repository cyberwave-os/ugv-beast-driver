"""Project physical ROS measurements onto Cyberwave wire contracts."""
from __future__ import annotations

import math
import time
import numpy as np
from cyberwave_contracts.models import TwinBatteryV1
from cyberwave_geometry import Quaternion, Vector3, Transform, quaternion, transform


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def ros_stamp(header):
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return None
    # Preserve ROS stamps separately from Unix time.
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def joint_sample(message, mapping, servo=None):
    positions, velocities, efforts = {}, {}, {}
    overrides = {} if servo is None else {
        servo._PAN_JOINT: servo._pan_position, servo._TILT_JOINT: servo._tilt_position,
    }
    for index, name in enumerate(message.name):
        target = mapping.name_to_mqtt.get(name)
        if target is None:
            continue
        transform = mapping.transforms.get(name, lambda value: value)
        rate_transform = mapping.rate_transforms.get(name, lambda value: value)
        for field, result, convert in (("position", positions, transform),
                                       ("velocity", velocities, rate_transform),
                                       ("effort", efforts, rate_transform)):
            values = getattr(message, field, ())
            value = overrides[name] if field == "position" and name in overrides else (
                values[index] if index < len(values) else None)
            if finite(value):
                converted = convert(value)
                if finite(converted):
                    result[target] = float(converted)
    return positions, velocities, efforts


def joint_targets(envelope, mapping):
    """Only positions for declared joints are actuator setpoints; never rates/effort."""
    if not isinstance(envelope, dict) or envelope.get("source_type") != "tele":
        return {}
    values = envelope.get("target_positions", envelope.get("positions"))
    if values is None and isinstance(envelope.get("joint_name"), str):
        state = envelope.get("joint_state", {})
        value = state.get("target_position", state.get("position")) if isinstance(state, dict) else None
        values = {envelope["joint_name"]: value}
    if values is None:
        values = {name: value for name, value in envelope.items() if name in mapping.mqtt_to_name}
    if not isinstance(values, dict):
        return {}
    result = {}
    for name, value in values.items():
        ros_name = mapping.mqtt_to_name.get(name)
        if ros_name and finite(value):
            converted = mapping.reverse_transforms.get(ros_name, lambda x: x)(value)
            if finite(converted):
                result[ros_name] = float(converted)
    return result


class NavigationAnchor:
    """Versioned anchors rotate positions; legacy anchors only scale and offset."""
    def __init__(self, settings):
        self.raw = dict(settings)
        self.rigid = any(key in settings for key in (
            "contract_version", "anchor_status", "anchor_session_id", "odometry_session_id"))
        self.valid = not self.rigid or (settings.get("anchor_status") == "localized" and
            bool(settings.get("anchor_session_id")) and settings.get("anchor_session_id") == settings.get("odometry_session_id"))
        origin = settings.get("origin") or {}
        self.origin = {key: origin.get(key, 0.) for key in "xyz"}
        self.scale, self.yaw = settings.get("scale", 1.), settings.get("yaw_offset", 0.)
        self.valid = self.valid and all(finite(v) for v in (*self.origin.values(), self.scale, self.yaw)) and self.scale > 0

    def to_environment(self, position, rotation):
        if not self.valid:
            raise ValueError("Navigation anchor is stale, unlocalized or invalid")
        q = Quaternion(**rotation)
        yaw = quaternion.from_yaw(math.radians(self.yaw if self.rigid else -self.yaw))
        if self.rigid:
            parent = Transform(translation=Vector3(**self.origin), rotation=yaw)
            child = Transform(translation=Vector3(**{k: v / self.scale for k, v in position.items()}), rotation=q)
            result = transform.compose(parent, child)
            return ({k: getattr(result.translation, k) for k in "xyz"},
                    {k: getattr(result.rotation, k) for k in "wxyz"})
        position = {k: (position[k] - self.origin[k]) / self.scale for k in "xyz"}
        result = quaternion.multiply(yaw, q)
        return position, {k: getattr(result, k) for k in "wxyz"}


class PosePublisher:
    """Prefer Nav2 pose over odometry and optional wheel fallback."""
    def __init__(self, mqtt, twin_uuid, *, rate_hz=5.0, stale_s=2.0, nav_enabled=False,
                 anchor=None, nav_frame_id="map", to_nav_frame=None):
        self.mqtt, self.twin_uuid = mqtt, twin_uuid
        self.interval = 1 / rate_hz if rate_hz > 0 else 0
        self.stale_s, self.nav_enabled = stale_s, nav_enabled
        self.arrivals = {}
        self.last_publish = -math.inf
        self.last_stamps = {}
        self.anchor = NavigationAnchor(anchor) if anchor else None
        self.nav_frame_id, self.to_nav_frame = nav_frame_id, to_nav_frame

    def publish(self, pose, *, authority, frame_id, stamp=None, now=None):
        now = time.monotonic() if now is None else now
        if stamp is not None and (not finite(stamp) or stamp < self.last_stamps.get(authority, -math.inf)):
            return False
        source_frame = frame_id
        if self.anchor:
            if not self.anchor.valid:
                return False
            if frame_id != self.nav_frame_id:
                pose = self.to_nav_frame(pose, frame_id, stamp) if self.to_nav_frame else None
                if pose is None:
                    return False
        position = {k: float(getattr(pose.position, k)) for k in ("x", "y", "z")}
        rotation = {k: float(getattr(pose.orientation, k)) for k in ("w", "x", "y", "z")}
        if not all(finite(v) for v in (*position.values(), *rotation.values())):
            return False
        norm = math.sqrt(sum(v*v for v in rotation.values()))
        if norm < 1e-9 or not frame_id:
            return False
        rotation = {k: v / norm for k, v in rotation.items()}
        if self.anchor:
            position, rotation = self.anchor.to_environment(position, rotation)
            frame_id = "world"
        self.arrivals[authority] = now
        if stamp is not None:
            self.last_stamps[authority] = stamp
        preferred = ["navigation", "odometry", "internal"] if self.nav_enabled else ["odometry", "internal"]
        selected = next((key for key in preferred if now - self.arrivals.get(key, -math.inf) <= self.stale_s), None)
        if selected != authority or now - self.last_publish < self.interval:
            return False
        self.last_publish = now
        self.mqtt.update_twin_position(self.twin_uuid, position)
        self.mqtt.update_twin_rotation(self.twin_uuid, rotation)
        payload = {"source_type": "edge", "type": "update", "position": position,
                   "rotation": rotation, "frame_id": frame_id, "timestamp": time.time(),
                   "method": authority}
        payload["source_frame_id"] = source_frame
        if stamp is not None:
            payload["ros_timestamp"] = stamp
        return self.mqtt.publish(
            f"{self.mqtt.topic_prefix}cyberwave/pose/{self.twin_uuid}/update", payload)


def validate_battery(payload):
    return TwinBatteryV1.model_validate(payload).model_dump(exclude_none=True)


def imu_payload(message, sensor_id):
    def vector(value):
        return {key: float(getattr(value, key)) for key in ("x", "y", "z")}
    payload = {"source_type": "edge", "sensor_id": sensor_id, "timestamp": time.time(),
               "frame_id": message.header.frame_id, "ros_timestamp": ros_stamp(message.header),
               "gyro": vector(message.angular_velocity), "accel": vector(message.linear_acceleration),
               "units": {"gyro": "rad/s", "accel": "m/s^2"}}
    if not all(finite(value) for key in ("gyro", "accel") for value in payload[key].values()):
        return None
    return payload


def scan_pointcloud(message, max_points=720):
    """LaserScan in its acquisition frame, bounded XYZ float32 for SDK LiDAR consumers."""
    ranges = np.asarray(message.ranges, dtype=np.float32)
    if not finite(message.angle_min) or not finite(message.angle_increment) or message.angle_increment == 0:
        return np.empty((0, 3), dtype=np.float32)
    step = max(1, math.ceil(len(ranges) / max_points))
    indices = np.arange(0, len(ranges), step)
    ranges = ranges[indices]
    valid = np.isfinite(ranges) & (ranges >= message.range_min) & (ranges <= message.range_max)
    ranges, indices = ranges[valid], indices[valid]
    angles = message.angle_min + indices * message.angle_increment
    return np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles), np.zeros(len(ranges)))).astype(np.float32)
