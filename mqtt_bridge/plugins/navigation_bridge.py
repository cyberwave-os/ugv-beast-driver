from __future__ import annotations

import math
import threading
import time
import typing
import copy
from cyberwave.driver.interface.source_type_policy import accepts_navigation_command
from cyberwave_geometry import quaternion
from ..projections import finite

from rclpy.action import ActionClient
from rclpy.node import Node

from cyberwave.constants import SOURCE_TYPE_EDGE


class NavigationBridge:
    def __init__(self, node: Node):
        self.node = node
        self._init_navigation()

    def _init_navigation(self) -> None:
        self.node.declare_parameter('navigation.frame_id', 'map')
        self.node.declare_parameter('navigation.source_type', SOURCE_TYPE_EDGE)
        self.node.declare_parameter('navigation.navigate_to_pose_action', 'navigate_to_pose')
        self.node.declare_parameter('navigation.follow_path_action', 'follow_path')
        self.node.declare_parameter('navigation.pose_topic', '')
        self.node.declare_parameter('navigation.pose_topic_type', 'odom')

        self._nav_goal_handles = {}
        self._nav_pending_cancels = {}
        self._nav_feedback = {}
        self._nav_last_goals = {}
        self._nav_active_action_ids = {}
        # Stopped goals awaiting Nav2's final result: action_id -> twin_uuid.
        self._nav_closing = {}
        # Commands arrive on the asyncio thread, Nav2 replies on the ROS executor thread.
        self._nav_lock = threading.RLock()
        self._nav_clients = {}
        self._nav_types = {}
        self._nav2_available = None
        self._nav_pose_last_publish_time = 0.0
        self._nav_frame_id = self.node.get_parameter('navigation.frame_id').value or 'map'
        self._nav_status_source_type = (
            self.node.get_parameter('navigation.source_type').value or SOURCE_TYPE_EDGE
        )
        self._nav_action_names = {
            'goto': self.node.get_parameter('navigation.navigate_to_pose_action').value or 'navigate_to_pose',
            'path': self.node.get_parameter('navigation.follow_path_action').value or 'follow_path',
        }

        self._setup_navigation_pose_subscription()

    def _handle_navigation_command(self, twin_uuid: str, data: typing.Any) -> None:
        if not isinstance(data, dict):
            self.node.get_logger().warning("Navigation command payload is not JSON")
            return

        if not accepts_navigation_command(data, runtime_mode="live"):
            return

        command = str(data.get("command") or "").strip().lower()
        if command == "stop":
            self._zero_velocity()
        action_id = data.get("action_id")
        if not isinstance(action_id, str) or not action_id.strip():
            if command == "stop":
                # The platform's own cancel carries no action_id.
                self.stop_all()
            else:
                self.node.get_logger().warning("Navigation requires the backend action_id")
            return
        if command in {"stop", "pause"}:
            reason = "Navigation stopped" if command == "stop" else "Navigation paused"
            self._cancel_nav_goal(twin_uuid, action_id, reason, keep_last=(command == "pause"))
            return

        if command == "resume":
            last_goal = self._nav_last_goals.get(twin_uuid)
            if not last_goal:
                self._publish_nav_status(
                    twin_uuid, action_id, "failed", "No navigation goal to resume"
                )
                return
            self._send_nav_goal(
                twin_uuid,
                action_id,
                last_goal.get("type"),
                last_goal.get("goal"),
                reuse_last=True,
            )
            return

        data = copy.deepcopy(data)
        coordinate = data.get("coordinate_frame") or {}
        if not isinstance(coordinate, dict) or coordinate.get("kind", "cartesian") != "cartesian":
            self._publish_nav_status(twin_uuid, action_id, "failed", "Only Cartesian navigation is supported")
            return
        if coordinate.get("linear_units", "m") != "m":
            self._publish_nav_status(twin_uuid, action_id, "failed", "Navigation linear_units must be m")
            return
        yaw_units = coordinate.get("yaw_units", "rad")
        if yaw_units not in ("rad", "deg"):
            self._publish_nav_status(twin_uuid, action_id, "failed", "Unsupported yaw_units")
            return
        if yaw_units == "deg":
            for item in [data] + (data.get("waypoints") or []):
                if isinstance(item, dict) and item.get("yaw") is not None:
                    if not finite(item["yaw"]):
                        self._publish_nav_status(twin_uuid, action_id, "failed", "Invalid yaw")
                        return
                    item["yaw"] = math.radians(item["yaw"])
        frame_id = None
        metadata = data.get("metadata")
        if isinstance(metadata, dict):
            frame_id = metadata.get("frame_id")
        frame_id = coordinate.get("frame_id") or data.get("reference_frame") or frame_id or data.get("frame_id") or self._nav_frame_id
        # Goals are already transformed by the backend; reject other frames.
        if frame_id != self._nav_frame_id:
            self._publish_nav_status(twin_uuid, action_id, "failed", "Goal frame does not match configured Nav2 frame")
            return

        if command == "goto":
            position = data.get("position")
            pos = self._normalize_position(position)
            if not pos:
                self._publish_nav_status(
                    twin_uuid, action_id, "failed", "Navigation goto requires position"
                )
                return
            goal = self._build_nav_goal(
                "goto",
                position=pos,
                rotation=data.get("rotation"),
                yaw=data.get("yaw"),
                frame_id=frame_id,
            )
            if goal is None:
                self._publish_nav_status(
                    twin_uuid, action_id, "failed", "Failed to build navigation goal"
                )
                return
            self._send_nav_goal(twin_uuid, action_id, "goto", goal)
            return

        if command == "path":
            waypoints = data.get("waypoints")
            if not isinstance(waypoints, list) or not waypoints:
                self._publish_nav_status(
                    twin_uuid, action_id, "failed", "Navigation path requires waypoints"
                )
                return
            goal = self._build_nav_goal(
                "path",
                waypoints=waypoints,
                rotation=data.get("rotation"),
                yaw=data.get("yaw"),
                frame_id=frame_id,
            )
            if goal is None:
                self._publish_nav_status(
                    twin_uuid, action_id, "failed", "Failed to build navigation path"
                )
                return
            self._send_nav_goal(twin_uuid, action_id, "path", goal)
            return

        self._publish_nav_status(
            twin_uuid, action_id, "failed", f"Unsupported navigation command: {command}"
        )

    def _ensure_nav2_clients(self) -> bool:
        if self._nav2_available is False:
            return False
        if self._nav2_available is True:
            return True
        try:
            from nav2_msgs.action import NavigateToPose, FollowPath
            from geometry_msgs.msg import PoseStamped
            from nav_msgs.msg import Path
            from action_msgs.msg import GoalStatus
        except Exception as exc:
            self.node.get_logger().warning(f"Nav2 messages unavailable: {exc}")
            self._nav2_available = False
            return False

        self._nav_types = {
            "NavigateToPose": NavigateToPose,
            "FollowPath": FollowPath,
            "PoseStamped": PoseStamped,
            "Path": Path,
            "GoalStatus": GoalStatus,
        }
        self._nav_clients["goto"] = ActionClient(
            self.node, NavigateToPose, self.node.resolve_ros_topic(self._nav_action_names["goto"])
        )
        self._nav_clients["path"] = ActionClient(
            self.node, FollowPath, self.node.resolve_ros_topic(self._nav_action_names["path"])
        )
        self._nav2_available = True
        return True

    def _build_nav_goal(
        self,
        goal_type: str,
        *,
        position: typing.Optional[typing.Dict[str, float]] = None,
        waypoints: typing.Optional[typing.List[typing.Any]] = None,
        rotation: typing.Any = None,
        yaw: typing.Any = None,
        frame_id: typing.Optional[str] = None,
    ) -> typing.Optional[typing.Any]:
        if not self._ensure_nav2_clients():
            return None
        PoseStamped = self._nav_types.get("PoseStamped")
        Path = self._nav_types.get("Path")
        if PoseStamped is None or Path is None:
            return None

        frame = frame_id or self._nav_frame_id

        if goal_type == "goto":
            if not position:
                return None
            pose = self._build_pose_stamped(
                position, rotation=rotation, yaw=yaw, frame_id=frame
            )
            NavigateToPose = self._nav_types.get("NavigateToPose")
            if NavigateToPose is None:
                return None
            goal = NavigateToPose.Goal()
            goal.pose = pose
            return goal

        if goal_type == "path":
            if not waypoints:
                return None
            path_msg = Path()
            path_msg.header.frame_id = frame
            path_msg.header.stamp = self.node.get_clock().now().to_msg()
            for waypoint in waypoints:
                pos = self._extract_waypoint_position(waypoint)
                if not pos:
                    return None
                waypoint_rotation = None
                waypoint_yaw = None
                if isinstance(waypoint, dict):
                    waypoint_rotation = waypoint.get("rotation")
                    waypoint_yaw = waypoint.get("yaw")
                pose = self._build_pose_stamped(
                    pos,
                    rotation=waypoint_rotation or rotation,
                    yaw=waypoint_yaw if waypoint_yaw is not None else yaw,
                    frame_id=frame,
                )
                path_msg.poses.append(pose)
            FollowPath = self._nav_types.get("FollowPath")
            if FollowPath is None:
                return None
            goal = FollowPath.Goal()
            goal.path = path_msg
            return goal

        return None

    def _send_nav_goal(
        self,
        twin_uuid: str,
        action_id: str,
        goal_type: str,
        goal: typing.Any,
        *,
        reuse_last: bool = False,
    ) -> None:
        if self._nav_active_action_ids.get(twin_uuid) == action_id:
            # MQTT QoS 1 can redeliver a goal; re-sending would cancel the running one.
            self.node.get_logger().info(f"Navigation {action_id} is already active; ignoring the duplicate")
            return
        if not self._ensure_nav2_clients():
            self._publish_nav_status(
                twin_uuid, action_id, "failed", "Nav2 action server unavailable"
            )
            return
        client = self._nav_clients.get(goal_type)
        if client is None:
            self._publish_nav_status(
                twin_uuid, action_id, "failed", "Navigation action client unavailable"
            )
            return
        if not client.server_is_ready():
            self._publish_nav_status(
                twin_uuid, action_id, "failed", "Navigation action server not ready"
            )
            return

        with self._nav_lock:
            if self._nav_active_action_ids.get(twin_uuid) == action_id:
                return
            # _on_nav_result ignores superseded goals, so report them closed here.
            previous = self._nav_active_action_ids.get(twin_uuid)
            if twin_uuid in self._nav_goal_handles:
                self._nav_goal_handles.pop(twin_uuid).cancel_goal_async()
            pending_cancel = self._nav_pending_cancels.pop(twin_uuid, None)
            if previous and previous != action_id:
                self._publish_nav_status(
                    twin_uuid, previous, "cancelled", "Superseded by a new navigation goal"
                )
                self._nav_feedback.pop(previous, None)
            if pending_cancel and pending_cancel[0] != previous:
                # Ack a cancel queued for the replaced goal (skipped when stop_all used its id).
                self._publish_nav_status(twin_uuid, pending_cancel[0], "completed", pending_cancel[1])
            if not reuse_last:
                self._nav_last_goals[twin_uuid] = {"type": goal_type, "goal": goal}
            self._nav_active_action_ids[twin_uuid] = action_id

            send_future = client.send_goal_async(goal, feedback_callback=lambda feedback:
                self._on_feedback(twin_uuid, action_id, feedback))
            send_future.add_done_callback(
                lambda future: self._on_nav_goal_response(
                    twin_uuid, action_id, goal_type, future
                )
            )

    def _on_nav_goal_response(
        self, twin_uuid: str, action_id: str, goal_type: str, future
    ) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._publish_nav_status(
                twin_uuid, action_id, "failed", f"Navigation goal error: {exc}"
            )
            return

        with self._nav_lock:
            if self._nav_active_action_ids.get(twin_uuid) != action_id:
                if getattr(goal_handle, "accepted", False):
                    goal_handle.cancel_goal_async()
                return
            if not getattr(goal_handle, "accepted", False):
                self._nav_active_action_ids.pop(twin_uuid, None)
                self._nav_last_goals.pop(twin_uuid, None)
                self._publish_nav_status(
                    twin_uuid, action_id, "failed", "Navigation goal rejected"
                )
                pending = self._nav_pending_cancels.pop(twin_uuid, None)
                if pending and pending[0] != action_id:
                    self._publish_nav_status(twin_uuid, pending[0], "completed", pending[1])
                return

            self._nav_goal_handles[twin_uuid] = goal_handle
            # Registered first: a goal stopped before acceptance still ends on Nav2's result.
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda fut: self._on_nav_result(twin_uuid, action_id, fut)
            )
            pending = self._nav_pending_cancels.pop(twin_uuid, None)
            if pending:
                self._cancel_nav_goal(twin_uuid, pending[0], pending[1], keep_last=pending[2])
                return
            self._publish_nav_status(twin_uuid, action_id, "running", "Navigation running")

    def _on_nav_result(self, twin_uuid: str, action_id: str, future) -> None:
        with self._nav_lock:
            closing = self._nav_closing.pop(action_id, None) is not None
            if not closing and self._nav_active_action_ids.get(twin_uuid) != action_id:
                return
            self._report_nav_result(twin_uuid, action_id, future)
            self._nav_feedback.pop(action_id, None)
            if self._nav_active_action_ids.get(twin_uuid) == action_id:
                self._nav_active_action_ids.pop(twin_uuid, None)
                self._nav_goal_handles.pop(twin_uuid, None)
                self._nav_last_goals.pop(twin_uuid, None)

    def _report_nav_result(self, twin_uuid: str, action_id: str, future) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self._publish_nav_status(
                twin_uuid, action_id, "failed", f"Navigation failed: {exc}"
            )
            return

        GoalStatus = self._nav_types.get("GoalStatus")
        status_code = getattr(result, "status", None)
        status = "failed"
        message = None
        if GoalStatus is not None:
            if status_code == GoalStatus.STATUS_SUCCEEDED:
                status = "completed"
            elif status_code == GoalStatus.STATUS_ABORTED:
                status = "failed"
            elif status_code == GoalStatus.STATUS_CANCELED:
                status = "cancelled"
            else:
                status = "failed"
                message = f"Navigation ended with status {status_code}"
        self._publish_nav_status(twin_uuid, action_id, status, message)

    def _zero_velocity(self):
        registry = getattr(self.node, "_command_registry", None)
        if registry:
            registry._handlers["actuation"]._stop_motion()

    def stop_all(self):
        self._zero_velocity()
        with self._nav_lock:
            for twin_uuid, action_id in list(self._nav_active_action_ids.items()):
                self._cancel_nav_goal(twin_uuid, action_id, "Driver stopped")

    def _cancel_nav_goal(self, twin_uuid, action_id, reason, *, keep_last=False):
        self._zero_velocity()
        with self._nav_lock:
            goal_handle = self._nav_goal_handles.pop(twin_uuid, None)
            if not keep_last:
                self._nav_last_goals.pop(twin_uuid, None)
            if goal_handle is None:
                if twin_uuid in self._nav_active_action_ids:
                    self._nav_pending_cancels[twin_uuid] = (action_id, reason, keep_last)
                else:
                    self._publish_nav_status(twin_uuid, action_id, "completed", reason)
                return
            old_id = self._nav_active_action_ids.pop(twin_uuid, None)
            if old_id:
                # Until Nav2 confirms, the goal's own result decides how it ended.
                self._nav_closing[old_id] = twin_uuid
            future = goal_handle.cancel_goal_async()
        def confirmed(done):
            try:
                result = done.result()
                ok = bool(result.goals_canceling)
            except Exception:
                ok = False
            with self._nav_lock:
                if action_id != old_id:  # stop_all passes the goal's own id: no separate stop to ack
                    self._publish_nav_status(twin_uuid, action_id, "completed" if ok else "failed",
                                             reason if ok else "Nav2 did not confirm cancellation")
                if ok and self._nav_closing.pop(old_id, None) is not None:
                    self._publish_nav_status(twin_uuid, old_id, "cancelled", reason)
        future.add_done_callback(confirmed)

    def _on_feedback(self, twin_uuid, action_id, message):
        if self._nav_active_action_ids.get(twin_uuid) != action_id:
            return
        feedback = message.feedback
        distance = getattr(feedback, "distance_remaining", None)
        if distance is None or not math.isfinite(distance) or distance < 0:
            return
        state = self._nav_feedback.setdefault(action_id, [max(float(distance), 1e-6), 0.0])
        now = time.monotonic()
        if now - state[1] >= .5:
            state[1] = now
            self._publish_nav_status(twin_uuid, action_id, "running", progress=max(0., min(1., 1 - distance / state[0])))

    def _publish_nav_status(
        self,
        twin_uuid: str,
        action_id: str,
        status: str,
        message: typing.Optional[str] = None,
        progress: typing.Optional[float] = None,
    ) -> None:
        ros_prefix = getattr(self.node, 'ros_prefix', '')
        topic = f"{ros_prefix}cyberwave/twin/{twin_uuid}/navigate/status"
        payload = {
            "action_id": action_id,
            "status": status,
            "message": message,
            "progress": progress,
            "source_type": self._nav_status_source_type,
            "timestamp": time.time(),
        }
        payload = {k: v for k, v in payload.items() if v is not None}
        try:
            self.node.publish(topic, payload)
        except Exception as exc:
            self.node.get_logger().warning(f"Failed to publish nav status: {exc}")

    def _build_pose_stamped(
        self,
        position: typing.Dict[str, float],
        *,
        rotation: typing.Any = None,
        yaw: typing.Any = None,
        frame_id: typing.Optional[str] = None,
    ) -> typing.Any:
        PoseStamped = self._nav_types.get("PoseStamped")
        pose = PoseStamped()
        pose.header.frame_id = frame_id or self._nav_frame_id
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x = position["x"]
        pose.pose.position.y = position["y"]
        pose.pose.position.z = position["z"]
        qw, qx, qy, qz = self._normalize_orientation(rotation=rotation, yaw=yaw)
        pose.pose.orientation.w = qw
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        return pose

    def _normalize_orientation(
        self, *, rotation: typing.Any = None, yaw: typing.Any = None
    ) -> typing.Tuple[float, float, float, float]:
        if rotation is not None:
            if isinstance(rotation, (list, tuple)) and len(rotation) == 4:
                if not all(finite(v) for v in rotation):
                    raise ValueError("Invalid navigation quaternion")
                values = [float(v) for v in rotation]
                if not all(math.isfinite(v) for v in values) or sum(v*v for v in values) < 1e-12:
                    raise ValueError("Invalid navigation quaternion")
                norm = math.sqrt(sum(v*v for v in values))
                return tuple(v / norm for v in values)
            if isinstance(rotation, dict) and all(k in rotation for k in ("w", "x", "y", "z")):
                return self._normalize_orientation(rotation=[rotation[k] for k in ("w", "x", "y", "z")])
        if yaw is not None:
            if not finite(yaw):
                raise ValueError("Invalid navigation yaw")
            return self._yaw_to_quaternion(float(yaw))
        return (1.0, 0.0, 0.0, 0.0)

    def _yaw_to_quaternion(self, yaw: float) -> typing.Tuple[float, float, float, float]:
        q = quaternion.from_yaw(yaw)
        return q.w, q.x, q.y, q.z

    def _normalize_position(self, position):
        if isinstance(position, dict):
            if "position" in position:
                return self._normalize_position(position["position"])
            if all(finite(position.get(k)) for k in "xyz"):
                return {k: float(position[k]) for k in "xyz"}
        elif isinstance(position, (list, tuple)) and len(position) == 3 and all(finite(v) for v in position):
            return dict(zip("xyz", map(float, position)))
        return None

    def _extract_waypoint_position(
        self, waypoint: typing.Any
    ) -> typing.Optional[typing.Dict[str, float]]:
        if isinstance(waypoint, dict) and "position" in waypoint:
            return self._normalize_position(waypoint.get("position"))
        return self._normalize_position(waypoint)

    def _setup_navigation_pose_subscription(self) -> None:
        pose_topic = self.node.get_parameter('navigation.pose_topic').value
        if not pose_topic:
            return
        mapping = getattr(self.node, '_mapping', None)
        twin_uuid = getattr(mapping, 'twin_uuid', None) if mapping is not None else None
        if not twin_uuid:
            self.node.get_logger().warning(
                "navigation.pose_topic set but mapping has no twin_uuid; skipping pose bridge"
            )
            return

        pose_type = (self.node.get_parameter('navigation.pose_topic_type').value or 'odom').strip().lower()
        msg_cls = None
        callback = None
        try:
            if pose_type in ("odom", "odometry"):
                from nav_msgs.msg import Odometry
                msg_cls = Odometry
                callback = self._handle_nav_pose_odometry
            elif pose_type in ("pose_with_covariance", "pose_with_covariance_stamped", "amcl_pose"):
                from geometry_msgs.msg import PoseWithCovarianceStamped
                msg_cls = PoseWithCovarianceStamped
                callback = self._handle_nav_pose_with_covariance
            elif pose_type in ("pose_stamped", "pose"):
                from geometry_msgs.msg import PoseStamped
                msg_cls = PoseStamped
                callback = self._handle_nav_pose_stamped
        except Exception as exc:
            self.node.get_logger().warning(f"Navigation pose bridge unavailable: {exc}")
            return

        if msg_cls is None or callback is None:
            self.node.get_logger().warning(
                f"Unsupported navigation.pose_topic_type '{pose_type}', skipping pose bridge"
            )
            return

        self._nav_pose_twin_uuid = twin_uuid
        self._nav_pose_source_type = self._nav_status_source_type
        # Resolve through the per-robot ROS namespace so the pose subscription
        # matches the namespaced hardware topic in a fleet deployment.
        resolve = getattr(self.node, "resolve_ros_topic", None)
        pose_topic = resolve(pose_topic) if callable(resolve) else pose_topic
        self._nav_pose_topic = pose_topic
        self._nav_pose_subscription = self.node.create_subscription(
            msg_cls, pose_topic, callback, 10
        )
        ros_prefix = getattr(self.node, 'ros_prefix', '')
        self.node.get_logger().info(
            f"Navigation pose bridge: {pose_topic} ({msg_cls.__name__}) -> "
            f"{ros_prefix}cyberwave/twin/{twin_uuid}/position"
        )

    def _publish_nav_pose_from_pose(self, pose, header=None):
        from ..projections import ros_stamp
        publisher = getattr(self.node, "_pose_publisher", None)
        if publisher and not getattr(self.node, "_disable_all_upstream", False):
            publisher.publish(pose, authority="navigation", frame_id=header.frame_id if header else self._nav_frame_id,
                              stamp=ros_stamp(header) if header else None)

    def _handle_nav_pose_odometry(self, msg):
        self._publish_nav_pose_from_pose(msg.pose.pose, msg.header)

    def _handle_nav_pose_with_covariance(self, msg):
        self._publish_nav_pose_from_pose(msg.pose.pose, msg.header)

    def _handle_nav_pose_stamped(self, msg):
        self._publish_nav_pose_from_pose(msg.pose, msg.header)
