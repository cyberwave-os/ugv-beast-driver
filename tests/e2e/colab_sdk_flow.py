import copy
import os
from importlib.metadata import version


def run_colab_flow(twin, prefix, messages, velocity, spin, wait, check):
    from cyberwave import Cyberwave
    from cyberwave.twin.classes import LocomoteTwin

    if os.getenv("CYBERWAVE_MQTT_HOST") != "broker" or os.getenv("UGV_E2E_TOKEN_FILE"):
        raise RuntimeError("Colab flow is restricted to the isolated broker fixture")
    data = copy.deepcopy(twin)
    data["controller_policy_uuid"] = "00000000-0000-4000-8000-000000000001"
    data.setdefault("metadata", {}).update(controller_type="teleop")
    data.setdefault("capabilities", {})["can_locomote"] = True
    client = Cyberwave(api_key="local-e2e-only", base_url="http://127.0.0.1:9",
                       mqtt_host="broker", mqtt_port=1883, mqtt_use_tls=False,
                       topic_prefix=prefix, mode="live")
    robot = LocomoteTwin(client, data)
    topic = f"{prefix}cyberwave/twin/{robot.uuid}/command"
    try:
        robot.policy.ensure_attached()
        client.mqtt.connect()
        spin(1)
        check("colab_sdk_version", version("cyberwave") == "0.7.4", version("cyberwave"))
        check("colab_camera_capability", robot.has_sensor("camera"))
        sensors = robot.capabilities.get("sensors", [])
        sensor = next(s for s in sensors if s.get("type") in ("rgb", "camera"))
        check("colab_declared_sensor_selected", bool(sensor.get("id")), sensor.get("id"))
        for command, speed, axis, sign in (
            ("move_forward", .3, 0, 1), ("turn_left", .5, 1, 1),
            ("move_backward", .3, 0, -1), ("turn_right", .5, 1, -1),
        ):
            messages.clear()
            velocity.clear()
            getattr(robot, command)(speed, duration=.4, rate_hz=10)
            wait(lambda: len(velocity) >= 4 and velocity[-1] == (0., 0.)
                 and any(t == topic and m.get("command") == "stop" for t, m in messages), 3)
            outgoing = [m for t, m in messages if t == topic]
            check("colab_" + command + "_burst", sum(m.get("command") == command for m in outgoing) >= 4
                  and all(m.get("source_type") == "tele" for m in outgoing), outgoing)
            check("colab_" + command + "_ros_direction", any(v[axis] * sign > 0 for v in velocity), velocity)
            check("colab_" + command + "_ros_speed", any(abs(v[axis] - sign * speed) < 1e-6 for v in velocity), velocity)
            check("colab_" + command + "_stops", bool(velocity) and velocity[-1] == (0., 0.), velocity[-2:])
        messages.clear()
        robot.publish_command("take_photo", {"sensor_id": sensor["id"]})
        spin(.3)
    finally:
        try:
            robot.locomotion.stop()
            spin(.2)
        finally:
            client.mqtt.disconnect()
