#!/usr/bin/env python3
"""Opt-in Colab movement check on the paired robot."""
import argparse
import json
import os
from pathlib import Path
import threading
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--twin', required=True)
    parser.add_argument('--namespace', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--allow-physical-motion', action='store_true')
    args = parser.parse_args()
    if not args.allow_physical_motion:
        parser.error('--allow-physical-motion is required; this moves the real robot')
    if os.environ.get('CYBERWAVE_TWIN_UUID') != args.twin:
        parser.error('Requested twin must match the running driver')

    if (os.environ.get('CYBERWAVE_BASE_URL', '').rstrip('/') != 'https://api-dev.cyberwave.com'
            or os.environ.get('CYBERWAVE_MQTT_HOST') != 'dev.mqtt.cyberwave.com'):
        parser.error('This physical probe is restricted to the dev deployment')

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float32MultiArray
    from cyberwave import Cyberwave

    result = {'twin': args.twin, 'passed': False, 'movements': []}
    samples, odometry, joints, encoders = [], [], [], []
    rclpy.init()
    node = rclpy.create_node('physical_colab_observer')
    ns = '/' + args.namespace.strip('/')
    node.create_subscription(Twist, ns + '/cmd_vel',
        lambda m: samples.append((time.monotonic(), m.linear.x, m.angular.z)), 100)
    node.create_subscription(Odometry, ns + '/odom',
        lambda m: odometry.append((time.monotonic(), m.pose.pose.position.x,
            m.pose.pose.position.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w)),
        qos_profile_sensor_data)
    node.create_subscription(JointState, ns + '/joint_states',
        lambda m: joints.append((time.monotonic(), dict(zip(m.name, m.position)))),
        qos_profile_sensor_data)
    node.create_subscription(Float32MultiArray, ns + '/odom/odom_raw',
        lambda m: encoders.append((time.monotonic(), list(m.data))),
        qos_profile_sensor_data)
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    emergency_stop = node.create_publisher(Twist, ns + '/cmd_vel', 10)
    client = Cyberwave(api_key=os.environ['CYBERWAVE_API_KEY'],
        base_url=os.environ['CYBERWAVE_BASE_URL'],
        mqtt_host=os.environ['CYBERWAVE_MQTT_HOST'],
        mqtt_port=int(os.environ.get('CYBERWAVE_MQTT_PORT', '8883')),
        mqtt_use_tls=True, topic_prefix='dev', mode='live')
    robot = None
    try:
        robot = client.twin(twin_id=args.twin)
        robot.policy.ensure_attached()
        client.mqtt.connect()
        time.sleep(3)
        robot.locomotion.stop()
        time.sleep(1)
        if not samples or samples[-1][1:] != (0., 0.):
            raise RuntimeError('Initial SDK stop did not reach the physical driver')
        result['initial_stop_verified'] = True
        for command, speed, axis, sign, duration in (
            ('move_forward', .15, 1, 1, .8), ('move_backward', .15, 1, -1, .8),
            ('turn_left', .5, 2, 1, 1.5), ('turn_right', .5, 2, -1, 1.5),
        ):
            if not encoders or time.monotonic() - encoders[-1][0] > 1:
                raise RuntimeError('No fresh physical encoder feedback')
            before = encoders[-1][1]
            start = time.monotonic()
            getattr(robot, command)(speed, duration=duration, rate_hz=10)
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                observed = [s for s in samples if s[0] >= start]
                if any(abs(s[axis] - sign * speed) < 1e-5 for s in observed) and observed[-1][1:] == (0., 0.):
                    break
                time.sleep(.05)
            time.sleep(.8)
            observed = [s for s in samples if s[0] >= start]
            delta = [b - a for a, b in zip(before, encoders[-1][1])]
            encoder_direction = ((delta[0] + delta[1]) * sign > .002 if axis == 1
                                 else (delta[1] - delta[0]) * sign > .002)
            motion = {'command': command, 'speed': speed, 'duration_s': duration,
                'ros_samples': observed, 'encoder_delta_m': delta,
                'encoder_direction_verified': encoder_direction,
                'expected_velocity_received': any(abs(s[axis] - sign * speed) < 1e-5 for s in observed),
                'stopped': bool(observed) and observed[-1][1:] == (0., 0.),
                'odometry': [s for s in odometry if s[0] >= start],
                'joint_feedback': [s for s in joints if s[0] >= start]}
            result['movements'].append(motion)
            if not motion['expected_velocity_received'] or not motion['stopped'] or not encoder_direction:
                raise RuntimeError('Physical driver command or stop check failed')
            time.sleep(1)
        result['passed'] = True
    except Exception as exc:
        result['error_type'] = type(exc).__name__
    finally:
        try:
            if robot is not None:
                robot.locomotion.stop()
                time.sleep(.5)
        finally:
            # Stop through ROS even if MQTT disconnects.
            for _ in range(3):
                emergency_stop.publish(Twist())
                time.sleep(.1)
            client.mqtt.disconnect()
            rclpy.shutdown()
            thread.join(timeout=2)
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(result, indent=2))
            print(json.dumps({k: v for k, v in result.items() if k != 'movements'}))
    if not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
