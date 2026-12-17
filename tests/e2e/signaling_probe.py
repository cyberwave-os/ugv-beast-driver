#!/usr/bin/env python3
import asyncio
import json
import os
from pathlib import Path
import subprocess
import sys
import threading

import paho.mqtt.client as mqtt
import rclpy
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import Image
import yaml

TWIN = "27dca72f-0000-4000-8000-000000000001"


async def main():
    transport = sys.argv[1]
    output = Path('/results')
    config = Path('/tmp/signaling-config')
    config.mkdir()
    twin = {'uuid': TWIN, 'environment_uuid': 'isolated-test',
            'asset': {'registry_id': 'waveshare/ugv-beast'},
            'capabilities': {'sensors': [{'id': 'front_camera', 'type': 'rgb', 'parent_link': 'camera_link'}]}}
    (config / 'twin.json').write_text(json.dumps(twin))
    os.environ.update(CYBERWAVE_TWIN_UUID=TWIN, CYBERWAVE_TWIN_JSON_FILE=str(config / 'twin.json'),
                      CYBERWAVE_EDGE_CONFIG_DIR=str(config))
    from mqtt_bridge.edge_driver_env import resolve_mqtt_topic_prefix
    from mqtt_bridge.ros_topic_namespace import derive_robot_namespace
    prefix = resolve_mqtt_topic_prefix()
    topic = f'{prefix}cyberwave/twin/{TWIN}'
    share = Path(get_package_share_directory('mqtt_bridge'))
    mapping = yaml.safe_load((share / 'config/mappings/robot_ugv_beast_v1.yaml').read_text())
    mapping['camera']['managed_by_bridge'] = False
    mapping['internal_odometry']['enabled'] = False
    (config / 'mapping.yaml').write_text(yaml.safe_dump(mapping))
    loop = asyncio.get_running_loop()
    offers = asyncio.Queue()
    connected = threading.Event()
    client = mqtt.Client(client_id='signaling-observer-' + transport)

    def on_connect(client, userdata, flags, rc):
        if rc == 0:
            client.subscribe(topic + '/webrtc-offer', qos=1)
            connected.set()

    def on_message(client, userdata, message):
        payload = json.loads(message.payload)
        loop.call_soon_threadsafe(offers.put_nowait, payload)

    client.on_connect, client.on_message = on_connect, on_message
    for attempt in range(30):
        try:
            client.connect('broker', 1883)
            break
        except OSError:
            await asyncio.sleep(.2)
    client.loop_start()
    assert await asyncio.to_thread(connected.wait, 5), 'MQTT observer unavailable'
    rclpy.init()
    node = rclpy.create_node('signaling_simulated_camera')
    publisher = node.create_publisher(Image, '/' + derive_robot_namespace(TWIN) + '/image_raw', 10)
    frame = Image()
    frame.width, frame.height, frame.encoding, frame.step = 64, 48, 'rgb8', 192
    frame.data = list(bytes([220, 40, 10]) * 64 * 48)
    peer = RTCPeerConnection(RTCConfiguration(iceServers=[]))
    received = loop.create_future()
    tasks = []

    @peer.on('track')
    def on_track(track):
        async def consume():
            video = await track.recv()
            pixels = video.to_ndarray(format='rgb24')
            if not received.done():
                received.set_result({'width': video.width, 'height': video.height,
                                     'mean_rgb': pixels.mean(axis=(0, 1)).tolist()})
        tasks.append(asyncio.create_task(consume()))

    results = {'transport': transport, 'checks': {'auto_start_publishes_offer': False,
               'offer_sensor_identity': False, 'received_real_ros_pixels': False}, 'failure': None}
    log = (output / ('signaling-bridge-' + transport + '.log')).open('w')
    bridge = subprocess.Popen([
        'ros2', 'run', 'mqtt_bridge', 'mqtt_bridge_node', '--ros-args',
        '-p', 'robot_id:=robot_ugv_beast_v1', '-p', 'mapping_file:=' + str(config / 'mapping.yaml'),
        '-p', 'webrtc.auto_start:=true', '-p', 'webrtc.auto_start_delay_sec:=2.0',
        '-p', 'webrtc.auto_start_retry_sec:=1.0',
        '-p', 'broker.use_paho_direct:=' + str(transport == 'paho').lower()], stdout=log, stderr=subprocess.STDOUT)

    async def publish_frames():
        while True:
            if bridge.poll() is not None:
                raise RuntimeError('Bridge exited unexpectedly')
            frame.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(frame)
            rclpy.spin_once(node, timeout_sec=0)
            await asyncio.sleep(1 / 15)

    publishing = asyncio.create_task(publish_frames())
    try:
        offer = await asyncio.wait_for(offers.get(), timeout=120)
        results['checks']['auto_start_publishes_offer'] = True
        results['checks']['offer_sensor_identity'] = offer.get('sensor') == 'front_camera'
        assert results['checks']['offer_sensor_identity'], offer.get('sensor')
        await peer.setRemoteDescription(RTCSessionDescription(sdp=offer['sdp'], type=offer['type']))
        await peer.setLocalDescription(await peer.createAnswer())
        answer = {'type': 'answer', 'sdp': peer.localDescription.sdp, 'target': 'edge',
                  'sender': 'backend', 'sensor': 'front_camera'}
        client.publish(topic + '/webrtc-answer', json.dumps(answer), qos=1)
        pixels = await asyncio.wait_for(received, timeout=25)
        results['received_frame'] = pixels
        red, green, blue = pixels['mean_rgb']
        results['checks']['received_real_ros_pixels'] = red > 180 and 15 < green < 70 and blue < 40
        assert results['checks']['received_real_ros_pixels'], pixels
    except Exception as exc:
        results['failure'] = type(exc).__name__ + ': ' + str(exc)
    finally:
        publishing.cancel()
        for task in tasks:
            task.cancel()
        await asyncio.gather(publishing, *tasks, return_exceptions=True)
        await peer.close()
        bridge.terminate()
        try:
            bridge.wait(10)
        except subprocess.TimeoutExpired:
            bridge.kill()
            bridge.wait()
        log.close()
        client.disconnect()
        client.loop_stop()
        node.destroy_node()
        rclpy.shutdown()
        (output / ('signaling-' + transport + '.json')).write_text(json.dumps(results, indent=2))
        print(json.dumps(results), flush=True)
    return bool(results['failure'])


if __name__ == '__main__':
    raise SystemExit(asyncio.run(main()))
