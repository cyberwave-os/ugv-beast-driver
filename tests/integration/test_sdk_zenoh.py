import json
import socket
import time
import numpy as np
from cyberwave.data import DataBus
from cyberwave.data.zenoh_backend import ZenohBackend
import zenoh


def test_sdk_sensor_databus_roundtrip_and_teardown():
    with socket.socket() as listener:
        listener.bind(("127.0.0.1",0))
        port = listener.getsockname()[1]
    endpoint = f"tcp/127.0.0.1:{port}"
    cfg = zenoh.Config()
    cfg.insert_json5("mode", '"peer"')
    cfg.insert_json5("listen/endpoints", json.dumps([endpoint]))
    cfg.insert_json5("scouting/multicast/enabled", "false")
    router = zenoh.open(cfg)
    producer = consumer = subscription = None
    try:
        producer = DataBus(ZenohBackend(mode="client", connect=[endpoint]), "27dca72f-0000-4000-8000-000000000001", sensor_name="lidar")
        consumer = DataBus(ZenohBackend(mode="client", connect=[endpoint]), "27dca72f-0000-4000-8000-000000000001", sensor_name="lidar")
        received = []
        subscription = consumer.subscribe("pointcloud", received.append)
        points = np.array([[1.,0.,0.],[0.,2.,0.]], dtype=np.float32)
        deadline = time.monotonic()+5
        while not received and time.monotonic()<deadline:
            producer.publish("pointcloud", points, metadata={"frame_id":"laser","units":"m"})
            time.sleep(.05)
        assert received
        np.testing.assert_array_equal(received[-1], points)
        assert producer.backend.is_connected and consumer.backend.is_connected
    finally:
        if subscription:
            subscription.close()
        if producer:
            producer.close()
        if consumer:
            consumer.close()
        router.close()
