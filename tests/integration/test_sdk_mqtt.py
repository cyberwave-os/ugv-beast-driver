import asyncio
import socket
import subprocess
import threading
import time
import uuid
import pytest
from cyberwave import Cyberwave
from cyberwave.driver import CallbackGroup, CommandArgs, CommandOutcome, DriverInterfaceRegistry, DriverOperationMode, TopicSpec
from cyberwave.mqtt import pass_message
from cyberwave.mqtt_identity import mqtt_username_for_token
from mqtt_bridge.command_transport import RegistryMQTTBinding
from broker_fixture import IMAGE, prepare_broker_config, wait_for_broker

TOKEN = "cw_isolated_driver_contract_test"


def wait(predicate, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(.03)
    return bool(predicate())


@pytest.fixture(scope="module", params=[False, True], ids=["tcp", "tls"])
def broker(tmp_path_factory, request):
    directory = tmp_path_factory.mktemp("mqtt-broker")
    name = "ugv-sdk-test-" + uuid.uuid4().hex[:10]
    tls = bool(request.param)
    prepare_broker_config(directory, mqtt_username_for_token(TOKEN), TOKEN, tls=tls)
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        fixed_port = listener.getsockname()[1]
    try:
        subprocess.run(["docker", "run", "-d", "--name", name, "--user", "mosquitto",
            "-p", f"127.0.0.1:{fixed_port}:1883", "-v", f"{directory}:/mosquitto/config:ro", IMAGE],
            check=True, capture_output=True)
        wait_for_broker(name, fixed_port)
        yield name, fixed_port, (str(directory/"cert.pem") if tls else None)
    finally:
        subprocess.run(["docker", "rm", "-f", "-v", name], capture_output=True)


def client(broker, **kwargs):
    _, port, ca = broker
    return Cyberwave(api_key=TOKEN, base_url="http://127.0.0.1:9", mqtt_host="127.0.0.1", mqtt_port=port,
                     mqtt_use_tls=bool(ca), mqtt_tls_ca_cert=ca, topic_prefix="isolated/", **kwargs)


def test_offline_subscribe_reconnect_keyed_dedup_and_native_metadata(broker):
    name, port, _ = broker
    subscriber, publisher = client(broker, source_type="edge"), client(broker, source_type="tele")
    received = []
    topic = "isolated/test/stream"
    @pass_message
    def receive(data, message=None):
        received.append((data, message.qos))
    try:
        subscriber.mqtt.subscribe(topic, receive, qos=0, no_local=True, subscriber_key="one")
        subscriber.mqtt.subscribe(topic, receive, qos=0, no_local=True, subscriber_key="one")
        subscriber.mqtt.connect()
        publisher.mqtt.connect()
        assert wait(lambda: subscriber.mqtt.connected and publisher.mqtt.connected)
        assert wait(lambda: subscriber.mqtt.is_subscribed(topic))
        publisher.mqtt.publish(topic, {"sample":1}, qos=1)
        assert wait(lambda: len(received)==1)
        assert received[0][0]["sample"]==1 and received[0][0]["session_id"]
        assert received[0][1]==0
        assert publisher.mqtt.publish(topic, {"oversize":"x" * 65536}) is False
        subprocess.run(["docker","restart",name], check=True, capture_output=True)
        assert wait(lambda: subscriber.mqtt.connected and publisher.mqtt.connected, 15)
        time.sleep(.3)
        assert publisher.mqtt.publish(topic, {"sample":2}, qos=1)
        assert wait(lambda: len(received)>=2)
        time.sleep(.2)
        assert [data["sample"] for data,qos in received] == [1,2]
        publisher.disconnect()
        assert publisher.mqtt.publish(topic, {"sample":3}) is False
    finally:
        subscriber.disconnect()
        publisher.disconnect()


def test_real_v5_registry_binding_one_reply_with_authenticated_sdk(broker):
    _, port, _ = broker
    server, requester = client(broker, source_type="edge"), client(broker, source_type="tele")
    loop = asyncio.new_event_loop()
    thread = threading.Thread(target=loop.run_forever, daemon=True)
    thread.start()
    executed = []
    registry = DriverInterfaceRegistry()
    async def execute(envelope, ctx):
        executed.append(envelope["data"])
        assert ctx.correlation_data and ctx.message.properties.ResponseTopic
        return CommandOutcome.accept()
    registry.add_listener(TopicSpec(namespace="twin",leaf="command",payload_schema_ref="TwinCommandPayload"),
        CallbackGroup(execute), command=CommandArgs("lights"), operation_modes=frozenset(DriverOperationMode))
    binding = RegistryMQTTBinding(server.mqtt, "twin", loop=loop)
    try:
        binding.wire(registry, DriverOperationMode.NO_OP)
        server.mqtt.connect()
        requester.mqtt.connect()
        assert wait(lambda: server.mqtt.connected and requester.mqtt.connected)
        assert binding.poll_connection() is True
        response = requester.mqtt.request_command("twin", "lights", {"pwm":64}, timeout_s=5)
        assert response["status"]=="accepted"
        assert response["contract"]=="twin.command_response.v1"
        assert executed==[{"pwm":64}]
        assert requester.mqtt.request_command("twin", "unknown", timeout_s=5)["status"]=="rejected"
        assert len(executed)==1
        # Mirror the ROS tick restoring event QoS after reconnect.
        subprocess.run(["docker", "stop", broker[0]], check=True, capture_output=True)
        assert wait(lambda: not server.mqtt.connected)
        assert binding.poll_connection() is False
        subprocess.run(["docker", "start", broker[0]], check=True, capture_output=True)
        assert wait(lambda: server.mqtt.connected and requester.mqtt.connected, 15)
        assert binding.poll_connection() is True
        assert requester.mqtt.request_command("twin", "lights", {"pwm":32}, timeout_s=5)["status"]=="accepted"
        assert executed==[{"pwm":64},{"pwm":32}]
    finally:
        binding.close()
        server.disconnect()
        requester.disconnect()
        loop.call_soon_threadsafe(loop.stop)
        thread.join(timeout=2)
        loop.close()


def test_joint_batch_reduces_actual_wire_messages_and_bytes(broker, record_property):
    observer, producer = client(broker, source_type="tele"), client(broker, source_type="edge")
    twin = "27dca72f-0000-4000-8000-000000000001"
    topic = f"isolated/cyberwave/joint/{twin}/update"
    rows = []
    @pass_message
    def receive(payload, message=None):
        rows.append((payload,len(message.payload)))
    try:
        observer.mqtt.connect()
        producer.mqtt.connect()
        assert wait(lambda: observer.mqtt.connected and producer.mqtt.connected)
        observer.mqtt.subscribe(topic, receive, subscriber_key="batch-measure")
        assert wait(lambda: observer.mqtt.is_subscribed(topic))
        positions = {f"joint_{index}": index*.01 for index in range(9)}
        for name,value in positions.items():
            producer.mqtt.update_joint_state(twin,name,position=value,source_type="edge")
        assert wait(lambda: len(rows)==9)
        old_bytes = sum(size for payload,size in rows)
        rows.clear()
        producer.mqtt.update_joints_state(twin,positions,timestamp=time.time(),source_type="edge")
        assert wait(lambda: len(rows)>=1)
        time.sleep(.1)
        assert len(rows)==1
        assert rows[0][0]["positions"]==positions
        assert rows[0][1] < old_bytes
        record_property("per_joint_messages",9)
        record_property("batch_messages",1)
        record_property("per_joint_bytes",old_bytes)
        record_property("batch_bytes",rows[0][1])
    finally:
        observer.disconnect()
        producer.disconnect()
