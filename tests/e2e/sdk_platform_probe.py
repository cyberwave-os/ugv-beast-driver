import json
from pathlib import Path
import sys
import threading
import time
from importlib.metadata import version

import paho.mqtt.client as mqtt
from cyberwave import Cyberwave
from cyberwave.mqtt_identity import mqtt_username_for_token


def main():
    token = json.loads(Path(sys.argv[1]).read_text())["token"]
    assert token.startswith("cw_"), "Use a local workspace-scoped API token, not a browser login token"
    fixture = json.loads(Path(sys.argv[2]).read_text())
    result_path = Path(sys.argv[3])
    topic = "cyberwave/twin/" + fixture["twin_uuid"] + "/command"
    messages = []
    ready = threading.Event()
    observer = mqtt.Client(client_id="ugv-local-sdk-audit")
    username = mqtt_username_for_token(token)
    observer.username_pw_set(username, token)
    def on_connect(client, userdata, flags, rc):
        if rc == 0:
            client.subscribe(topic, qos=1)
            ready.set()
    observer.on_connect = on_connect
    observer.on_message = lambda c, u, m: messages.append(json.loads(m.payload))
    observer.connect("host.docker.internal", 1883)
    observer.loop_start()
    assert ready.wait(10), "Local MQTT observer did not connect"
    client = Cyberwave(api_key=token, base_url="http://host.docker.internal:8000",
        mqtt_host="host.docker.internal", mqtt_port=1883, mqtt_use_tls=False)
    try:
        robot = client.twin(twin_id=fixture["twin_uuid"])
        client.affect("live")
        client.mqtt.connect()
        time.sleep(1)
        robot.commands.move_forward()
        time.sleep(.2)
        robot.commands.stop()
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and len(messages) < 2:
            time.sleep(.1)
        commands = [m.get("command") for m in messages]
        result = {"sdk_version": version("cyberwave"), "twin_uuid": fixture["twin_uuid"],
            "automatic_sdk_token_username": True,
            "commands": messages, "lookup_passed": True,
            "command_roundtrip_passed": "move_forward" in commands and "stop" in commands
                and all(m.get("source_type") == "tele" for m in messages)}
        result_path.write_text(json.dumps(result, indent=2))
        print(json.dumps({k: v for k, v in result.items() if k != "commands"}))
        assert result["command_roundtrip_passed"]
    finally:
        observer.disconnect()
        observer.loop_stop()
        client.mqtt.disconnect()


if __name__ == "__main__":
    main()
