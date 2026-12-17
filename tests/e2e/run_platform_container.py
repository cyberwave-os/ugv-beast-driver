#!/usr/bin/env python3
"""Test the installed driver against a local platform twin."""
import argparse
import json
from pathlib import Path
import subprocess
import uuid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image")
    parser.add_argument("--network", required=True, help="Existing local compose network")
    parser.add_argument("--token-file", type=Path, required=True, help="Task API token JSON")
    parser.add_argument("--twin-file", type=Path, required=True, help="Actual task twin API JSON")
    parser.add_argument("--broker", default="nanomq")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--base-url", default="http://django:8000")
    parser.add_argument("--topic-prefix", default="")
    parser.add_argument("--hold-feedback-seconds", type=float, default=0, help="Keep final pose/joint feedback active for browser observation")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--transport", choices=("sdk",), default="sdk")
    parser.add_argument("--camera-coordinates", choices=("native", "canonical"), default="native")
    args = parser.parse_args()
    for path in (args.token_file, args.twin_file):
        if not path.is_file():
            parser.error("Both token and twin files must exist")
    subprocess.run(["docker", "image", "inspect", args.image], check=True, stdout=subprocess.DEVNULL)
    args.output.mkdir(parents=True, exist_ok=True)
    source = Path(__file__).resolve().parent
    run_id = "ugv-platform-" + uuid.uuid4().hex[:10]
    failures = []
    transports = (args.transport,)
    for transport in transports:
        name = run_id + "-" + transport
        command = ["docker", "run", "--name", name, "--network", args.network,
            "--entrypoint", "/bin/bash", "-v", f"{source}:/e2e:ro",
            "-v", f"{args.token_file.resolve()}:/fixtures/token.json:ro",
            "-v", f"{args.twin_file.resolve()}:/fixtures/twin.json:ro",
            "-v", f"{args.output.resolve()}:/results"]
        environment = {"ROS_DOMAIN_ID": "72", "UGV_E2E_CAMERA_COORDINATES": args.camera_coordinates, "CYBERWAVE_MQTT_HOST": args.broker,
            "CYBERWAVE_MQTT_PORT": str(args.port), "CYBERWAVE_MQTT_USE_TLS": "false",
            "CYBERWAVE_BASE_URL": args.base_url, "CYBERWAVE_MQTT_TOPIC_PREFIX": args.topic_prefix,
            "UGV_E2E_HOLD_SECONDS": str(max(0, args.hold_feedback_seconds)),
            "UGV_E2E_TOKEN_FILE": "/fixtures/token.json", "UGV_E2E_TWIN_FILE": "/fixtures/twin.json"}
        for key, value in environment.items():
            command += ["-e", f"{key}={value}"]
        command += [args.image, "-lc", "source /opt/ros/humble/setup.bash && source /home/ws/ugv_ws/install/setup.bash && python3 /e2e/ros_mqtt_probe.py " + transport]
        try:
            result = subprocess.run(command)
            if result.returncode:
                failures.append(transport)
        finally:
            subprocess.run(["docker", "container", "rm", "-f", name],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print(json.dumps({"image": args.image, "failed_transports": failures,
                      "results": str(args.output.resolve())}))
    raise SystemExit(bool(failures))


if __name__ == "__main__":
    main()
