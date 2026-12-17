#!/usr/bin/env python3
"""Test a built UGV image with isolated ROS/MQTT and simulated hardware."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile
import uuid


def docker(*args, **kwargs):
    return subprocess.run(["docker", *args], check=kwargs.pop("check", True), **kwargs)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image")
    parser.add_argument("--transport", choices=("sdk",), default="sdk")
    parser.add_argument("--output", type=Path, default=Path("ugv-e2e-results"))
    parser.add_argument("--camera-coordinates", choices=("native", "canonical"), default="native")
    parser.add_argument("--zenoh", action="store_true", help="Qualify optional Zenoh image in the feature probe")
    parser.add_argument("--feature-probe", action="store_true", help="Run installed SDK/API/lifecycle/Nav2 feature suite")
    parser.add_argument("--colab-sdk-flow", action="store_true", help="Run the notebook control sequence against isolated simulated hardware")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    output = args.output.resolve()
    source = Path(__file__).resolve().parent
    run_id = "ugv-audit-" + uuid.uuid4().hex[:10]
    broker, driver = run_id + "-mqtt", run_id + "-driver"
    created = []
    failed = []
    docker("image", "inspect", args.image, stdout=subprocess.DEVNULL)
    with tempfile.TemporaryDirectory(prefix=run_id) as tmp:
        config = Path(tmp)
        (config / "mosquitto.conf").write_text("listener 1883\nallow_anonymous true\npersistence false\n")
        try:
            docker("network", "create", "--internal", run_id, stdout=subprocess.DEVNULL)
            created.append(("network", run_id))
            docker("run", "-d", "--name", broker, "--network", run_id,
                   "--network-alias", "broker", "-v", f"{config}/mosquitto.conf:/mosquitto/config/mosquitto.conf:ro",
                   "eclipse-mosquitto:2", stdout=subprocess.DEVNULL)
            created.append(("container", broker))
            transports = (args.transport,)
            for transport in transports:
                name = driver + "-" + transport
                created.append(("container", name))
                result = docker("run", "--name", name, "--network", run_id,
                    "--entrypoint", "/bin/bash", "-v", f"{source}:/e2e:ro",
                    "-v", f"{output}:/results", "-e", "ROS_DOMAIN_ID=71", "-e", "UGV_E2E_CAMERA_COORDINATES=" + args.camera_coordinates,
                    "-e", "UGV_E2E_ZENOH=" + str(int(args.zenoh)),
                    "-e", "UGV_E2E_COLAB_SDK=" + str(int(args.colab_sdk_flow)),
                    "-e", "CYBERWAVE_MQTT_HOST=broker", "-e", "CYBERWAVE_MQTT_PORT=1883",
                    "-e", "CYBERWAVE_MQTT_USE_TLS=false", "-e", "CYBERWAVE_API_KEY=local-e2e-only",
                    "-e", "CYBERWAVE_BASE_URL=http://127.0.0.1:9",
                    args.image, "-lc", "source /opt/ros/humble/setup.bash && source /home/ws/ugv_ws/install/setup.bash && python3 " + ("/e2e/feature_probe.py" if args.feature_probe else "/e2e/ros_mqtt_probe.py " + transport),
                    check=False)
                if result.returncode:
                    failed.append(transport)
        finally:
            for kind, name in reversed(created):
                subprocess.run(["docker", kind, "rm", *( ["-f"] if kind == "container" else []), name],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print(json.dumps({"image": args.image, "results": str(output), "status": "failed" if failed else "passed", "failed_transports": failed}))
    raise SystemExit(bool(failed))


if __name__ == "__main__":
    main()
