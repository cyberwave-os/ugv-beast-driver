#!/usr/bin/env python3
"""Create local UGV fixtures and retain them for browser inspection."""
import argparse
import json
from pathlib import Path
import urllib.parse
import urllib.request
import uuid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--api", default="http://localhost:8000/api/v1")
    parser.add_argument("--token-file", type=Path, required=True)
    parser.add_argument("--asset", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    assert urllib.parse.urlparse(args.api).hostname in {"localhost", "127.0.0.1"}, "Local API only"
    token = json.loads(args.token_file.read_text())["token"]
    args.output.mkdir(parents=True, exist_ok=True)
    def api(path, data=None, method=None):
        request = urllib.request.Request(args.api + path,
            data=None if data is None else json.dumps(data).encode(),
            method=method,
            headers={"Authorization": "Bearer " + token, "Content-Type": "application/json"})
        with urllib.request.urlopen(request, timeout=60) as response:
            return json.load(response)
    def save(name, value):
        (args.output / name).write_text(json.dumps(value, indent=2))
    asset = api("/assets/" + args.asset)
    policies = api("/controller-policies")
    controller = next(p for p in policies if p.get("name") == "UGV Beast Controller" and p.get("controller_type") == "teleop")
    environment = api("/environments", {"name": "UGV driver audit " + uuid.uuid4().hex[:8],
        "description": "Disposable local driver audit fixture; owned by UGV tests/e2e/platform_smoke.py"})
    save("environment.json", environment)
    twin = api("/twins", {"name": "UGV driver audit rover", "asset_uuid": args.asset,
        "environment_uuid": environment["uuid"], "controller_policy_uuid": controller["uuid"],
        "fixed_base": False})
    twin = api("/twins/" + twin["uuid"])
    save("twin.json", twin)
    save("asset.json", asset)
    save("controller.json", controller)
    bindings_by_action = {
        "locomotion": [("W", "move_forward"), ("S", "move_backward"),
                       ("A", "turn_left"), ("D", "turn_right"), ("Space", "stop")],
        "sensor-direction": [("ArrowUp", "camera_up"), ("ArrowDown", "camera_down"),
                             ("ArrowLeft", "camera_left"), ("ArrowRight", "camera_right")],
    }
    for action, bindings in bindings_by_action.items():
        path = "/twins/" + twin["uuid"] + "/control-profile/actions/" + action
        draft = api(path)
        configuration = {**draft["configuration"], "version": 3,
            "input_policy_uuids": [controller["uuid"]], "input_mappings": {
                controller["uuid"]: {"kind": "keyboard_commands", "bindings": [
                    {"key": key, "command": command, "actuation": command, "args": {}}
                    for key, command in bindings]}}}
        saved = api(path, {"expected_revision": draft["expected_revision"],
                           "configuration": configuration}, method="PUT")
        save("saved-" + action + ".json", saved)
    inputs = api("/twins/" + twin["uuid"] + "/control-profile/inputs")
    save("inputs.json", inputs)
    snapshot = api("/twins/" + twin["uuid"] + "/control-profile/inputs/prepare",
                   {"expected_revision": inputs["revision"], "mode": "simulate"})
    save("keyboard-simulate-session.json", snapshot)
    environments = api("/environments/templates")
    templates = [e for e in environments if e.get("is_template") and
                 ("ugv" in e.get("name", "").lower() or "llm" in e.get("name", "").lower())]
    save("matching-templates.json", templates)
    sensors = twin.get("capabilities", {}).get("sensors", [])
    result = {"environment_uuid": environment["uuid"], "twin_uuid": twin["uuid"],
        "controller_uuid": controller["uuid"], "sensor_ids": [s.get("id") for s in sensors],
        "controller_assigned": twin.get("controller_policy_uuid") == controller["uuid"],
        "capabilities_sensors_present": bool(sensors),
        "metadata_sensor_declarations_absent": "sensors" not in twin.get("metadata", {}),
        "matching_template_count": len(templates),
        "keyboard_selection_ready": inputs.get("keyboard_selection_ready", False),
        "browser_url": "http://localhost:3000/environments/" + environment["uuid"]}
    save("platform-result.json", result)
    print(json.dumps(result, indent=2))
    assert result["controller_assigned"]
    assert result["capabilities_sensors_present"]
    assert result["metadata_sensor_declarations_absent"]
    assert result["keyboard_selection_ready"]


if __name__ == "__main__":
    main()
