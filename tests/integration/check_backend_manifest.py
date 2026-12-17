"""Run inside the backend test container with this checkout mounted read-only."""
import argparse
import json
import yaml
from src.lib.cw_driver_catalog import compile_driver_mqtt_bundle


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest")
    args=parser.parse_args()
    with open(args.manifest) as stream:
        result=compile_driver_mqtt_bundle(yaml.safe_load(stream))
    topics=result["topics"]
    for leaf in ("command","navigate/command","navigate/status","battery/status","telemetry"):
        assert "cyberwave/twin/{twin_uuid}/"+leaf in topics
    supported=result["commands"]["supported"]
    assert {"move_forward","camera_servo","take_photo","lights","stop"} <= set(supported)
    assert not set(supported) & {"gripper","trajectory","sit_down","stand_up","oled_ctrl"}
    print(json.dumps({"topics":len(topics),"commands":len(supported),"compiler":"backend"}))


if __name__=="__main__":
    main()
