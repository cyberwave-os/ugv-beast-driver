import ast
import asyncio
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace
import typing
from unittest.mock import Mock
from mqtt_bridge import projections
from mqtt_bridge.battery import battery_payload_with_diagnostics
from mqtt_bridge.audio import AudioConfig
from mqtt_bridge.command_transport import TIMEOUT_ERRORS
from cyberwave.sensor.peer_close import close_budget_s


def method(name, **extra):
    path = Path(__file__).parents[1] / "mqtt_bridge_node.py"
    cls = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.ClassDef) and n.name == "MQTTBridgeNode")
    fn = next(n for n in cls.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)) and n.name == name)
    namespace = {**vars(projections), "typing": typing, "time": time, "math": math, "json": json,
                 "asyncio": asyncio, "SimpleNamespace": SimpleNamespace,
                 "battery_payload_with_diagnostics": battery_payload_with_diagnostics, "AudioConfig": AudioConfig,
                 "TIMEOUT_ERRORS": TIMEOUT_ERRORS, "close_budget_s": close_budget_s, **extra}
    from cyberwave.driver import CommandOutcome, DriverOperationMode
    namespace.update(CommandOutcome=CommandOutcome, DriverOperationMode=DriverOperationMode)
    exec(compile(ast.fix_missing_locations(ast.Module(body=[fn], type_ignores=[])), str(path), "exec"), namespace)
    return namespace[name]


def battery_node(msg):
    node = SimpleNamespace(_last_battery_msg=msg, _battery_acquired_at=time.monotonic(),
        _battery_wall_time=123., _disable_all_upstream=False, _ros_state_cache={},
        topic_prefix="local", twin_uuid="twin", get_logger=lambda: Mock(),
        get_parameter=lambda _: SimpleNamespace(value=15.), resolve_ros_topic=lambda value: "/robot" + value,
        publish=Mock(return_value=True))
    node._battery_payload = lambda: method("_battery_payload")(node)
    node._publish_battery_status = lambda: method("_publish_battery_status")(node)
    return node
