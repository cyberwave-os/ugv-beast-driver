import ast
import importlib
import json
from pathlib import Path
from types import SimpleNamespace
import time
import typing
from unittest.mock import Mock

import pytest

from mqtt_bridge.plugins.command_handler_base import CommandHandler

def battery_handler():
    path = Path(__file__).resolve().parents[1] / "plugins/ugv_beast_command_handler.py"
    cls = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.ClassDef) and n.name == "BatteryCheckHandler")
    ns = dict(CommandHandler=CommandHandler, Optional=typing.Optional, Dict=typing.Dict, Any=typing.Any, time=time, json=json)
    try:
        ns["battery_payload_with_diagnostics"] = importlib.import_module("mqtt_bridge.battery").battery_payload_with_diagnostics
    except ModuleNotFoundError:
        pass
    exec(compile(ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[])), str(path), "exec"), ns)
    return ns["BatteryCheckHandler"]


Float32 = type('Float32', (), {})
BatteryState = type('BatteryState', (), {})


def message(kind, value, voltage=11.7):
    msg = kind()
    if kind is Float32:
        msg.data = value
    else:
        msg.percentage, msg.voltage = value, voltage
    return msg


from mqtt_bridge.tests.node_methods import method, battery_node


def node(msg, adapter):
    return battery_node(msg)


def published(n):
    return [(call.args[0], call.args[1]) for call in n.publish.call_args_list]


@pytest.mark.parametrize('adapter', [True, False])
@pytest.mark.parametrize('path', ['periodic', 'command', 'acquisition'])
@pytest.mark.parametrize('kind,value,expected', [(Float32, 10.8, 50), (BatteryState, .75, 75)])
def test_battery_percent_and_topic(adapter, path, kind, value, expected):
    msg = message(kind, value)
    n = node(msg, adapter)
    if path == 'periodic':
        method('_publish_battery_status')(n)
    elif path == 'command':
        assert battery_handler()(n).handle({})
    else:
        payload = method('_battery_from_ros')(n, msg)
        assert payload['percentage'] == pytest.approx(expected)
        return
    rows = published(n)
    assert len(rows) == 1
    topic, payload = rows[0]
    assert topic == 'localcyberwave/twin/twin/battery/status'
    assert payload['percentage'] == pytest.approx(expected)
    assert payload['source_type'] == 'edge'
    assert payload['timestamp'] > 0


@pytest.mark.parametrize('adapter', [True, False])
@pytest.mark.parametrize('kind,value', [(Float32, float('nan')), (Float32, float('inf')),
                                       (BatteryState, float('nan')), (BatteryState, -1),
                                       (BatteryState, 1.1)])
def test_unknown_battery_never_publishes_reading(adapter, kind, value):
    n = node(message(kind, value), adapter)
    method('_publish_battery_status')(n)
    battery_handler()(n).handle({})
    assert not any(topic.endswith('/battery/status') for topic, _ in published(n))


@pytest.mark.parametrize('adapter', [True, False])
@pytest.mark.parametrize('value,expected', [(10.8, 50), (float('nan'), None)])
def test_actual_ros_callback_uses_contract_and_suppresses_invalid(adapter, value, expected):
    n = node(message(Float32, value), adapter)
    n._ros_state_cache = {}
    n._ros2mqtt_custom_intervals = {}
    n._ros2mqtt_rate_interval = 0
    payload = method('_battery_from_ros')(n, n._last_battery_msg)
    if payload is not None:
        n.publish('localcyberwave/twin/twin/battery/status', payload)
    rows = published(n)
    if expected is None:
        assert rows == []
    else:
        assert len(rows) == 1
        assert rows[0][1]['percentage'] == pytest.approx(expected)


@pytest.mark.parametrize('adapter', [True, False])
def test_missing_reading_reports_command_error_not_battery(adapter):
    n = node(None, adapter)
    assert not battery_handler()(n).handle({})
    assert published(n) == []


def test_helper_uses_finite_contract_values_and_preserves_voltage_estimate():
    from mqtt_bridge.battery import battery_payload
    for voltage, percentage in [(8.5, 0), (9, 0), (10.8, 50), (12.6, 100), (13, 100)]:
        payload = battery_payload(message(Float32, voltage), timestamp=123.)
        assert payload['percentage'] == pytest.approx(percentage)
        json.dumps(payload, allow_nan=False)
    for invalid in [float('nan'), float('inf'), -float('inf')]:
        assert battery_payload(message(Float32, 11), timestamp=invalid) is None
        payload = battery_payload(message(BatteryState, .75, invalid), timestamp=123.)
        assert 'voltage' not in payload
        assert payload['percentage'] == 75
    assert battery_payload(message(BatteryState, None)) is None
    assert battery_payload(message(Float32, 0)) is None
    assert battery_payload(message(Float32, -12)) is None


def test_battery_payload_validates_against_formal_schema():
    from mqtt_bridge.battery import battery_payload
    import jsonschema
    schema_path = Path(__file__).resolve().parents[4] / 'cyberwave-contracts/cyberwave_contracts/schemas/twin.battery.v1.schema.json'
    if not schema_path.exists():
        pytest.skip('Monorepo contracts checkout unavailable')
    schema = json.loads(schema_path.read_text())
    for msg in [message(Float32, v) for v in (8.5, 9., 10.8, 12.6, 13.)] + [message(BatteryState, .75, float('nan'))]:
        jsonschema.validate(battery_payload(msg, timestamp=123.), schema)


@pytest.mark.parametrize('value', [float('nan'), 50])
def test_invalid_percentage_warns_once_and_recovers(value):
    from mqtt_bridge.battery import battery_payload_with_diagnostics
    n = node(message(BatteryState, value), True)
    log = Mock()
    n.get_logger = lambda: log
    method('_publish_battery_status')(n)
    battery_handler()(n).handle({})
    log.warning.assert_called_once()
    assert '11.7' in log.warning.call_args.args[0]
    assert not any(topic.endswith('/battery/status') for topic, _ in published(n))
    assert battery_payload_with_diagnostics(n, message(BatteryState, .5))['percentage'] == 50
    log.info.assert_called_once()
    assert battery_payload_with_diagnostics(n, message(BatteryState, value)) is None
    assert log.warning.call_count == 2


def test_concurrent_invalid_readings_warn_once():
    from concurrent.futures import ThreadPoolExecutor
    from threading import Barrier
    from mqtt_bridge.battery import battery_payload_with_diagnostics
    n = node(message(BatteryState, float('nan')), True)
    log = Mock()
    log.warning.side_effect = lambda *_: time.sleep(.02)
    n.get_logger = lambda: log
    barrier = Barrier(8)
    def publish(_):
        barrier.wait()
        return battery_payload_with_diagnostics(n, n._last_battery_msg)
    with ThreadPoolExecutor(max_workers=8) as pool:
        assert list(pool.map(publish, range(8))) == [None] * 8
    log.warning.assert_called_once()


@pytest.mark.parametrize('kind,requirement', [(BatteryState, 'no voltage fallback'), (Float32, '3S LiPo estimate')])
def test_invalid_battery_diagnostic_matches_input_type(kind, requirement):
    from mqtt_bridge.battery import battery_payload_with_diagnostics
    log = Mock()
    n = SimpleNamespace(get_logger=lambda: log)
    assert battery_payload_with_diagnostics(n, message(kind, float('nan'))) is None
    log.warning.assert_called_once()
    assert requirement in log.warning.call_args.args[0]
