import math
import time
import threading


_LIPO_3S_EMPTY_VOLTAGE = 9.0
_LIPO_3S_FULL_VOLTAGE = 12.6

_diagnostics_lock = threading.Lock()


def _finite(value):
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def battery_payload(message, *, timestamp=None):
    stamp = _finite(time.time() if timestamp is None else timestamp)
    if stamp is None or message is None:
        return None
    if hasattr(message, "voltage"):
        fraction = _finite(getattr(message, "percentage", None))
        if fraction is None or not 0 <= fraction <= 1:
            return None
        percentage = fraction * 100.0
        voltage = _finite(message.voltage)
    elif hasattr(message, "data"):
        voltage = _finite(message.data)
        if voltage is None or voltage <= 0:
            return None
        fraction = (voltage - _LIPO_3S_EMPTY_VOLTAGE) / (
            _LIPO_3S_FULL_VOLTAGE - _LIPO_3S_EMPTY_VOLTAGE
        )
        percentage = max(0.0, min(100.0, fraction * 100.0))
    else:
        return None
    payload = {"source_type": "edge", "timestamp": stamp, "percentage": percentage}
    if voltage is not None and voltage > 0:
        payload["voltage"] = voltage
    return payload


def battery_payload_with_diagnostics(node, message):
    payload = battery_payload(message)
    with _diagnostics_lock:
        invalid = message is not None and payload is None
        was_invalid = getattr(node, '_battery_reading_invalid', False) is True
        if invalid and not was_invalid:
            requirement = (
                'BatteryState percentage must be a finite 0–1 fraction; no voltage fallback is used.'
                if hasattr(message, 'voltage') else
                'Float32 voltage must be finite and positive for the 3S LiPo estimate.'
            )
            node.get_logger().warning(
                'Battery telemetry suppressed: invalid percentage or voltage '
                f'(voltage={_finite(getattr(message, "voltage", getattr(message, "data", None)))}). '
                f'{requirement}'
            )
        elif payload is not None and was_invalid:
            node.get_logger().info('Valid battery telemetry resumed')
        node._battery_reading_invalid = invalid
    return payload
