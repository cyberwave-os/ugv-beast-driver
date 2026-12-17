from types import SimpleNamespace
from unittest.mock import Mock
import pytest
import mqtt_bridge.cyberwave_mqtt_adapter as adapter_module


@pytest.mark.parametrize("username", [None, "cwh_explicit_local_test"])
def test_sdk_constructor_receives_only_explicit_username(monkeypatch, username):
    mqtt = Mock(topic_prefix="")
    factory = Mock(return_value=SimpleNamespace(mqtt=mqtt))
    monkeypatch.setattr(adapter_module, "Cyberwave", factory)
    adapter_module.CyberwaveAdapter(api_token="test-token-only", mqtt_username=username)
    if username is None:
        assert "mqtt_username" not in factory.call_args.kwargs
    else:
        assert factory.call_args.kwargs["mqtt_username"] == username
    assert factory.call_args.kwargs["source_type"] == "edge"
    mqtt.connect.assert_called_once()


def test_adapter_preserves_native_message_and_subscription_options():
    mqtt = Mock(topic_prefix="local/")
    adapter = adapter_module.CyberwaveAdapter(client=SimpleNamespace(mqtt=mqtt), auto_connect=False)
    callback = Mock()
    adapter.subscribe("local/command", callback, qos=1, no_local=True, subscriber_key="driver")
    topic, handler = mqtt.subscribe.call_args.args
    assert topic == "local/command"
    assert mqtt.subscribe.call_args.kwargs == dict(qos=1, no_local=True, subscriber_key="driver")
    message = object()
    handler({"command": "stop"}, message)
    callback.assert_called_once_with(topic, {"command": "stop"}, message)
    mqtt.connect.assert_not_called()


def test_adapter_keeps_dict_and_v5_properties_for_sdk():
    mqtt = Mock(topic_prefix="")
    adapter = adapter_module.CyberwaveAdapter(client=SimpleNamespace(mqtt=mqtt), auto_connect=False)
    payload, properties = {"value": 1}, object()
    adapter.publish("topic", payload, 1, properties=properties)
    mqtt.publish.assert_called_once_with("topic", payload, 1, properties=properties)
