"""Delegate MQTT transport to the Cyberwave SDK."""
from __future__ import annotations

import json
from cyberwave import Cyberwave
from cyberwave.constants import SOURCE_TYPE_EDGE as SOURCE_TYPE_EDGE, SOURCE_TYPE_TELE as SOURCE_TYPE_TELE
from cyberwave.mqtt import pass_message


class CyberwaveAdapter:
    def __init__(self, broker="mqtt.cyberwave.com", port=8883, api_token=None,
                 base_url=None, mqtt_use_tls=None, topic_prefix="", auto_connect=True,
                 logger=None, loop=None, mqtt_username=None, *, client=None, workspace_id=None):
        options = {"mqtt_username": mqtt_username} if mqtt_username else {}
        self._cw = client or Cyberwave(
            api_key=api_token, base_url=base_url, mqtt_host=broker, mqtt_port=port,
            mqtt_use_tls=(port == 8883 if mqtt_use_tls is None else mqtt_use_tls),
            topic_prefix=topic_prefix, source_type=SOURCE_TYPE_EDGE, **options,
            workspace_id=workspace_id,
        )
        self.topic_prefix = self._cw.mqtt.topic_prefix
        if auto_connect:
            self._cw.mqtt.connect()

    @property
    def sdk_mqtt(self):
        return self._cw.mqtt

    @property
    def connected(self):
        return self.sdk_mqtt.connected

    def publish(self, topic, payload, qos=0, *, properties=None):
        if isinstance(payload, str):
            try:
                payload = json.loads(payload)
            except (ValueError, TypeError):
                pass
        return self.sdk_mqtt.publish(topic, payload, qos, properties=properties)

    def subscribe(self, topic, on_message, qos=0, *, subscriber_key=None, no_local=False):
        @pass_message
        def handler(data, message=None):
            return on_message(topic, data, message)
        return self.sdk_mqtt.subscribe(topic, handler, qos=qos,
            subscriber_key=subscriber_key or f"ugv:{topic}", no_local=no_local)

    def update_joint_state(self, twin_uuid, joint_name, **kwargs):
        return self.sdk_mqtt.update_joint_state(twin_uuid, joint_name,
            source_type=kwargs.pop("source_type", SOURCE_TYPE_EDGE), **kwargs)

    def update_joints_state(self, twin_uuid, joint_positions, source_type=SOURCE_TYPE_EDGE, **kwargs):
        return self.sdk_mqtt.update_joints_state(twin_uuid, joint_positions,
            source_type=source_type, **kwargs)

    def publish_position(self, twin_uuid, position, rotation=None, source_type=SOURCE_TYPE_EDGE):
        self.sdk_mqtt.update_twin_position(twin_uuid, position)
        if rotation is not None:
            self.sdk_mqtt.update_twin_rotation(twin_uuid, rotation)

    def update_twin_position(self, twin_uuid, position):
        return self.sdk_mqtt.update_twin_position(twin_uuid, position)

    def update_twin_rotation(self, twin_uuid, rotation):
        return self.sdk_mqtt.update_twin_rotation(twin_uuid, rotation)

    def twin(self, twin_uuid):
        return self._cw.twins.get(twin_uuid)

    def disconnect(self):
        return self._cw.disconnect()
