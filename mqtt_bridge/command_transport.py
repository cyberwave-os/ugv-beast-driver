"""Bind the SDK command registry with correlated MQTT v5 replies."""
import asyncio
import concurrent.futures
import inspect
import logging
from cyberwave.driver import CommandRequest
from cyberwave.driver.command_response import invoke_command_listener
from cyberwave.driver.interface.registry import resolve_topic_path
from cyberwave.mqtt import pass_message

logger = logging.getLogger(__name__)
# Distinct classes on the image's Python 3.10; one class from 3.11.
TIMEOUT_ERRORS = (TimeoutError, asyncio.TimeoutError, concurrent.futures.TimeoutError)


class RegistryMQTTBinding:
    def __init__(self, mqtt, twin_uuid, *, loop, qos=1):
        self.mqtt, self.twin_uuid, self.loop, self.qos = mqtt, twin_uuid, loop, qos
        self.topics = set()
        self.event_topics = set()
        self._connected = bool(mqtt.connected)
        self._closed = False

    def wire(self, registry, mode):
        table = registry.command_dispatch_table(mode)
        prefix = self.mqtt.topic_prefix
        topic = f"{prefix}cyberwave/twin/{self.twin_uuid}/command"

        async def dispatch(envelope, message):
            if self._closed:
                return
            envelope = envelope if isinstance(envelope, dict) else {}
            ctx = CommandRequest.from_message(self.mqtt, message, envelope, twin_uuid=self.twin_uuid)
            name = envelope.get("command")
            group = table.get(name) if isinstance(name, str) else None
            if group is None:
                ctx.reject("Unknown or missing command")
            else:
                try:
                    await invoke_command_listener(group.callback, envelope, ctx)
                except TIMEOUT_ERRORS:
                    ctx.timeout()
                except Exception:
                    logger.exception("Driver command failed")
                    ctx.reject("Command execution failed")

        def schedule(coroutine):
            if self._closed or not self.loop.is_running():
                coroutine.close()
                return
            try:
                future = asyncio.run_coroutine_threadsafe(coroutine, self.loop)
            except RuntimeError:
                coroutine.close()
                return
            def completed(done):
                if done.cancelled():
                    return
                try:
                    done.result()
                except Exception:
                    logger.exception("Driver MQTT listener failed")
            future.add_done_callback(completed)

        @pass_message
        def command(envelope, message=None):
            schedule(dispatch(envelope, message))
        self.mqtt.subscribe(topic, command, qos=self.qos, subscriber_key="ugv:commands")
        self.topics.add(topic)
        self.event_topics.add(topic)
        for entry in registry.non_command_listeners_for_mode(mode):
            if not entry.topic.enable_mqtt:
                continue
            path = resolve_topic_path(entry.topic, self.twin_uuid, prefix=prefix)
            async def invoke(data, callback=entry.callbacks.callback):
                if self._closed or not isinstance(data, dict):
                    return
                result = callback(data)
                if inspect.isawaitable(result):
                    await result
            def listener(data, invoke=invoke):
                schedule(invoke(data))
            joint_stream = entry.topic.namespace == "joint" and entry.topic.leaf == "update"
            # SDK 0.7.4 rejects QoS > 0 with no_local; setpoints use QoS 0.
            self.mqtt.subscribe(path, listener, qos=0 if joint_stream else self.qos,
                subscriber_key=f"ugv:{path}", no_local=joint_stream)
            self.topics.add(path)
            if not joint_stream:
                self.event_topics.add(path)

    def poll_connection(self):
        """Restore event QoS lost during SDK 0.7.4 reconnects."""
        if self._closed:
            return None
        connected = bool(self.mqtt.connected)
        if connected == self._connected:
            return None
        self._connected = connected
        if connected:
            for topic in tuple(self.event_topics):
                if self._closed:
                    break
                self.mqtt.subscribe(topic, qos=self.qos)
        return connected

    def close(self):
        self._closed = True
        for topic in self.topics:
            self.mqtt.unsubscribe(topic)
        self.topics.clear()
        self.event_topics.clear()
