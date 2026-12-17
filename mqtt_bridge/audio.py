"""Onboard USB microphone capture and WebRTC through SDK 0.7.4."""
from __future__ import annotations

import asyncio
from dataclasses import dataclass
import logging
import os
import time

from .edge_driver_env import parse_bool_env, resolve_ice_servers

AUDIO_TYPES = {"audio", "audio_mono", "audio_stereo", "mic", "microphone", "audio_in"}
logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class AudioConfig:
    sensor_name: str = "audio"
    sensor_id: str = "audio"
    enabled: bool = False
    device: str = "default"
    channels: int = 2
    sample_rate: int = 48000

    @classmethod
    def from_snapshot(cls, snapshot, environ=None):
        env = os.environ if environ is None else environ
        sensor = next((s for s in snapshot.sensors if s.type in AUDIO_TYPES), None)
        if sensor is None:
            return cls()
        params = sensor.parameters
        def setting(name, default):
            return env.get("CYBERWAVE_METADATA_" + name.upper(), snapshot.metadata.get(name, params.get(name, default)))
        enabled = parse_bool_env(str(setting("enable_audio", True)))
        if enabled is None:
            raise ValueError("CYBERWAVE_METADATA_ENABLE_AUDIO must be true or false")
        channels = int(setting("audio_channels", 2))
        sample_rate = int(setting("audio_sample_rate", 48000))
        if channels not in (1, 2) or sample_rate != 48000:
            raise ValueError("UGV microphone requires 48 kHz mono or stereo capture")
        return cls(sensor_name=sensor.name, sensor_id=sensor.id, enabled=enabled,
                   device=str(setting("audio_device", "default")), channels=channels, sample_rate=sample_rate)


def match_audio_device(devices, default, selector):
    """The one device ``selector`` names ("default", an index, or a name), else None."""
    if selector == "default":
        matches = [d for d in devices if d["index"] == default]
    elif selector.isdecimal():
        matches = [d for d in devices if d["index"] == int(selector)]
    else:
        matches = [d for d in devices if d["name"].casefold() == selector.casefold()]
        if not matches:
            matches = [d for d in devices if selector.casefold() in d["name"].casefold()]
    return matches[0] if len(matches) == 1 else None


def input_device(selector, channels):
    from cyberwave.sensor.microphone import list_host_microphone_devices, check_host_microphone_settings
    device = match_audio_device(*list_host_microphone_devices(), selector)
    if device is None:
        raise ValueError("Audio input is missing or ambiguous; set CYBERWAVE_METADATA_AUDIO_DEVICE")
    if device["max_input_channels"] < channels:
        raise ValueError(f"Audio input does not provide {channels} capture channels")
    check_host_microphone_settings(device=device["index"], sample_rate=48000, channels=channels)
    return device["index"]


class UGVMicrophone:
    def __init__(self, config, mqtt, twin_uuid):
        self.config, self.mqtt, self.twin_uuid = config, mqtt, twin_uuid
        self._lock = asyncio.Lock()
        self._capture = self._streamer = self._task = None
        self._revision = 0
        self._last_chunk_at = 0.0

    @property
    def active(self):
        return self._task is not None and not self._task.done()

    async def start(self):
        config = self.config
        if not config.enabled:
            raise ValueError("Microphone disabled by enable_audio")
        revision = self._revision
        async with self._lock:
            if self.active:
                return True
            await self._close()
            from cyberwave.sensor.microphone import HostMicrophoneCapture, MicrophoneAudioStreamer
            capture = streamer = None
            try:
                device = await asyncio.to_thread(input_device, config.device, config.channels)
                capture = HostMicrophoneCapture(device_index=device, channels=config.channels,
                    sample_rate=config.sample_rate,
                    on_chunk=lambda _: setattr(self, "_last_chunk_at", time.monotonic()))
                opening = asyncio.create_task(asyncio.to_thread(capture.start))
                try:
                    await asyncio.shield(opening)
                except asyncio.CancelledError:
                    await opening
                    raise
                if revision != self._revision:
                    return False
                streamer = MicrophoneAudioStreamer(self.mqtt, capture.get_audio, twin_uuid=self.twin_uuid,
                    mic_name=config.sensor_name, sample_rate=config.sample_rate,
                    layout="stereo" if config.channels == 2 else "mono", recording=False,
                    turn_servers=resolve_ice_servers(), auto_reconnect=True, enable_health_check=False)
                self._capture, self._streamer = capture, streamer
                # The driver registry owns commands; audio stop must preserve rover operation mode.
                self._task = asyncio.create_task(streamer.run_with_auto_reconnect(subscribe_to_commands=False))
                return True
            finally:
                if capture is not None and streamer is None:
                    await asyncio.to_thread(capture.stop)

    async def stop(self):
        self._revision += 1
        async with self._lock:
            await self._close()

    async def _close(self):
        capture, streamer, task = self._capture, self._streamer, self._task
        self._capture = self._streamer = self._task = None
        self._last_chunk_at = 0.0
        if capture:
            await asyncio.to_thread(capture.stop)
        try:
            if task:
                task.cancel()
                try:
                    await task
                except asyncio.CancelledError:
                    pass
                except Exception:
                    logger.exception("Microphone signaling task failed")
        finally:
            if streamer:
                await streamer.stop()

    async def command(self, name):
        try:
            if name == "start_audio":
                if not await self.start():
                    raise RuntimeError("Microphone start was superseded by stop")
            else:
                await self.stop()
        except Exception:
            self.status(name, "error")
            raise
        self.status(name, "ok")

    def status(self, name, status):
        self.mqtt.publish(f"{self.mqtt.topic_prefix}cyberwave/twin/{self.twin_uuid}/{name}/status",
            {"type": "audio_started" if name == "start_audio" else "audio_stopped",
             "status": status, "source_type": "edge", "timestamp": time.time()})

    def health(self):
        if not self.config.enabled:
            return {}
        streamer = self._streamer
        pc = getattr(streamer, "pc", None)
        track = getattr(streamer, "streamer", None)
        healthy = bool(self._capture and self._capture.is_running and pc and pc.connectionState == "connected"
                       and time.monotonic() - self._last_chunk_at < 2)
        return {self.config.sensor_id: {
            "connection_state": getattr(pc, "connectionState", "closed"),
            "ice_connection_state": getattr(pc, "iceConnectionState", "closed"),
            "is_healthy": healthy, "is_stale": not healthy,
            "frames_sent": getattr(track, "frame_count", 0),
            "stream_config": {"kind": "audio", "sample_rate_hz": self.config.sample_rate,
                              "channels": self.config.channels, "codec": "opus"},
        }}
