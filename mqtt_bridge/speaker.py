"""Onboard speaker playback (operator talk-down) through SDK 0.7.4."""
from __future__ import annotations

import asyncio
from dataclasses import dataclass, replace
import logging
import os
import time

from .audio import match_audio_device
from .edge_driver_env import parse_bool_env, resolve_ice_servers

#: Keep in sync with ``cyberwave.sensor.speaker.SPEAKER_SENSOR_TYPES``.
SPEAKER_TYPES = frozenset({"speaker", "loudspeaker", "speakerphone", "audio_out"})
logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class SpeakerConfig:
    sensor_name: str = "speaker"
    sensor_id: str = "speaker"
    enabled: bool = False
    device: str = "default"
    channels: int = 2
    sample_rate: int = 48000
    bit_depth: int = 16
    volume: float = 0.8

    @classmethod
    def from_snapshot(cls, snapshot, environ=None):
        """Stream format from the sensor; enable_speaker, speaker_audio_device and
        audio_volume from twin metadata (enable_audio/audio_device are the microphone's)."""
        env = os.environ if environ is None else environ
        sensor = next((s for s in snapshot.sensors if s.type in SPEAKER_TYPES), None)
        if sensor is None:
            return cls()
        params = sensor.parameters
        def setting(name, default):
            return env.get("CYBERWAVE_METADATA_" + name.upper(), snapshot.metadata.get(name, default))
        enabled = parse_bool_env(str(setting("enable_speaker", True)))
        if enabled is None:
            raise ValueError("enable_speaker must be true or false")
        channels = int(params.get("audio_channels", 2))
        sample_rate = int(params.get("audio_sample_rate", 48000))
        bit_depth = int(params.get("audio_bit_depth", 16))
        if channels not in (1, 2) or sample_rate != 48000 or bit_depth not in (16, 24, 32):
            raise ValueError("UGV speaker requires 48 kHz mono or stereo, 16/24/32-bit playback")
        volume = float(setting("audio_volume", 0.8))
        if not 0.0 <= volume <= 1.0:
            raise ValueError("audio_volume must be between 0 and 1")
        return cls(sensor_name=sensor.name, sensor_id=sensor.id, enabled=enabled,
                   device=str(setting("speaker_audio_device", "default")), channels=channels,
                   sample_rate=sample_rate, bit_depth=bit_depth, volume=volume)


class _Deinterleaved:
    """SDK 0.7.4 drops packed stereo frames from aiortc; hand them over as (samples, channels).
    Fixed in the SDK source; remove with the next SDK bump."""

    def __init__(self, frame):
        self._frame = frame

    def __getattr__(self, name):
        return getattr(self._frame, name)

    def to_ndarray(self):
        array = self._frame.to_ndarray()
        channels = len(getattr(getattr(self._frame, "layout", None), "channels", ()) or ())
        if array.ndim == 2 and array.shape[0] == 1 and channels > 1 and array.shape[1] % channels == 0:
            return array.reshape(-1, channels)
        return array


class _DeinterleavedTrack:
    def __init__(self, track):
        self._track = track

    def __getattr__(self, name):
        return getattr(self._track, name)

    async def recv(self):
        frame = await self._track.recv()
        return None if frame is None else _Deinterleaved(frame)


def output_device(selector, channels, sample_rate):
    from cyberwave.sensor.speaker import check_host_speaker_settings, list_host_sound_devices
    device = match_audio_device(*list_host_sound_devices(kind="output"), selector)
    if device is None:
        raise ValueError("Audio output is missing or ambiguous; set speaker_audio_device")
    if device["max_output_channels"] < channels:
        raise ValueError(f"Audio output does not provide {channels} playback channels")
    check_host_speaker_settings(device=device["index"], sample_rate=sample_rate, channels=channels)
    return device["index"]


class UGVSpeaker:
    def __init__(self, config, mqtt, twin_uuid):
        self.config, self.mqtt, self.twin_uuid = config, mqtt, twin_uuid
        self._lock = asyncio.Lock()
        self._playback = self._streamer = self._task = None
        self._revision = 0

    @property
    def active(self):
        return self._task is not None and not self._task.done()

    async def start(self):
        config = self.config
        if not config.enabled:
            raise ValueError("Speaker disabled by enable_speaker")
        revision = self._revision
        async with self._lock:
            if self.active:
                return True
            await self._close()
            from cyberwave.sensor.speaker import HostSpeakerCapture, SpeakerAudioStreamer
            playback = streamer = None
            try:
                device = await asyncio.to_thread(output_device, config.device, config.channels, config.sample_rate)
                playback = HostSpeakerCapture(sample_rate=config.sample_rate, channels=config.channels,
                                              device_index=device, bit_depth=config.bit_depth)
                await asyncio.to_thread(playback.start)
                playback.set_volume(config.volume)
                if revision != self._revision:
                    return False
                streamer = SpeakerAudioStreamer(self.mqtt, twin_uuid=self.twin_uuid,
                    speaker_name=config.sensor_name, sample_rate=config.sample_rate,
                    layout="stereo" if config.channels == 2 else "mono", channels=config.channels,
                    bit_depth=config.bit_depth, recording=False, turn_servers=resolve_ice_servers(),
                    auto_reconnect=True, enable_health_check=False, playback=playback)
                # The registry owns /command; start_audio belongs to the microphone.
                streamer._subscribe_to_commands = lambda *args, **kwargs: None
                # Private SDK hook for the stereo workaround above; remove both with the next SDK bump.
                drain = streamer._drain_remote_track
                async def drain_deinterleaved(track, push):
                    return await drain(_DeinterleavedTrack(track), push)
                streamer._drain_remote_track = drain_deinterleaved
                self._playback, self._streamer = playback, streamer
                self._task = asyncio.create_task(streamer.run_with_auto_reconnect(subscribe_to_commands=False))
                return True
            finally:
                if playback is not None and streamer is None:
                    await asyncio.to_thread(playback.stop)

    async def stop(self):
        self._revision += 1
        async with self._lock:
            await self._close()

    async def _close(self):
        playback, streamer, task = self._playback, self._streamer, self._task
        self._playback = self._streamer = self._task = None
        try:
            if task:
                task.cancel()
                try:
                    await task
                except asyncio.CancelledError:
                    pass
                except Exception:
                    logger.exception("Speaker signaling task failed")
        finally:
            try:
                if streamer:
                    await streamer.stop()
            finally:
                if playback:
                    await asyncio.to_thread(playback.stop)

    def set_volume(self, volume):
        volume = float(volume)
        if not 0.0 <= volume <= 1.0:
            raise ValueError("volume must be between 0 and 1")
        self.config = replace(self.config, volume=volume)
        if self._playback is not None:
            self._playback.set_volume(volume)
        return volume

    async def command(self, name, data=None):
        try:
            if name == "start_speaker":
                if not await self.start():
                    raise RuntimeError("Speaker start was superseded by stop")
            elif name == "stop_speaker":
                await self.stop()
            else:
                volume = self.set_volume((data or {}).get("volume"))
        except Exception:
            self.status(name, "error")
            raise
        self.status(name, "ok", volume=volume if name == "set_volume" else None)

    def status(self, name, status, volume=None):
        payload = {"type": {"start_speaker": "speaker_started", "stop_speaker": "speaker_stopped"}.get(name, name),
                   "status": status, "sensor": self.config.sensor_id, "source_type": "edge", "timestamp": time.time()}
        if volume is not None:
            payload["volume"] = volume
        self.mqtt.publish(f"{self.mqtt.topic_prefix}cyberwave/twin/{self.twin_uuid}/{name}/status", payload)

    def health(self):
        if not self.config.enabled or not self.active:
            return {}
        pc = getattr(self._streamer, "pc", None)
        healthy = bool(self._playback and self._playback.is_running and pc and pc.connectionState == "connected")
        return {self.config.sensor_id: {
            "connection_state": getattr(pc, "connectionState", "closed"),
            "ice_connection_state": getattr(pc, "iceConnectionState", "closed"),
            "is_healthy": healthy, "is_stale": not healthy,
            "stream_config": {"kind": "speaker", "sample_rate_hz": self.config.sample_rate,
                              "channels": self.config.channels, "volume": self.config.volume},
        }}
