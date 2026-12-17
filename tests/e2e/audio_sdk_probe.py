"""Real MQTT v5 and WebRTC stereo audio, with a synthetic PortAudio device."""
import argparse
import asyncio
from dataclasses import replace
import json
from pathlib import Path
import threading
from types import SimpleNamespace as NS
import uuid
from unittest.mock import patch

import numpy as np
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription
from cyberwave import Cyberwave
from cyberwave.driver import CommandOutcome, DriverInterfaceRegistry, DriverOperationMode
from cyberwave.sensor import microphone

from mqtt_bridge.audio import AudioConfig, UGVMicrophone
from mqtt_bridge.command_transport import RegistryMQTTBinding
from mqtt_bridge.interface import declare_interface


class SyntheticInput:
    opened = closed = 0

    def __init__(self, *, callback, channels, samplerate, blocksize, **_):
        assert channels == 2 and samplerate == 48000 and blocksize == 960
        self.callback = callback
        self.stopped = threading.Event()
        self.thread = None

    def start(self):
        type(self).opened += 1
        def capture():
            phase = 0
            while not self.stopped.is_set():
                t = (np.arange(960) + phase) / 48000
                samples = np.column_stack((6000 * np.sin(2 * np.pi * 440 * t),
                                           12000 * np.sin(2 * np.pi * 880 * t))).astype(np.int16)
                self.callback(samples, 960, None, None)
                phase += 960
                self.stopped.wait(.02)
        self.thread = threading.Thread(target=capture, daemon=True)
        self.thread.start()

    def stop(self):
        if self.thread and not self.stopped.is_set():
            type(self).closed += 1
            self.stopped.set()
            self.thread.join(timeout=2)

    def close(self):
        self.stop()


async def eventually(predicate, timeout=12):
    deadline = asyncio.get_running_loop().time() + timeout
    while asyncio.get_running_loop().time() < deadline:
        if predicate():
            return
        await asyncio.sleep(.03)
    raise AssertionError("Audio flow timed out")


async def run(host, port, *, ca=None, api_key="cw_isolated_audio_test"):
    loop = asyncio.get_running_loop()
    twin_uuid = str(uuid.uuid4())
    prefix = "audio-probe-" + uuid.uuid4().hex + "/"
    options = dict(api_key=api_key, base_url="http://127.0.0.1:9", mqtt_host=host,
                   mqtt_port=port, mqtt_use_tls=bool(ca), mqtt_tls_ca_cert=ca, topic_prefix=prefix)
    edge = Cyberwave(source_type="edge", **options)
    viewer = Cyberwave(source_type="tele", **options)
    mic = UGVMicrophone(AudioConfig(enabled=True), edge.mqtt, twin_uuid)
    peers, offers, frames, tasks, failures = [], [], [], [], []
    SyntheticInput.opened = SyntheticInput.closed = 0
    fake_device = NS(default=NS(device=(0, 0)),
        query_devices=lambda: [{"name": "Synthetic stereo USB input", "max_input_channels": 2,
                               "default_samplerate": 48000, "hostapi": 0}],
        check_input_settings=lambda **_: None, InputStream=SyntheticInput)

    async def accept_offer(payload):
        peer = RTCPeerConnection(RTCConfiguration(iceServers=[]))
        peers.append(peer)
        @peer.on("track")
        def on_track(track):
            async def consume():
                try:
                    for _ in range(3):
                        frames.append(await track.recv())
                except Exception as exc:
                    failures.append(str(exc))
            tasks.append(asyncio.create_task(consume()))
        await peer.setRemoteDescription(RTCSessionDescription(sdp=payload["sdp"], type="offer"))
        await peer.setLocalDescription(await peer.createAnswer())
        viewer.mqtt.publish(prefix + f"cyberwave/twin/{twin_uuid}/webrtc-answer",
            {"type": "answer", "target": "edge", "sender": "backend", "sensor": "audio",
             "sdp": peer.localDescription.sdp})

    def on_offer(payload):
        offers.append(payload)
        tasks.append(asyncio.run_coroutine_threadsafe(accept_offer(payload), loop))

    async def command(envelope, ctx=None):
        try:
            await mic.command(envelope["command"])
            return CommandOutcome.accept()
        except Exception:
            return CommandOutcome.rejected("Microphone unavailable or disabled")

    iface = DriverInterfaceRegistry()
    declare_interface(iface, NS(on_robot_command=command, on_navigation_command=command, on_joint_command=command))
    binding = RegistryMQTTBinding(edge.mqtt, twin_uuid, loop=loop)
    binding.wire(iface, DriverOperationMode.NO_OP)
    viewer.mqtt.subscribe(prefix + f"cyberwave/twin/{twin_uuid}/webrtc-offer", on_offer, subscriber_key="audio-peer")
    checks = {}
    try:
        edge.mqtt.connect()
        viewer.mqtt.connect()
        await eventually(lambda: edge.mqtt.connected and viewer.mqtt.connected)
        await eventually(lambda: viewer.mqtt.is_subscribed(prefix + f"cyberwave/twin/{twin_uuid}/webrtc-offer"))
        binding.poll_connection()
        with patch.object(microphone, "_get_sounddevice_module", return_value=fake_device), \
             patch("mqtt_bridge.audio.resolve_ice_servers", return_value=[]):
            await mic.start()
            await eventually(lambda: len(frames) >= 3)
            checks["default_start_sends_audio_offer"] = offers[0]["sensor"] == "audio" and offers[0]["sensor_type"] == "audio"
            checks["stereo_48khz_decoded_over_webrtc"] = all(
                frame.sample_rate == 48000 and len(frame.layout.channels) == 2 for frame in frames)
            samples = frames[-1].to_ndarray().reshape(-1, 2).astype(float)
            checks["both_channels_carry_signal"] = bool(np.std(samples[:, 0]) > 100 and np.std(samples[:, 1]) > 100)
            checks["stereo_channels_remain_distinct"] = bool(np.std(samples[:, 0] - samples[:, 1]) > 100)
            checks["live_audio_does_not_auto_record"] = offers[0]["recording"] is False
            checks["audio_health_reports_capture"] = mic.health()["audio"]["is_healthy"]
            async def request(name):
                return await asyncio.to_thread(viewer.mqtt.request_command, twin_uuid, name, timeout_s=8)
            checks["stop_command_accepted"] = (await request("stop_audio"))["status"] == "accepted"
            checks["stop_releases_microphone"] = SyntheticInput.closed == 1 and not mic.active
            count = len(offers)
            await asyncio.sleep(.2)
            checks["stop_has_no_late_offer"] = len(offers) == count
            frames.clear()
            checks["restart_command_accepted"] = (await request("start_audio"))["status"] == "accepted"
            await eventually(lambda: len(frames) >= 3)
            checks["restart_streams_without_duplicate_offers"] = len(offers) == count + 1
            await request("stop_audio")
            mic.config = replace(mic.config, enabled=False)
            opened, count = SyntheticInput.opened, len(offers)
            checks["disabled_start_rejected"] = (await request("start_audio"))["status"] == "rejected"
            await asyncio.sleep(.2)
            checks["disabled_never_captures_or_signals"] = SyntheticInput.opened == opened and len(offers) == count
            checks["disabled_health_omits_audio"] = mic.health() == {}
            checks["all_capture_handles_closed"] = SyntheticInput.opened == SyntheticInput.closed
        assert all(checks.values()), checks
        assert not failures, failures
        return checks
    finally:
        binding.close()
        await mic.stop()
        for peer in peers:
            await peer.close()
        for task in tasks:
            task.cancel()
        edge.disconnect()
        viewer.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--ca")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = asyncio.run(run(args.host, args.port, ca=args.ca))
    if args.output:
        args.output.write_text(json.dumps(result, indent=2))
    print(json.dumps(result))
