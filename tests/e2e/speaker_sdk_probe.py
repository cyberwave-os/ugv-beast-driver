"""Real MQTT v5 and WebRTC operator audio into the UGV speaker, with a synthetic PortAudio output."""
import argparse
import asyncio
import fractions
import json
from pathlib import Path
import threading
from types import SimpleNamespace as NS
import uuid
from unittest.mock import patch

import numpy as np
from aiortc import MediaStreamTrack, RTCConfiguration, RTCPeerConnection, RTCSessionDescription
from av import AudioFrame
from cyberwave import Cyberwave
from cyberwave.driver import CommandOutcome, DriverInterfaceRegistry, DriverOperationMode
from cyberwave.sensor import speaker as sdk_speaker

from mqtt_bridge.command_transport import RegistryMQTTBinding
from mqtt_bridge.interface import declare_interface
from mqtt_bridge.speaker import SpeakerConfig, UGVSpeaker


class SyntheticOutput:
    """Stands in for sounddevice.OutputStream and records what the speaker plays."""
    opened = closed = 0
    played = []

    def __init__(self, *, callback, channels, samplerate, dtype, blocksize=None, **_):
        assert channels == 2 and samplerate == 48000 and dtype == "int16"
        self.callback, self.channels = callback, channels
        self.frames = blocksize or 960
        self.stopped = threading.Event()
        self.thread = None
        self.active = False

    def start(self):
        type(self).opened += 1
        self.active = True
        def pull():
            while not self.stopped.is_set():
                out = np.zeros((self.frames, self.channels), dtype=np.int16)
                self.callback(out, self.frames, None, None)
                type(self).played.append(out.copy())
                self.stopped.wait(self.frames / 48000)
        self.thread = threading.Thread(target=pull, daemon=True)
        self.thread.start()

    def stop(self):
        if self.active:
            type(self).closed += 1
            self.active = False
            self.stopped.set()
            self.thread.join(timeout=2)

    def close(self):
        self.stop()


class StereoTone(MediaStreamTrack):
    """The operator's voice: 440 Hz left, 880 Hz right, 48 kHz s16 stereo."""
    kind = "audio"

    def __init__(self):
        super().__init__()
        self.pts = 0

    async def recv(self):
        await asyncio.sleep(.02)
        t = (np.arange(960) + self.pts) / 48000
        samples = np.column_stack((8000 * np.sin(2 * np.pi * 440 * t),
                                   8000 * np.sin(2 * np.pi * 880 * t))).astype(np.int16)
        frame = AudioFrame.from_ndarray(samples.reshape(1, -1), format="s16", layout="stereo")
        frame.sample_rate, frame.pts, frame.time_base = 48000, self.pts, fractions.Fraction(1, 48000)
        self.pts += 960
        return frame


def level(blocks):
    """Played audio and its steady level (median RMS of non-silent blocks)."""
    sounding = [b for b in blocks if np.any(b)]
    audio = np.concatenate(sounding).astype(float) if sounding else np.zeros((1, 2))
    rms = [float(np.sqrt(np.mean(b.astype(float) ** 2))) for b in sounding]
    return audio, float(np.median(rms)) if len(rms) >= 10 else 0.0


async def eventually(predicate, timeout=12):
    deadline = asyncio.get_running_loop().time() + timeout
    while asyncio.get_running_loop().time() < deadline:
        if predicate():
            return
        await asyncio.sleep(.03)
    raise AssertionError("Speaker flow timed out")


async def run(host, port, *, ca=None, api_key="cw_isolated_speaker_test"):
    loop = asyncio.get_running_loop()
    twin_uuid = str(uuid.uuid4())
    prefix = "speaker-probe-" + uuid.uuid4().hex + "/"
    options = dict(api_key=api_key, base_url="http://127.0.0.1:9", mqtt_host=host,
                   mqtt_port=port, mqtt_use_tls=bool(ca), mqtt_tls_ca_cert=ca, topic_prefix=prefix)
    edge = Cyberwave(source_type="edge", **options)
    viewer = Cyberwave(source_type="tele", **options)
    spk = UGVSpeaker(SpeakerConfig(enabled=True, volume=1.0), edge.mqtt, twin_uuid)
    peers, offers, statuses, tasks = [], [], [], []
    SyntheticOutput.opened = SyntheticOutput.closed = 0
    SyntheticOutput.played = []
    fake_device = NS(default=NS(device=(0, 0)),
        query_devices=lambda: [{"name": "Synthetic stereo USB output", "max_input_channels": 0,
                               "max_output_channels": 2, "default_samplerate": 48000, "hostapi": 0}],
        check_output_settings=lambda **_: None, OutputStream=SyntheticOutput)

    async def answer_with_operator_audio(payload):
        peer = RTCPeerConnection(RTCConfiguration(iceServers=[]))
        peers.append(peer)
        await peer.setRemoteDescription(RTCSessionDescription(sdp=payload["sdp"], type="offer"))
        peer.addTrack(StereoTone())
        await peer.setLocalDescription(await peer.createAnswer())
        viewer.mqtt.publish(prefix + f"cyberwave/twin/{twin_uuid}/webrtc-answer",
            {"type": "answer", "target": "edge", "sender": "backend", "sensor": payload.get("sensor"),
             "sdp": peer.localDescription.sdp})

    def on_offer(payload):
        offers.append(payload)
        tasks.append(asyncio.run_coroutine_threadsafe(answer_with_operator_audio(payload), loop))

    async def command(envelope, ctx=None):
        name = envelope["command"]
        if name not in ("start_speaker", "stop_speaker", "set_volume"):
            return CommandOutcome.rejected("Not a speaker command")
        try:
            await spk.command(name, envelope.get("data") or {})
            return CommandOutcome.accept()
        except Exception as exc:
            return CommandOutcome.rejected(str(exc))

    iface = DriverInterfaceRegistry()
    declare_interface(iface, NS(on_robot_command=command, on_navigation_command=command, on_joint_command=command))
    binding = RegistryMQTTBinding(edge.mqtt, twin_uuid, loop=loop)
    binding.wire(iface, DriverOperationMode.NO_OP)
    viewer.mqtt.subscribe(prefix + f"cyberwave/twin/{twin_uuid}/webrtc-offer", on_offer, subscriber_key="speaker-peer")
    viewer.mqtt.subscribe(prefix + f"cyberwave/twin/{twin_uuid}/+/status", statuses.append, subscriber_key="speaker-status")
    checks = {}
    try:
        edge.mqtt.connect()
        viewer.mqtt.connect()
        await eventually(lambda: edge.mqtt.connected and viewer.mqtt.connected)
        await eventually(lambda: viewer.mqtt.is_subscribed(prefix + f"cyberwave/twin/{twin_uuid}/webrtc-offer"))
        binding.poll_connection()

        async def request(name, data=None):
            return await asyncio.to_thread(viewer.mqtt.request_command, twin_uuid, name, data=data or {}, timeout_s=8)

        with patch.object(sdk_speaker, "_get_sounddevice_module", return_value=fake_device), \
             patch("mqtt_bridge.speaker.resolve_ice_servers", return_value=[]):
            checks["start_speaker_accepted"] = (await request("start_speaker"))["status"] == "accepted"
            await eventually(lambda: offers)
            checks["offer_is_the_speaker_stream"] = (offers[0]["sensor"], offers[0]["sensor_type"]) == ("speaker", "speaker")
            checks["live_talkdown_does_not_record"] = offers[0].get("recording") is False
            await eventually(lambda: level(SyntheticOutput.played[-25:])[1] > 500)
            audio, loud = level(SyntheticOutput.played[-25:])
            checks["operator_audio_reaches_the_speaker"] = loud > 500
            checks["both_speaker_channels_play"] = bool(np.std(audio[:, 0]) > 200 and np.std(audio[:, 1]) > 200)
            checks["stereo_channels_remain_distinct"] = bool(np.std(audio[:, 0] - audio[:, 1]) > 200)
            checks["started_status_reported"] = any(s.get("type") == "speaker_started" and s.get("status") == "ok" for s in statuses)
            checks["speaker_health_reports_playback"] = spk.health()["speaker"]["stream_config"]["kind"] == "speaker"
            checks["set_volume_accepted"] = (await request("set_volume", {"volume": 0.25, "sensor": "speaker"}))["status"] == "accepted"
            await asyncio.sleep(.6)
            _, quiet = level(SyntheticOutput.played[-20:])
            checks["set_volume_scales_playback"] = 0.2 < quiet / loud < 0.3
            checks["out_of_range_volume_rejected"] = (await request("set_volume", {"volume": 3}))["status"] == "rejected"
            count = len(offers)
            checks["microphone_command_does_not_touch_the_speaker"] = (await request("stop_audio"))["status"] == "rejected" and spk.active
            checks["stop_speaker_accepted"] = (await request("stop_speaker"))["status"] == "accepted"
            checks["stop_releases_the_output_device"] = SyntheticOutput.closed == SyntheticOutput.opened and not spk.active
            await asyncio.sleep(.3)
            checks["stop_has_no_late_offer"] = len(offers) == count
            checks["restart_accepted"] = (await request("start_speaker"))["status"] == "accepted"
            await eventually(lambda: len(offers) == count + 1)
            checks["restart_negotiates_once"] = len(offers) == count + 1
            await request("stop_speaker")
            spk.config = SpeakerConfig(enabled=False)
            opened = SyntheticOutput.opened
            checks["disabled_start_rejected"] = (await request("start_speaker"))["status"] == "rejected"
            checks["disabled_never_opens_the_device"] = SyntheticOutput.opened == opened
            checks["all_output_streams_closed"] = SyntheticOutput.opened == SyntheticOutput.closed
        assert all(checks.values()), checks
        return checks
    finally:
        binding.close()
        await spk.stop()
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
