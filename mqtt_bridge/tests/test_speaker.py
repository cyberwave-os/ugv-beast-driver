import asyncio
from types import SimpleNamespace as NS
from unittest.mock import AsyncMock, Mock

import pytest

from mqtt_bridge import speaker as speaker_mod
from mqtt_bridge.speaker import SPEAKER_TYPES, SpeakerConfig, UGVSpeaker
from node_methods import method


def snapshot(metadata=None, **params):
    params = {"audio_channels": 2, "audio_sample_rate": 48000, "audio_bit_depth": 16, **params}
    return NS(sensors=(NS(id="speaker", name="speaker", type="speaker", parameters=params),), metadata=metadata or {})


def test_speaker_types_match_the_sdk():
    from cyberwave.sensor.speaker import SPEAKER_SENSOR_TYPES
    assert SPEAKER_TYPES == SPEAKER_SENSOR_TYPES


def test_declared_stereo_speaker_is_enabled_at_the_widget_default_volume():
    config = SpeakerConfig.from_snapshot(snapshot(), {})
    assert config == SpeakerConfig(enabled=True, channels=2, volume=0.8)
    assert SpeakerConfig.from_snapshot(NS(sensors=(), metadata={}), {}).enabled is False


def test_microphone_keys_do_not_switch_or_route_the_speaker():
    twin = snapshot({"enable_audio": False, "audio_device": "USB mic"})
    config = SpeakerConfig.from_snapshot(twin, {"CYBERWAVE_METADATA_ENABLE_AUDIO": "false"})
    assert config.enabled is True and config.device == "default"


def test_speaker_keys_with_env_outranking_metadata():
    twin = snapshot({"enable_speaker": True, "speaker_audio_device": "USB PnP", "audio_volume": 0.3})
    config = SpeakerConfig.from_snapshot(twin, {"CYBERWAVE_METADATA_ENABLE_SPEAKER": "false"})
    assert (config.enabled, config.device, config.volume) == (False, "USB PnP", 0.3)


@pytest.mark.parametrize("twin,env", [
    (snapshot(audio_sample_rate=44100), {}),
    (snapshot(audio_channels=6), {}),
    (snapshot({"audio_volume": 1.5}), {}),
    (snapshot(), {"CYBERWAVE_METADATA_ENABLE_SPEAKER": "maybe"}),
])
def test_invalid_speaker_configuration_fails_explicitly(twin, env):
    with pytest.raises(ValueError):
        SpeakerConfig.from_snapshot(twin, env)


@pytest.fixture
def sdk(monkeypatch):
    from cyberwave.sensor import speaker as sdk_speaker
    playback = Mock(is_running=True)
    streamer = Mock(pc=NS(connectionState="connected", iceConnectionState="completed"))
    async def run(**kwargs):
        await asyncio.Event().wait()
    streamer.run_with_auto_reconnect = AsyncMock(side_effect=run)
    streamer.stop = AsyncMock()
    playback_factory, streamer_factory = Mock(return_value=playback), Mock(return_value=streamer)
    monkeypatch.setattr(sdk_speaker, "HostSpeakerCapture", playback_factory)
    monkeypatch.setattr(sdk_speaker, "SpeakerAudioStreamer", streamer_factory)
    monkeypatch.setattr(speaker_mod, "output_device", Mock(return_value=4))
    monkeypatch.setattr(speaker_mod, "resolve_ice_servers", lambda: [])
    return NS(playback=playback, streamer=streamer, playback_factory=playback_factory, streamer_factory=streamer_factory)


def test_start_plays_the_twin_room_through_the_sdk_without_binding_commands(sdk):
    async def run():
        mqtt = Mock(topic_prefix="")
        spk = UGVSpeaker(SpeakerConfig(enabled=True, volume=0.5), mqtt, "twin")
        await spk.command("start_speaker")
        await asyncio.sleep(0)
        sdk.playback_factory.assert_called_once_with(sample_rate=48000, channels=2, device_index=4, bit_depth=16)
        sdk.playback.start.assert_called_once()
        sdk.playback.set_volume.assert_called_once_with(0.5)
        kwargs = sdk.streamer_factory.call_args.kwargs
        assert kwargs["twin_uuid"] == "twin" and kwargs["speaker_name"] == "speaker"
        assert kwargs["playback"] is sdk.playback and kwargs["layout"] == "stereo"
        assert "frontend_type" not in kwargs  # the SDK default, "speaker"
        sdk.streamer.run_with_auto_reconnect.assert_awaited_once_with(subscribe_to_commands=False)
        assert sdk.streamer._subscribe_to_commands() is None
        assert spk.active and spk.health()["speaker"]["is_healthy"]
        topic, payload = mqtt.publish.call_args.args
        assert topic == "cyberwave/twin/twin/start_speaker/status"
        assert (payload["type"], payload["status"]) == ("speaker_started", "ok")
        await spk.command("set_volume", {"volume": 0.25, "sensor": "speaker"})
        sdk.playback.set_volume.assert_called_with(0.25)
        assert mqtt.publish.call_args.args[1]["volume"] == 0.25
        await spk.command("stop_speaker")
        sdk.streamer.stop.assert_awaited_once()
        sdk.playback.stop.assert_called_once()
        assert not spk.active and spk.health() == {}
    asyncio.run(run())


def test_disabled_speaker_never_opens_the_device(sdk):
    async def run():
        spk = UGVSpeaker(SpeakerConfig(enabled=False), Mock(topic_prefix=""), "twin")
        with pytest.raises(ValueError):
            await spk.command("start_speaker")
        sdk.playback_factory.assert_not_called()
        sdk.streamer_factory.assert_not_called()
    asyncio.run(run())


@pytest.mark.parametrize("volume", [None, "loud", 1.2, -0.1])
def test_invalid_volume_is_rejected_and_reported(volume):
    async def run():
        mqtt = Mock(topic_prefix="")
        spk = UGVSpeaker(SpeakerConfig(enabled=True), mqtt, "twin")
        with pytest.raises((TypeError, ValueError)):
            await spk.command("set_volume", {"volume": volume})
        assert mqtt.publish.call_args.args[1]["status"] == "error"
        assert spk.config.volume == 0.8
    asyncio.run(run())


def node(**extra):
    from cyberwave.driver import DriverOperationMode
    return NS(_hardware_active=True, _estop_active=True, operation_mode=DriverOperationMode.NO_OP,
              _disable_all_upstream=False, _command_registry=Mock(), _audio=Mock(command=AsyncMock()),
              _speaker=Mock(command=AsyncMock()), **extra)


@pytest.mark.parametrize("command,data", [("start_speaker", {}), ("stop_speaker", {}), ("set_volume", {"volume": .4})])
def test_speaker_commands_reach_the_speaker_even_when_idle_or_estopped(command, data):
    async def run():
        n = node()
        result = await method("on_robot_command")(n, {"command": command, "data": data, "source_type": "tele"})
        assert result.status == "accepted"
        n._speaker.command.assert_awaited_once_with(command, data)
        n._audio.command.assert_not_awaited()
        n._command_registry.handle_command.assert_not_called()
    asyncio.run(run())


def test_start_audio_still_means_the_microphone():
    async def run():
        n = node()
        await method("on_robot_command")(n, {"command": "start_audio", "source_type": "tele"})
        n._audio.command.assert_awaited_once_with("start_audio")
        n._speaker.command.assert_not_awaited()
    asyncio.run(run())


def test_bad_volume_is_rejected_with_its_reason():
    async def run():
        n = node(); n._speaker.command.side_effect = ValueError("volume must be between 0 and 1")
        result = await method("on_robot_command")(n, {"command": "set_volume", "data": {"volume": 3}, "source_type": "tele"})
        assert result.status == "rejected" and "between 0 and 1" in result.reason
    asyncio.run(run())


def test_invalid_speaker_setting_disables_the_speaker_not_the_driver():
    logger = Mock()
    n = NS(get_logger=lambda: logger)
    config = method("_speaker_config", SpeakerConfig=SpeakerConfig)(n, snapshot(audio_sample_rate=44100))
    assert config == SpeakerConfig() and not config.enabled
    logger.warning.assert_called_once()


def test_packed_stereo_from_the_opus_decoder_reaches_the_installed_sdk_mixer():
    """SDK 0.7.4 alone drops this frame; through the wrapper it arrives as (960, 2)."""
    import numpy as np
    from aiortc.mediastreams import MediaStreamError
    from av import AudioFrame
    from cyberwave.sensor.speaker import SpeakerAudioStreamer
    from mqtt_bridge.speaker import _DeinterleavedTrack

    interleaved = np.column_stack((np.full(960, 1000), np.full(960, -2000))).astype(np.int16).reshape(1, -1)
    frame = AudioFrame.from_ndarray(interleaved, format="s16", layout="stereo")
    frame.sample_rate = 48000

    class Track:
        sent = False
        async def recv(self):
            if self.sent:
                raise MediaStreamError("ended")
            self.sent = True
            return frame

    async def run():
        streamer = SpeakerAudioStreamer(Mock(topic_prefix=""), twin_uuid="twin", channels=2, layout="stereo")
        pushed = []
        await streamer._drain_remote_track(_DeinterleavedTrack(Track()), pushed.append)
        assert len(pushed) == 1 and pushed[0].shape == (960, 2)
        assert (pushed[0][:, 0] == 1000).all() and (pushed[0][:, 1] == -2000).all()
    asyncio.run(run())
