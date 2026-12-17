import asyncio
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import AsyncMock, Mock

import numpy as np
import pytest

from mqtt_bridge import audio
from mqtt_bridge.audio import AudioConfig, UGVMicrophone
from node_methods import method


def snapshot(**params):
    return NS(sensors=(NS(id="mic-id", name="audio", type="audio_stereo", parameters=params),), metadata={})


def test_stereo_enabled_defaults_and_sensor_identity():
    config = AudioConfig.from_snapshot(snapshot(), {})
    assert config == AudioConfig(sensor_id="mic-id", enabled=True)
    assert AudioConfig.from_snapshot(NS(sensors=(), metadata={}), {}).enabled is False


@pytest.mark.parametrize("raw,expected", [("true", True), ("false", False), ("TRUE", True), ("0", False)])
def test_environment_overrides_metadata_and_sensor(raw, expected):
    twin = snapshot(enable_audio=not expected)
    twin.metadata["enable_audio"] = not expected
    assert AudioConfig.from_snapshot(twin, {"CYBERWAVE_METADATA_ENABLE_AUDIO": raw}).enabled is expected


def test_sensor_and_twin_settings_are_used_without_environment_override():
    twin = snapshot(enable_audio=False, audio_device="USB Microphone", audio_channels=1)
    assert AudioConfig.from_snapshot(twin, {}).enabled is False
    twin.metadata["enable_audio"] = True
    config = AudioConfig.from_snapshot(twin, {})
    assert config.enabled and config.channels == 1 and config.device == "USB Microphone"


@pytest.mark.parametrize("env", [
    {"CYBERWAVE_METADATA_ENABLE_AUDIO": "truo"},
    {"CYBERWAVE_METADATA_AUDIO_CHANNELS": "3"},
    {"CYBERWAVE_METADATA_AUDIO_SAMPLE_RATE": "16000"},
])
def test_invalid_audio_configuration_fails_explicitly(env):
    with pytest.raises(ValueError):
        AudioConfig.from_snapshot(snapshot(), env)


@pytest.fixture
def sdk(monkeypatch):
    from cyberwave.sensor import microphone
    capture = Mock(is_running=True)
    streamer = Mock(pc=NS(connectionState="connected", iceConnectionState="completed"), streamer=NS(frame_count=5))
    async def run(**kwargs):
        await asyncio.Event().wait()
    streamer.run_with_auto_reconnect = AsyncMock(side_effect=run)
    streamer.stop = AsyncMock()
    capture_factory, streamer_factory = Mock(return_value=capture), Mock(return_value=streamer)
    monkeypatch.setattr(microphone, "HostMicrophoneCapture", capture_factory)
    monkeypatch.setattr(microphone, "MicrophoneAudioStreamer", streamer_factory)
    monkeypatch.setattr(audio, "input_device", Mock(return_value=3))
    return NS(capture=capture, streamer=streamer, capture_factory=capture_factory, streamer_factory=streamer_factory)


def test_stereo_capture_reuses_sdk_without_a_second_command_or_health_consumer(sdk):
    async def run():
        mqtt = Mock(topic_prefix="test/")
        mic = UGVMicrophone(AudioConfig(enabled=True), mqtt, "twin")
        try:
            await mic.command("start_audio")
            await mic.start()
            await asyncio.sleep(0)
            sdk.capture_factory.assert_called_once()
            assert sdk.capture_factory.call_args.kwargs["channels"] == 2
            options = sdk.streamer_factory.call_args.kwargs
            assert options["layout"] == "stereo" and options["mic_name"] == "audio"
            assert options["recording"] is False and options["enable_health_check"] is False
            sdk.streamer.run_with_auto_reconnect.assert_awaited_once_with(subscribe_to_commands=False)
            assert mic.health()["audio"]["is_healthy"] is False
            sdk.capture_factory.call_args.kwargs["on_chunk"](None)
            assert mic.health()["audio"]["is_healthy"] is True
            mic._last_chunk_at = time.monotonic() - 3
            assert mic.health()["audio"]["is_stale"] is True
            await mic.command("stop_audio")
            await mic.stop()
            sdk.capture.stop.assert_called_once()
            sdk.streamer.stop.assert_awaited_once()
            assert not mic.active
            assert [call.args[0] for call in mqtt.publish.call_args_list] == [
                "test/cyberwave/twin/twin/start_audio/status", "test/cyberwave/twin/twin/stop_audio/status"]
        finally:
            await mic.stop()
    asyncio.run(run())


def test_disabled_audio_never_opens_capture_or_sends_an_offer(sdk):
    async def run():
        mic = UGVMicrophone(AudioConfig(enabled=False), Mock(topic_prefix=""), "twin")
        with pytest.raises(ValueError, match="disabled"):
            await mic.command("start_audio")
        await mic.command("stop_audio")
        sdk.capture_factory.assert_not_called()
        sdk.streamer_factory.assert_not_called()
        assert mic.health() == {}
    asyncio.run(run())


def test_capture_failure_is_released_and_does_not_create_signaling(sdk):
    async def run():
        sdk.capture.start.side_effect = OSError("missing audio device")
        mic = UGVMicrophone(AudioConfig(enabled=True), Mock(topic_prefix=""), "twin")
        with pytest.raises(OSError):
            await mic.command("start_audio")
        sdk.capture.stop.assert_called_once()
        sdk.streamer_factory.assert_not_called()
        assert not mic.active
    asyncio.run(run())


@pytest.mark.parametrize("cancel_start", [False, True], ids=["stop", "cancel"])
def test_stop_during_device_open_prevents_late_capture_or_offer(sdk, cancel_start):
    async def run():
        entered, release = threading.Event(), threading.Event()
        def open_capture():
            entered.set()
            assert release.wait(2)
        sdk.capture.start.side_effect = open_capture
        mic = UGVMicrophone(AudioConfig(enabled=True), Mock(), "twin")
        opening = asyncio.create_task(mic.start())
        assert await asyncio.to_thread(entered.wait, 1)
        if cancel_start:
            opening.cancel()
            stopping = None
        else:
            stopping = asyncio.create_task(mic.stop())
        await asyncio.sleep(0)
        release.set()
        if cancel_start:
            with pytest.raises(asyncio.CancelledError):
                await opening
        else:
            assert await opening is False
            await stopping
        sdk.capture.stop.assert_called_once()
        sdk.streamer_factory.assert_not_called()
        assert not mic.active
    asyncio.run(run())


@pytest.mark.parametrize("selector,index", [("default", 3), ("3", 3), ("USB board", 3), ("USB", 3)])
def test_device_selection_uses_sdk_discovery_and_checks_stereo(monkeypatch, selector, index):
    from cyberwave.sensor import microphone
    monkeypatch.setattr(microphone, "list_host_microphone_devices", lambda: ([
        {"index": 3, "name": "USB board", "max_input_channels": 2},
        {"index": 4, "name": "Other", "max_input_channels": 1}], 3))
    check = Mock()
    monkeypatch.setattr(microphone, "check_host_microphone_settings", check)
    assert audio.input_device(selector, 2) == index
    check.assert_called_once_with(device=3, sample_rate=48000, channels=2)
    with pytest.raises(ValueError):
        audio.input_device("missing", 2)
    with pytest.raises(ValueError):
        audio.input_device("4", 2)


@pytest.mark.parametrize("command", ["start_audio", "stop_audio"])
def test_audio_commands_use_registry_and_preserve_no_op_and_estop(command):
    async def run():
        mic = Mock(command=AsyncMock())
        node = NS(_hardware_active=True, _estop_active=True, operation_mode=audio_mode(),
                  _audio=mic, _command_registry=Mock(), _disable_all_upstream=False)
        result = await method("on_robot_command")(node, {"command": command, "source_type": "tele"})
        assert result.status == "accepted"
        mic.command.assert_awaited_once_with(command)
        assert node._audio_auto_start is (command == "start_audio")
        node._command_registry.handle_command.assert_not_called()
    asyncio.run(run())


def audio_mode():
    from cyberwave.driver import DriverOperationMode
    return DriverOperationMode.NO_OP


def test_stereo_sdk_track_keeps_both_capture_channels():
    from cyberwave.sensor.microphone import MicrophoneAudioTrack
    async def run():
        samples = np.tile(np.array([1200, -2300], dtype=np.int16), 960)
        track = MicrophoneAudioTrack(lambda: samples.tobytes(), sample_rate=48000, layout="stereo")
        try:
            frame = await track.recv()
            assert frame.layout.name == "stereo" and frame.sample_rate == 48000 and frame.samples == 960
            np.testing.assert_array_equal(frame.to_ndarray().reshape(-1), samples)
        finally:
            track.close()
    asyncio.run(run())


def test_missing_microphone_retries_without_restarting_after_stop_or_shutdown():
    async def run():
        logger = Mock()
        mic = NS(config=AudioConfig(enabled=True), active=False, start=AsyncMock(side_effect=OSError("unplugged")))
        node = NS(_closed=False, _disable_all_upstream=False, _hardware_active=True, _audio_auto_start=True, _audio=mic,
                  _audio_retry_at=0, _audio_start_future=None, _audio_stop_future=None,
                  _async_loop=asyncio.get_running_loop(), get_logger=lambda: logger)
        node._start_audio = lambda: method("_start_audio")(node)
        start = lambda: method("_maybe_start_audio")(node)
        start()
        await asyncio.wrap_future(node._audio_start_future)
        assert mic.start.await_count == 1
        assert node._audio_retry_at > time.monotonic() + 10
        logger.warning.assert_called_once()
        start()
        assert mic.start.await_count == 1
        node._audio_retry_at = 0
        node._audio_auto_start = False
        start()
        assert mic.start.await_count == 1
        node._audio_auto_start = True
        node._closed = True
        start()
        assert mic.start.await_count == 1
    asyncio.run(run())


def test_upstream_kill_switch_keeps_the_microphone_off():
    async def run():
        mic = NS(config=AudioConfig(enabled=True), active=False, start=AsyncMock(), command=AsyncMock())
        node = NS(_closed=False, _disable_all_upstream=True, _hardware_active=True, _audio_auto_start=True,
                  _audio=mic, _audio_retry_at=0, _audio_start_future=None, _audio_stop_future=None,
                  _async_loop=asyncio.get_running_loop(), _estop_active=False, operation_mode=audio_mode(),
                  _command_registry=Mock())
        node._start_audio = lambda: method("_start_audio")(node)
        method("_maybe_start_audio")(node)
        assert node._audio_start_future is None
        denied = await method("on_robot_command")(node, {"command": "start_audio", "source_type": "tele"})
        assert denied.status == "denied"
        mic.command.assert_not_awaited()
        stopped = await method("on_robot_command")(node, {"command": "stop_audio", "source_type": "tele"})
        assert stopped.status == "accepted"
        mic.command.assert_awaited_once_with("stop_audio")
    asyncio.run(run())


@pytest.mark.parametrize("params", [{"audio_sample_rate": 44100}, {"audio_channels": None}, {"enable_audio": "maybe"}])
def test_invalid_microphone_setting_disables_the_microphone_not_the_driver(params):
    logger = Mock()
    node = NS(get_logger=lambda: logger)
    config = method("_audio_config")(node, snapshot(**params))
    assert config == AudioConfig() and not config.enabled
    method("_audio_config")(node, snapshot(**params))
    logger.warning.assert_called_once()
    assert method("_audio_config")(node, snapshot()).enabled
    assert node._audio_config_error is None
