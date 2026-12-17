import asyncio
from concurrent.futures import Future
import threading
import time
from types import SimpleNamespace as NS
from typing import Any, Dict, Optional
from unittest.mock import AsyncMock, Mock

import pytest
from cyberwave.driver import CallbackGroup, CommandArgs, DriverInterfaceRegistry, DriverOperationMode, TopicSpec

from mqtt_bridge.camera_info import CameraInfoReporter
from mqtt_bridge.command_transport import RegistryMQTTBinding
from mqtt_bridge.interface import ALIASES
from mqtt_bridge.tests.node_methods import method


CALIBRATION = dict(width=640, height=480, fx=500., fy=500., cx=320., cy=240.)


def test_successful_calibration_does_not_delay_a_new_stable_report():
    client = Mock()
    reporter = CameraInfoReporter(client, "twin", "camera", debounce_s=1, retry_s=10)
    now = time.monotonic()
    try:
        reporter.observe(CALIBRATION, now=now)
        reporter.observe(CALIBRATION, now=now+1.1)
        reporter._future.result(timeout=2)
        changed = {**CALIBRATION, "fx":600.}
        reporter.observe(changed, now=now+2)
        reporter.observe(changed, now=now+3.1)
        reporter._future.result(timeout=2)
        assert client.twins.report_camera_info.call_count == 2
        assert client.twins.report_camera_info.call_args.kwargs == changed
    finally:
        reporter.close()


def test_failed_calibration_backs_off_then_resets_after_recovery():
    client = Mock()
    client.twins.report_camera_info.side_effect = [RuntimeError("offline"), None]
    reporter = CameraInfoReporter(client, "twin", "camera", debounce_s=0, retry_s=10)
    try:
        reporter.observe(CALIBRATION)
        reporter._future.result(timeout=2)
        deadline = reporter._retry_at
        reporter.observe(CALIBRATION, now=deadline-.1)
        assert client.twins.report_camera_info.call_count == 1
        reporter.observe(CALIBRATION, now=deadline+.1)
        reporter._future.result(timeout=2)
        assert client.twins.report_camera_info.call_count == 2
        assert reporter._retry_at == 0
    finally:
        reporter.close()


def binding(loop, callback=None):
    mqtt, registry = Mock(topic_prefix=""), DriverInterfaceRegistry()
    registry.add_listener(TopicSpec(namespace="twin", leaf="command", payload_schema_ref="TwinCommandPayload"),
        CallbackGroup(callback or Mock()), command=CommandArgs("test"),
        operation_modes=frozenset(DriverOperationMode))
    instance = RegistryMQTTBinding(mqtt, "twin", loop=loop)
    instance.wire(registry, DriverOperationMode.NO_OP)
    return instance, mqtt.subscribe.call_args.args[1]


def test_mqtt_callback_after_loop_close_is_ignored():
    loop = asyncio.new_event_loop()
    instance, handler = binding(loop)
    loop.close()
    handler({"command":"test", "source_type":"tele"})
    instance.close()


def test_mqtt_schedule_race_closes_the_unscheduled_coroutine(monkeypatch):
    loop = Mock()
    loop.is_running.return_value = True
    coroutines = []
    def stopped(coroutine, _):
        coroutines.append(coroutine)
        raise RuntimeError("loop just closed")
    monkeypatch.setattr(asyncio, "run_coroutine_threadsafe", stopped)
    instance, handler = binding(loop)
    handler({"command":"test", "source_type":"tele"})
    assert len(coroutines) == 1 and coroutines[0].cr_frame is None
    instance.close()


def test_close_during_qos_restore_stops_further_subscriptions():
    loop = Mock()
    instance, _ = binding(loop)
    instance._connected = False
    instance.event_topics.add("another/topic")
    instance.mqtt.connected = True
    instance.mqtt.subscribe.reset_mock()
    instance.mqtt.subscribe.side_effect = lambda *args,**kwargs:instance.close()
    assert instance.poll_connection() is True
    instance.mqtt.subscribe.assert_called_once()
    assert instance.poll_connection() is None


def test_queued_command_cannot_run_after_binding_close():
    async def scenario():
        callback = Mock()
        instance, handler = binding(asyncio.get_running_loop(), callback)
        handler({"command":"test", "source_type":"tele"})
        instance.close()
        await asyncio.sleep(.03)
        callback.assert_not_called()
    asyncio.run(scenario())


def test_immediate_video_stop_completes_teardown():
    async def scenario():
        streamer = Mock(run_with_auto_reconnect=AsyncMock(), stop=AsyncMock())
        node = NS(_video_stop_revision=0, _video_start_revision=0, _auto_start_timer=None, _camera_device_lock=threading.RLock(), _hardware_active=True, _closed=False, _disable_all_upstream=False,
            _video_stopping=False, _webrtc_start_future=None, _ros_streamer=streamer,
            _async_loop=asyncio.get_running_loop(), _ensure_ros_streamer=lambda:True,
            _twin_config=NS(camera=NS(sensor_id="front")))
        assert method("start_camera_stream")(node)
        method("stop_camera_stream")(node)
        await asyncio.wait_for(node._video_closed.wait(), 1)
        assert not node._video_stopping
        assert node._webrtc_start_future.cancelled()
        streamer.stop.assert_awaited_once()
    asyncio.run(scenario())


def test_video_start_does_not_block_when_camera_is_being_reconfigured():
    lock, acquired, release = threading.RLock(), threading.Event(), threading.Event()
    def reconfigure():
        with lock:
            acquired.set()
            release.wait(2)
    worker = threading.Thread(target=reconfigure)
    worker.start()
    try:
        assert acquired.wait(1)
        node = NS(_video_stop_revision=0, _video_start_revision=0, _auto_start_timer=None, _camera_device_lock=lock)
        assert method("start_camera_stream")(node) is False
    finally:
        release.set()
        worker.join(2)


def test_auto_start_retries_a_busy_camera_without_blocking_ros():
    timer = Mock()
    node = NS(_video_stop_revision=0, _video_start_revision=0, _auto_start_timer=timer, _hardware_active=True, _disable_all_upstream=False,
        start_camera_stream=Mock(return_value=False), create_timer=Mock(),
        get_parameter=lambda _:NS(value=.1), _maybe_auto_start_webrtc=Mock())
    method("_maybe_auto_start_webrtc")(node)
    timer.cancel.assert_called_once()
    node.create_timer.assert_called_once_with(.1, node._maybe_auto_start_webrtc)


def test_start_with_format_forwards_explicit_recording_choice():
    node = NS(_video_stop_revision=0, _video_start_revision=0, _auto_start_timer=None, _camera_device_lock=threading.RLock(), _hardware_active=True, _disable_all_upstream=False,
        _video_stopping=False, _webrtc_start_future=Mock(), set_camera_format=Mock(return_value={"status":"ok"}),
        _ensure_ros_streamer=lambda:True)
    node._webrtc_start_future.done.return_value = False
    assert method("start_camera_stream")(node, recording=False, width=640)
    assert node.set_camera_format.call_args.kwargs["recording"] is False


def test_format_change_preserves_the_current_recording_choice():
    manager = Mock(current=("yuyv",640,480,15))
    node = NS(_video_stop_revision=0, _video_start_revision=0, _camera_manager=manager, _mapping=NS(raw={"camera":{}}),
        _ros_streamer=NS(_should_record=False, streamer=Mock()), _webrtc_start_future=Mock(),
        stop_camera_stream=Mock(), _wait_camera_stream_stopped=Mock(), start_camera_stream=Mock(),
        get_logger=lambda:Mock())
    node._webrtc_start_future.done.return_value = False
    result = method("_set_camera_format", Optional=Optional, Dict=Dict, Any=Any,
        FormatValidationError=ValueError)(node, width=800)
    assert result["status"] == "ok"
    node.start_camera_stream.assert_called_once_with(recording=False, fps=None)


def test_explicit_video_stop_during_format_change_prevents_automatic_restart():
    manager = Mock(current=("yuyv",640,480,15))
    node = NS(_video_stop_revision=0, _video_start_revision=0, _auto_start_timer=Mock(), _webrtc_stop_event=None,
        _camera_manager=manager, _mapping=NS(raw={"camera":{}}), _async_loop=Mock(),
        _ros_streamer=NS(_should_record=False, streamer=Mock()), _webrtc_start_future=Mock(),
        _wait_camera_stream_stopped=Mock(), start_camera_stream=Mock(), get_logger=lambda:Mock())
    node._webrtc_start_future.done.return_value = False
    node.stop_camera_stream = lambda **kw:method("stop_camera_stream")(node, **kw)
    manager.reconfigure.side_effect = lambda *args:node.stop_camera_stream()
    result = method("_set_camera_format", Optional=Optional, Dict=Dict, Any=Any,
        FormatValidationError=ValueError)(node, width=800)
    assert result["status"] == "ok"
    node.start_camera_stream.assert_not_called()
    assert node._auto_start_timer is None


def test_explicit_video_stop_cancels_an_inflight_start_with_format():
    node = NS(_video_stop_revision=0, _video_start_revision=0, _auto_start_timer=None, _camera_device_lock=threading.RLock(),
        _hardware_active=True, _disable_all_upstream=False, _video_stopping=False,
        _webrtc_stop_event=None, _webrtc_start_future=None, _ros_streamer=None,
        _async_loop=Mock(), _ensure_ros_streamer=Mock(return_value=True))
    def reconfigure(**kwargs):
        method("stop_camera_stream")(node)
        return {"status":"ok"}
    node.set_camera_format = reconfigure
    assert method("start_camera_stream")(node, width=800) is False


def test_explicit_video_stop_prevents_a_busy_autostart_retry():
    node = NS(_video_stop_revision=0, _video_start_revision=0, _auto_start_timer=Mock(), _hardware_active=True,
        _disable_all_upstream=False, _webrtc_stop_event=None, _webrtc_start_future=None,
        _ros_streamer=None, _async_loop=Mock(), create_timer=Mock(),
        get_parameter=lambda _:NS(value=.1), _maybe_auto_start_webrtc=Mock())
    def busy():
        method("stop_camera_stream")(node)
        return False
    node.start_camera_stream = busy
    method("_maybe_auto_start_webrtc")(node)
    node.create_timer.assert_not_called()


@pytest.mark.parametrize("command,data", [
    ("start_video", {"width":640}),
    ("actuation", {"command":"start_video", "width":640}),
    ("set_camera_format", {"width":640}),
])
def test_camera_commands_leave_the_sdk_loop_free_for_teardown(command, data):
    async def scenario():
        loop = asyncio.get_running_loop()
        driver_thread = threading.get_ident()
        def execute(*args):
            assert threading.get_ident() != driver_thread
            asyncio.run_coroutine_threadsafe(asyncio.sleep(0), loop).result(timeout=1)
            return True
        registry = NS(handle_command=Mock(side_effect=execute))
        node = NS(_hardware_active=True, _estop_active=False, operation_mode=DriverOperationMode.TELEOP_REMOTE,
            _command_registry=registry)
        result = await method("on_robot_command", ALIASES=ALIASES)(node, {
            "command":command, "data":data, "source_type":"tele"})
        assert result.status == "accepted"
        registry.handle_command.assert_called_once()
    asyncio.run(scenario())


def test_refresh_waits_for_peer_cleanup_after_future_is_already_cancelled():
    async def scenario():
        loop = asyncio.get_running_loop()
        closed, entered = asyncio.Event(), threading.Event()
        cancelled = Future()
        cancelled.cancel()
        track = Mock()
        track.close.side_effect = lambda: closed.is_set() or pytest.fail("capture closed before peer teardown")
        mapping = Mock(raw={"camera":{"managed_by_bridge":False}})
        node = NS(_device_started=False, _mapping_reload_pending=False,
            _refresh_pending=NS(twin={"universal_schema":{}},environment_settings={}),
            _webrtc_start_future=cancelled, _video_stopping=True, _video_closed=closed, _async_loop=loop,
            _ros_streamer=NS(streamer=track), _camera_reporter=None, _mapping=mapping,
            _camera_schema=method("_camera_schema"), _apply_camera_param_overrides=Mock(), twin_uuid="twin", _ros2mqtt_rate_hz=5, _cw=Mock(), _pose_to_nav_frame=Mock(),
            get_parameter=lambda name:NS(value="" if name=="navigation.pose_topic" else "map"))
        def wait_closed():
            entered.set()
            method("_wait_camera_stream_stopped")(node)
        node._wait_camera_stream_stopped = wait_closed
        activation = asyncio.create_task(asyncio.to_thread(method("connect_to_device", PosePublisher=Mock()), node))
        assert await asyncio.to_thread(entered.wait, 1)
        assert not activation.done()
        closed.set()
        await asyncio.wait_for(activation, 2)
        track.close.assert_called_once()
        assert node._refresh_pending is None
    asyncio.run(scenario())


def test_deactivate_stops_camera_after_an_inflight_watchdog_restart():
    lock = threading.RLock()
    entered, release, stopping, finished = (threading.Event() for _ in range(4))
    calls, errors = [], []
    node = NS(_hardware_active=True, _device_started=True, _camera_device_lock=lock,
        _stop_hardware=lambda:calls.append("zero"), stop_camera_stream=stopping.set,
        _camera_manager=NS(stop=lambda:calls.append("stop")))
    def watchdog():
        with lock:
            entered.set()
            release.wait(2)
            calls.append("restart")
    def deactivate():
        try:
            method("deactivate")(node)
        except Exception as exc:
            errors.append(exc)
        finally:
            finished.set()
    worker = threading.Thread(target=watchdog)
    deactivation = threading.Thread(target=deactivate)
    worker.start()
    try:
        assert entered.wait(1)
        deactivation.start()
        assert stopping.wait(1)
        assert not node._hardware_active
        assert not finished.wait(.05)
    finally:
        release.set()
        worker.join(2)
        deactivation.join(2)
    assert not errors
    assert calls == ["zero", "restart", "stop"]


def test_estop_blocks_joint_targets_already_drained_by_tick():
    servo = Mock(_PAN_JOINT="pan", _TILT_JOINT="tilt")
    node = NS(_mqtt_binding=None, _joint_inbox=Mock(), _hardware_active=True, _estop_active=True,
        operation_mode=DriverOperationMode.TELEOP_REMOTE, _command_registry=NS(_handlers={"camera_servo":servo}))
    node._joint_inbox.drain.return_value = {"pan":.2}
    method("tick")(node)
    servo.handle.assert_not_called()


@pytest.mark.parametrize("disabled,busy,status,message", [
    (True, False, "denied", "Upstream streaming is disabled"),
    (False, True, "rejected", "Camera busy"),
    (False, False, "rejected", "Invalid or unsupported"),
])
def test_a_refused_video_start_says_why(disabled, busy, status, message):
    async def scenario():
        node = NS(_hardware_active=True, _estop_active=False, operation_mode=DriverOperationMode.TELEOP_REMOTE,
            _command_registry=NS(handle_command=Mock(return_value=False)), _disable_all_upstream=disabled,
            _camera_busy=busy)
        result = await method("on_robot_command", ALIASES=ALIASES)(node, {
            "command": "start_video", "data": {}, "source_type": "tele"})
        assert result.status == status and message in result.reason
    asyncio.run(scenario())


def test_lost_camera_lock_is_recorded_as_busy():
    lock, acquired, release = threading.RLock(), threading.Event(), threading.Event()
    def watchdog():
        with lock:
            acquired.set()
            release.wait(2)
    worker = threading.Thread(target=watchdog)
    worker.start()
    try:
        assert acquired.wait(1)
        node = NS(_camera_device_lock=lock)
        assert method("start_camera_stream")(node) is False
        assert node._camera_busy is True
    finally:
        release.set()
        worker.join(2)


def test_a_stuck_microphone_stop_does_not_skip_shutdown_cleanup():
    import concurrent.futures
    logger = Mock()
    fake_asyncio = NS(run_coroutine_threadsafe=Mock(return_value=NS(
        result=Mock(side_effect=concurrent.futures.TimeoutError()))))
    node = NS(_closed=False, request_shutdown=Mock(), _hardware_active=True,
        _audio=NS(active=True, stop=Mock(return_value=None)), _audio_start_future=None, _audio_stop_future=None,
        _speaker=NS(active=False), _speaker_stop_future=None,
        _async_loop=None, _driver_loop_thread=None, get_logger=lambda: logger, _device_worker=Mock(),
        _stop_hardware=Mock(), _camera_reporter=Mock(), _ros_streamer=None, _camera_manager=Mock(),
        _tf_listener=None, _camera_frame_bridge_proc=Mock())
    shutdown = method("shutdown", asyncio=fake_asyncio, threading=threading)
    # super().shutdown() raises outside the class; everything before it is under test.
    with pytest.raises(RuntimeError, match="__class__"):
        shutdown(node)
    logger.warning.assert_called_once()
    node._device_worker.shutdown.assert_called_once()
    node._camera_manager.stop.assert_called_once()
    node._camera_frame_bridge_proc.terminate.assert_called_once()


@pytest.mark.parametrize("timeout_cls", [TimeoutError, asyncio.TimeoutError, __import__("concurrent.futures").futures.TimeoutError])
def test_every_timeout_class_replies_timed_out(timeout_cls):
    """Distinct classes on the image's Python 3.10; set_camera_format raises the futures one."""
    async def scenario():
        node = NS(_hardware_active=True, _estop_active=False, operation_mode=DriverOperationMode.TELEOP_REMOTE,
            _command_registry=NS(handle_command=Mock(side_effect=timeout_cls())), get_logger=lambda: Mock())
        result = await method("on_robot_command", ALIASES=ALIASES)(node, {
            "command": "set_camera_format", "data": {"width": 640}, "source_type": "tele"})
        assert result.status == "timeout"
    asyncio.run(scenario())


def test_shutdown_survives_a_video_close_that_outlasts_its_budget():
    async def scenario():
        logger = Mock()
        node = NS(_stop_hardware=Mock(), _audio=NS(stop=AsyncMock()), _speaker=NS(stop=AsyncMock()),
            stop_camera_stream=Mock(), _video_stopping=True, _video_closed=asyncio.Event(), _ros_streamer=None,
            shutdown=Mock(), get_logger=lambda: logger)
        await method("_run_shutdown", close_budget_s=lambda: 0.05)(node)
        node._speaker.stop.assert_awaited_once()
        node.shutdown.assert_called_once()
        logger.warning.assert_called_once()
    asyncio.run(scenario())


@pytest.mark.parametrize("auto_start,upstream_off,reported", [(True, False, True), (False, False, False), (True, True, False)])
def test_microphone_health_only_when_it_is_meant_to_run(auto_start, upstream_off, reported):
    stale = {"audio": {"is_healthy": False}}
    node = NS(_ros_streamer=None, _twin_config=NS(camera=NS(sensor_id="cam")), _audio=Mock(health=Mock(return_value=stale)),
        _speaker=None, _audio_auto_start=auto_start, _disable_all_upstream=upstream_off,
        _cw=NS(mqtt=NS(connected=True)), operation_mode=DriverOperationMode.TELEOP_REMOTE)
    extras = method("edge_health_extras", camera_health=lambda *_: {})(node)
    assert ("audio" in extras["streams"]) is reported


def test_shared_device_matching_for_microphone_and_speaker():
    from mqtt_bridge.audio import match_audio_device
    devices = [{"index": 0, "name": "HDMI"}, {"index": 3, "name": "USB PnP Sound Device"}, {"index": 4, "name": "USB Audio"}]
    assert match_audio_device(devices, 3, "default")["index"] == 3
    assert match_audio_device(devices, 3, "4")["index"] == 4
    assert match_audio_device(devices, 3, "usb pnp sound device")["index"] == 3
    assert match_audio_device(devices, 3, "PnP")["index"] == 3
    assert match_audio_device(devices, 3, "USB") is None  # ambiguous
    assert match_audio_device(devices, 3, "missing") is None


@pytest.mark.parametrize("started,upstream_off,busy,success,reason", [
    (True, False, False, True, "scheduled"), (False, True, False, False, "disable_all_upstream"),
    (False, False, True, False, "busy"), (False, False, False, False, "not started")])
def test_start_video_service_reports_whether_the_stream_started(started, upstream_off, busy, success, reason):
    node = NS(start_camera_stream=Mock(return_value=started), _disable_all_upstream=upstream_off, _camera_busy=busy)
    response = method("_on_start_video")(node, None, NS(success=None, message=None))
    assert response.success is success
    assert reason in response.message


@pytest.mark.parametrize("active,alerted", [(True, True), (False, False)])
def test_camera_alert_only_while_the_driver_is_active(active, alerted):
    alerts = Mock()
    node = NS(_maybe_start_audio=Mock(), _ros_streamer=NS(streamer=NS(has_frames=lambda: False)), _start_time=0.,
        _camera_alerted=False, _hardware_active=active, _alert_manager=alerts, _usb_cam_available=False,
        _twin_config=NS(camera=NS(sensor_id="cam")), get_parameter=lambda _: NS(value=False))
    method("_maintenance")(node)
    assert alerts.raise_alert.called is alerted


def test_twin_edit_rebuilds_the_camera_like_startup():
    asset_schema = {"sensors": []}
    refreshed = NS(twin={}, asset={"universal_schema": asset_schema}, environment_settings={}, camera=NS())
    node = NS(_device_started=False, _mapping_reload_pending=False, _refresh_pending=refreshed,
        _wait_camera_stream_stopped=Mock(), _ros_streamer=None, _camera_reporter=None,
        _mapping=Mock(raw={}), _apply_camera_param_overrides=Mock(), _camera_schema=method("_camera_schema"),
        _cw=NS(mqtt=Mock()), twin_uuid="twin", _ros2mqtt_rate_hz=10., _pose_to_nav_frame=None,
        get_parameter=lambda _: NS(value=""))
    method("connect_to_device", PosePublisher=Mock())(node)
    node._mapping.configure_ugv_camera_schema.assert_called_once_with(asset_schema)
    node._apply_camera_param_overrides.assert_called_once()
