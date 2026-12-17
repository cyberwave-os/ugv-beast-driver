import asyncio
import threading
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from mqtt_bridge.tests.node_methods import method


@pytest.mark.parametrize("active", [True, False])
def test_video_start_requires_active_hardware_and_uses_sdk_owner(monkeypatch, active):
    future = Mock()
    monkeypatch.setattr(asyncio, "run_coroutine_threadsafe", lambda coroutine, loop: (coroutine.close(), future)[1])
    class Streamer:
        streamer = Mock()
        async def run_with_auto_reconnect(self, **kwargs):
            pass
    node = SimpleNamespace(_video_stop_revision=0, _video_start_revision=0, _auto_start_timer=None, _camera_device_lock=threading.RLock(), _hardware_active=active, _disable_all_upstream=False, _webrtc_start_future=None,
        _ros_streamer=Streamer(), _async_loop=object(),
        _twin_config=SimpleNamespace(camera=SimpleNamespace(sensor_id="front")), _ensure_ros_streamer=lambda: True)
    result = method("start_camera_stream")(node)
    assert result is active
    if active:
        assert node._webrtc_start_future is future
        assert node._webrtc_stop_event is not None


def test_video_stop_signals_sdk_run_loop_once():
    event, loop = Mock(), Mock()
    node = SimpleNamespace(_video_stop_revision=0, _video_start_revision=0, _auto_start_timer=None, _webrtc_stop_event=event, _async_loop=loop, _ros_streamer=Mock())
    method("stop_camera_stream")(node)
    loop.call_soon_threadsafe.assert_called_once_with(event.set)


@pytest.mark.parametrize("active_after_stop", [True, False])
def test_cancel_pending_video_closes_sdk_and_restores_only_active_capture(active_after_stop):
    async def scenario():
        started = asyncio.Event()
        class Streamer:
            streamer = Mock()
            stop_calls = 0
            initialize_calls = 0
            async def run_with_auto_reconnect(self, **kwargs):
                started.set()
                await asyncio.Event().wait()
            async def stop(self):
                self.stop_calls += 1
                self.streamer = None
            def initialize_track(self):
                self.initialize_calls += 1
                self.streamer = Mock()
        streamer = Streamer()
        node = SimpleNamespace(_video_stop_revision=0, _video_start_revision=0, _auto_start_timer=None, _camera_device_lock=threading.RLock(), _hardware_active=True, _closed=False, _disable_all_upstream=False,
            _video_stopping=False, _webrtc_start_future=None, _ros_streamer=streamer,
            _async_loop=asyncio.get_running_loop(), _ensure_ros_streamer=lambda: True,
            _twin_config=SimpleNamespace(camera=SimpleNamespace(sensor_id="front")))
        assert method("start_camera_stream")(node)
        await asyncio.wait_for(started.wait(), timeout=1)
        node._hardware_active = active_after_stop
        method("stop_camera_stream")(node)
        await asyncio.wait_for(node._video_closed.wait(), timeout=1)
        assert streamer.stop_calls == 1
        assert streamer.initialize_calls == int(active_after_stop)
        assert not node._video_stopping
        assert node._webrtc_start_future.cancelled()
    asyncio.run(scenario())
