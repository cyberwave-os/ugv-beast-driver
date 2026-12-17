import asyncio
import base64
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest
pytest.importorskip('numpy')
pytest.importorskip('cv2')
pytest.importorskip('av')
from aiortc.mediastreams import MediaStreamError
import cv2
import numpy as np
from mqtt_bridge.plugins.ros_camera import ROSVideoStreamTrack, ROSCameraStreamer, CameraFrameTimeoutError
from mqtt_bridge.plugins.ugv_beast_command_handler import TakePhotoHandler
from mqtt_bridge.tests.test_ros_camera_adaptive import _Node
from mqtt_bridge.tests.conftest import FakeNode


def ingest(track):
    pixels = np.full((4, 6, 3), (0, 20, 240), dtype=np.uint8)
    track._image_callback(SimpleNamespace(width=6, height=4, encoding='bgr8', step=18, data=pixels.tobytes()))


@pytest.mark.parametrize('stale', [False, True])
def test_recv_waits_for_real_frame_and_recovers(stale):
    async def run():
        track = ROSVideoStreamTrack(_Node(), '/image_raw', fps=30)
        if stale:
            ingest(track)
            track._last_frame_monotonic = time.monotonic() - 30
        pending = asyncio.create_task(track.recv())
        await asyncio.sleep(0.03)
        assert not pending.done()
        assert track.frame_count == 0
        ingest(track)
        frame = await asyncio.wait_for(pending, 1)
        assert frame.to_ndarray(format='bgr24')[:, :, 2].mean() > 220
    asyncio.run(run())


def test_snapshot_rejects_stale_frame_then_recovers():
    track = ROSVideoStreamTrack(_Node(), '/image_raw')
    ingest(track)
    assert track.get_latest_frame_bgr() is not None
    track._last_frame_monotonic = time.monotonic() - 30
    assert not track.has_frames()
    assert track.get_latest_frame_bgr() is None
    ingest(track)
    assert track.has_frames()
    assert track.get_latest_frame_bgr() is not None


def test_start_without_frames_does_not_negotiate(monkeypatch):
    from mqtt_bridge.plugins import ros_camera
    start = AsyncMock()
    monkeypatch.setattr(ros_camera.BaseVideoStreamer, 'start', start, raising=False)
    streamer = ROSCameraStreamer(_Node(), client=object(), camera_name='front_camera')
    streamer.streamer = SimpleNamespace(wait_for_frames=lambda _: False)
    with pytest.raises(CameraFrameTimeoutError, match='camera frames'):
        asyncio.run(streamer.start())
    start.assert_not_called()


def photo_handler(sensor_id='front_camera'):
    node = FakeNode()
    track = ROSVideoStreamTrack(_Node(), '/image_raw')
    ingest(track)
    node._ros_streamer = SimpleNamespace(streamer=track)
    node._twin_config = SimpleNamespace(camera=SimpleNamespace(sensor_id=sensor_id))
    published, responses = [], []
    node.publish = lambda topic, payload: published.append((topic, payload))
    handler = TakePhotoHandler(node)
    handler.publish_response = lambda response: responses.append(response)
    return handler, track, published, responses


@pytest.mark.parametrize('sensor_id', ['front_camera', 'pt_camera'])
def test_photo_has_declared_sensor_and_decodable_pixels(sensor_id):
    handler, _, published, _ = photo_handler(sensor_id)
    assert handler.handle({'sensor_id': sensor_id})
    payload = published[0][1]
    assert payload['sensor_id'] == sensor_id
    assert payload['source_type'] == 'edge'
    pixels = cv2.imdecode(np.frombuffer(base64.b64decode(payload['image']), np.uint8), cv2.IMREAD_COLOR)
    assert pixels.shape == (4, 6, 3)
    assert pixels[:, :, 2].mean() > 220


@pytest.mark.parametrize('problem', ['wrong_sensor', 'missing_sensor', 'missing_twin', 'no_frame', 'stale'])
def test_photo_failure_never_publishes_success(problem):
    handler, track, published, responses = photo_handler()
    payload = {}
    if problem == 'wrong_sensor': payload['sensor_id'] = 'other_camera'
    if problem == 'missing_sensor': handler.node._twin_config.camera.sensor_id = None
    if problem == 'missing_twin': handler.node._mapping.twin_uuid = None
    if problem == 'no_frame': track.latest_frame = None
    if problem == 'stale': track._last_frame_monotonic = time.monotonic() - 30
    assert handler.handle(payload) is False
    assert published == []
    assert responses[-1]['status'] == 'error'


@pytest.mark.parametrize('stale', [False, True])
def test_wait_for_frames_waits_for_fresh_ingress(stale):
    async def run():
        track = ROSVideoStreamTrack(_Node(), '/image_raw')
        if stale:
            ingest(track)
            track._last_frame_monotonic = time.monotonic() - 30
        waiting = asyncio.get_running_loop().run_in_executor(None, track.wait_for_frames, 1)
        await asyncio.sleep(0.03)
        assert not waiting.done()
        ingest(track)
        assert await waiting
    asyncio.run(run())


def test_stopped_track_does_not_wait_forever_for_camera():
    async def run():
        track = ROSVideoStreamTrack(_Node(), '/image_raw')
        pending = asyncio.create_task(track.recv())
        await asyncio.sleep(0.01)
        track.close()
        with pytest.raises(MediaStreamError):
            await asyncio.wait_for(pending, 1)
    asyncio.run(run())


def test_nested_photo_actuation_preserves_requested_sensor():
    from mqtt_bridge.plugins.ugv_beast_command_handler import UGVBeastActuationHandler
    from unittest.mock import Mock
    node = FakeNode()
    node._command_registry = Mock()
    handler = UGVBeastActuationHandler(node)
    handler.handle({'command': 'take_photo', 'source_type': 'tele', 'data': {'sensor_id': 'other_camera'}})
    node._command_registry.handle_command.assert_called_once_with('take_photo', {'sensor_id': 'other_camera'})


@pytest.mark.parametrize('result', [False, SimpleNamespace(rc=4), SimpleNamespace(rc=15)])
def test_photo_publish_rejected_does_not_report_success(result):
    handler, _, _, responses = photo_handler()
    handler.node.publish = lambda *_: result
    assert handler.handle({}) is False
    assert responses[-1]['status'] == 'error'
    assert 'publish' in responses[-1]['message'].lower()


@pytest.mark.parametrize('result', [True, None, SimpleNamespace(rc=0)])
def test_photo_publish_accepted_or_sdk_void_reports_capture(result):
    handler, _, _, responses = photo_handler()
    handler.node.publish = lambda *_: result
    assert handler.handle({}) is True
    assert responses[-1]['status'] == 'success'
    assert 'delivered' not in responses[-1]['message'].lower()


def test_ended_track_rejects_cached_frame():
    track = ROSVideoStreamTrack(_Node(), '/image_raw')
    ingest(track)
    track.close()
    with pytest.raises(MediaStreamError):
        asyncio.run(track.recv())


def test_sent_frames_do_not_advance_capture_counter():
    async def run():
        track = ROSVideoStreamTrack(_Node(), '/image_raw')
        ingest(track)
        await track.recv()
        await track.recv()
        assert track.frame_count == 2
        assert track.captured_frame_count == 1
    asyncio.run(run())


def test_capture_health_reports_stall_and_recovery(monkeypatch):
    from unittest.mock import Mock
    health_module = pytest.importorskip('cyberwave.edge.health')
    clock = SimpleNamespace(now=100.)
    monkeypatch.setattr(health_module, 'time', SimpleNamespace(time=lambda: clock.now))

    async def run():
        track = ROSVideoStreamTrack(_Node(), '/image_raw')
        health = health_module.EdgeHealthCheck(Mock(), ['twin'], stale_timeout=60)
        streamer = SimpleNamespace(streamer=track, _health_check=health,
                                   _last_frame_count=0, _is_running=True, pc=None)
        monitor = asyncio.create_task(ROSCameraStreamer._monitor_frame_count(streamer))
        try:
            await asyncio.sleep(0)
            ingest(track)
            await asyncio.sleep(.12)
            assert not next(iter(health.get_health_data()['streams'].values()))['is_stale']
            await track.recv()
            await track.recv()
            clock.now += 61
            await asyncio.sleep(.12)
            payload = next(iter(health.get_health_data()['streams'].values()))
            assert payload['is_stale']
            assert payload['frames_sent'] == 1
            ingest(track)
            await asyncio.sleep(.12)
            assert not next(iter(health.get_health_data()['streams'].values()))['is_stale']
        finally:
            monitor.cancel()
            with pytest.raises(asyncio.CancelledError):
                await monitor
            track.close()
    asyncio.run(run())


def test_camera_wait_logs_once_per_episode():
    from unittest.mock import Mock
    async def run():
        node = _Node()
        log = Mock()
        node.get_logger = lambda: log
        track = ROSVideoStreamTrack(node, '/image_raw')
        pending = asyncio.create_task(track.recv())
        await asyncio.sleep(.12)
        log.warning.assert_called_once()
        ingest(track)
        await asyncio.wait_for(pending, 1)
        assert any('resumed' in call.args[0] for call in log.info.call_args_list)
        track._last_frame_monotonic = time.monotonic() - 30
        pending = asyncio.create_task(track.recv())
        await asyncio.sleep(.12)
        assert log.warning.call_count == 2
        track.close()
        with pytest.raises(MediaStreamError):
            await asyncio.wait_for(pending, 1)
    asyncio.run(run())


@pytest.mark.parametrize('encoding,step', [('bgr8', 1), ('unsupported', 18)])
def test_bad_frames_are_throttled_without_refreshing_capture(monkeypatch, encoding, step):
    from unittest.mock import Mock
    from mqtt_bridge.plugins import ros_camera
    clock = [100.]
    monkeypatch.setattr(ros_camera, 'time', SimpleNamespace(time=lambda: clock[0], monotonic=lambda: clock[0]))
    node = _Node()
    log = Mock()
    node.get_logger = lambda: log
    track = ROSVideoStreamTrack(node, '/image_raw')
    bad = SimpleNamespace(width=6, height=4, encoding=encoding, step=step, data=bytes(72))
    for _ in range(30):
        track._image_callback(bad)
    assert track.captured_frame_count == 0
    assert not track.has_frames()
    log.error.assert_called_once()
    assert not any('First valid' in call.args[0] for call in log.info.call_args_list)
    clock[0] += 10
    track._image_callback(bad)
    assert log.error.call_count == 2
    ingest(track)
    assert track.has_frames()
    assert track.captured_frame_count == 1


@pytest.mark.parametrize('backlog', [9000, 54000])
def test_capture_health_excludes_frames_before_each_monitor_session(backlog):
    from unittest.mock import Mock

    async def run():
        track = SimpleNamespace(captured_frame_count=backlog)
        streamer = SimpleNamespace(streamer=track, _health_check=Mock(),
                                   _last_frame_count=0, _is_running=True, pc=None)
        for _ in range(2):
            streamer._last_frame_count = 0
            streamer._health_check.reset_mock()
            monitor = asyncio.create_task(ROSCameraStreamer._monitor_frame_count(streamer))
            try:
                await asyncio.sleep(0)
                assert streamer._health_check.update_frame_count.call_count == 0
                track.captured_frame_count += 3
                await asyncio.sleep(.12)
                assert streamer._health_check.update_frame_count.call_count == 3
                track.captured_frame_count = 0
                await asyncio.sleep(.12)
                assert streamer._health_check.update_frame_count.call_count == 3
                track.captured_frame_count = 1
                await asyncio.sleep(.12)
                assert streamer._health_check.update_frame_count.call_count == 4
            finally:
                monitor.cancel()
                with pytest.raises(asyncio.CancelledError):
                    await monitor
            track.captured_frame_count += backlog
    asyncio.run(run())


def test_sync_timestamp_belongs_to_captured_image_not_later_send():
    async def run():
        clock = SimpleNamespace(read=lambda: (123., 456.))
        track = ROSVideoStreamTrack(_Node(), '/image_raw', time_reference=clock)
        ingest(track)
        clock.read = lambda: (999., 999.)
        captured = []
        track._capture_sync_frame = lambda *args, **kwargs: captured.append(args[:2])
        await track.recv()
        assert captured == [(123., 456.)]
    asyncio.run(run())


def test_format_transition_invalidates_old_capture_until_new_image():
    track = ROSVideoStreamTrack(_Node(), '/image_raw')
    ingest(track)
    assert track.has_frames()
    track.invalidate_capture()
    assert not track.has_frames()
    assert track.get_latest_frame_bgr() is None
    ingest(track)
    assert track.has_frames()
