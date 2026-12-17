"""Step 3 gate: adaptive ROSVideoStreamTrack (set_quality, off-loop encode, pts).

The SDK / aiortc / sensor_msgs.Image stubs are installed once by conftest
(_install_camera_stubs), so the track's NEW logic — mutable fps/scale, scaled
encode, wall-clock pts — can be driven with real numpy/cv2/av frames on the host.
"""

from __future__ import annotations

import asyncio

import pytest

# ros_camera imports cv2/av; skip in minimal CI envs without the media libs.
pytest.importorskip("numpy")
pytest.importorskip("cv2")
pytest.importorskip("av")

import numpy as np  # noqa: E402

from mqtt_bridge.plugins.ros_camera import ROSVideoStreamTrack  # noqa: E402


class _Logger:
    def info(self, *a, **k):
        pass

    debug = warning = error = info


class _Mapping:
    raw = {"camera": {"image_width": 1920, "image_height": 1080}}


class _Node:
    _mapping = _Mapping()
    _last_image_time = 0.0

    def get_logger(self):
        return _Logger()

    def resolve_ros_topic(self, t):
        return t

    def create_subscription(self, *a, **k):
        return object()

    def destroy_subscription(self, *a, **k):
        pass


def _make_track(fps=30):
    track = ROSVideoStreamTrack(_Node(), "/image_raw", fps=fps)
    track.actual_width, track.actual_height = 1920, 1080
    track.latest_frame = np.full((1080, 1920, 3), 128, dtype=np.uint8)
    track.latest_frame_encoding = "bgr8"
    import time
    track._last_frame_monotonic = time.monotonic()
    return track


def test_set_quality_clamps():
    t = _make_track()
    t.set_quality(fps=0, scale=2.0)
    fps, scale = t.get_quality()
    assert fps == 1.0 and scale == 1.0
    t.set_quality(fps=15, scale=0.0)
    fps, scale = t.get_quality()
    assert fps == 15.0 and scale == 0.05


def test_stream_attributes_reflect_scale_and_fps():
    t = _make_track()
    t.set_quality(fps=15, scale=0.5)
    attrs = t.get_stream_attributes()
    assert (attrs["width"], attrs["height"]) == (960, 540)
    assert attrs["fps"] == 15


def test_recv_produces_yuv420p_at_adapted_resolution():
    t = _make_track(fps=120)  # high fps -> negligible pacing sleeps in test

    async def drive():
        f1 = await t.recv()  # full scale
        t.set_quality(scale=0.5)
        f2 = await t.recv()  # half scale
        return f1, f2

    f1, f2 = asyncio.run(drive())
    assert f1.format.name == "yuv420p"
    assert (f1.width, f1.height) == (1920, 1080)
    assert (f2.width, f2.height) == (960, 540)
    # Wall-clock pts strictly increasing, fixed 90kHz time base.
    assert f2.pts > f1.pts
    assert f1.time_base.denominator == 90000


def test_recv_without_data_waits_instead_of_inventing_pixels():
    async def run():
        t = _make_track()
        t.latest_frame = None
        with pytest.raises(asyncio.TimeoutError):
            await asyncio.wait_for(t.recv(), timeout=0.02)
        assert t.frame_count == 0
    asyncio.run(run())


@pytest.mark.parametrize("encoding,channels", [("rgb8", 3), ("bgr8", 3), ("yuyv", 2)])
def test_padded_ros_image_preserves_pixels_and_encoding(encoding, channels):
    from types import SimpleNamespace
    track = ROSVideoStreamTrack(_Node(), "/image_raw", fps=30)
    pixels = np.arange(4 * 6 * channels, dtype=np.uint8).reshape(4, 6, channels)
    rows = np.full((4, 6 * channels + 5), 255, dtype=np.uint8)
    rows[:, :6 * channels] = pixels.reshape(4, -1)
    track._image_callback(SimpleNamespace(width=6, height=4, encoding=encoding,
                                         step=rows.shape[1], data=rows.tobytes()))
    np.testing.assert_array_equal(track.latest_frame, pixels)
    assert track.latest_frame_encoding == encoding
    frame = asyncio.run(track.recv())
    assert (frame.width, frame.height) == (6, 4)


@pytest.mark.parametrize("width,height,step,data", [
    (4, 2, 11, bytes(22)), (4, 2, 12, bytes(23)),
    (0, 2, 0, b""), (-1, 2, 12, bytes(24)), (4, 0, 12, b""),
])
def test_malformed_image_is_rejected_then_valid_frame_recovers(width, height, step, data):
    from types import SimpleNamespace
    track = ROSVideoStreamTrack(_Node(), "/image_raw", fps=30)
    track._image_callback(SimpleNamespace(width=width, height=height, encoding="bgr8", step=step, data=data))
    assert track.latest_frame is None
    assert not track.has_frames()
    track._image_callback(SimpleNamespace(width=4, height=2, encoding="bgr8", step=12, data=bytes(24)))
    assert track.latest_frame.shape == (2, 4, 3)
    assert track._frames_received == 1
