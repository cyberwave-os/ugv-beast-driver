"""Debounced, asynchronous CameraInfo reporting through the SDK REST resource."""
from concurrent.futures import ThreadPoolExecutor
import threading
import time
from .projections import finite


def calibration(message, *, frame_id, dimensions):
    if not frame_id or message.header.frame_id != frame_id:
        return None
    width, height = int(message.width), int(message.height)
    if width <= 0 or height <= 0 or (width, height) != tuple(dimensions):
        return None
    k = list(message.k)
    if len(k) != 9 or not all(finite(v) for v in k) or k[0] <= 0 or k[4] <= 0 or abs(k[8] - 1) > 1e-6:
        return None
    if not (0 <= k[2] < width and 0 <= k[5] < height):
        return None
    roi = message.roi
    # Cropping/binning needs an explicit calibration transform.
    if message.binning_x not in (0, 1) or message.binning_y not in (0, 1):
        return None
    if roi.x_offset or roi.y_offset or roi.width not in (0, width) or roi.height not in (0, height):
        return None
    return dict(width=width, height=height, fx=float(k[0]), fy=float(k[4]), cx=float(k[2]), cy=float(k[5]))


class CameraInfoReporter:
    def __init__(self, client, twin_uuid, sensor_name, *, debounce_s=1.0, retry_s=10.0, logger=None):
        self.client, self.twin_uuid, self.sensor_name = client, twin_uuid, sensor_name
        self.debounce_s, self.retry_s, self.logger = debounce_s, retry_s, logger
        self._lock = threading.Lock()
        self._candidate = self._reported = None
        self._since = self._retry_at = 0.0
        self._future = None
        self._closed = False
        self._worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="ugv-camera-info")

    def observe(self, payload, *, now=None):
        if payload is None or not self.sensor_name:
            return
        now = time.monotonic() if now is None else now
        with self._lock:
            if self._closed:
                return
            if payload != self._candidate:
                self._candidate, self._since = dict(payload), now
            if (payload == self._reported or now - self._since < self.debounce_s or now < self._retry_at
                    or (self._future is not None and not self._future.done())):
                return
            self._future = self._worker.submit(self._report, dict(payload))

    def _report(self, payload):
        try:
            self.client.twins.report_camera_info(self.twin_uuid, self.sensor_name, **payload)
        except Exception as exc:
            with self._lock:
                self._retry_at = time.monotonic() + self.retry_s
            if self.logger:
                self.logger.warning(f"CameraInfo report failed ({type(exc).__name__}); retry deferred")
        else:
            with self._lock:
                self._reported = payload
                self._retry_at = 0.0

    def close(self):
        with self._lock:
            self._closed = True
        self._worker.shutdown(wait=True, cancel_futures=True)
