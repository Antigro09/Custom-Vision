"""Continuously drain live UVC capture so processing sees the newest decoded frame."""
import threading
import time


class LatestFrameCapture:
    def __init__(self, capture, *, device_clock=False):
        self.capture = capture
        self.condition = threading.Condition()
        self.stopped = threading.Event()
        self.frame = None
        self.sequence = 0
        self.consumed = 0
        self.dropped_frames = 0
        self.failed = False
        self.last_capture_monotonic = 0.0
        self._timestamp = 0.0
        self._capture_stats = self.last_capture_stats = None
        self._device_clock = device_clock
        self._device_ms = self.last_device_ms = 0.0
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self):
        try:
            while not self.stopped.is_set():
                ok, frame = self.capture.read()
                timestamp = time.monotonic()
                if ok and self._device_clock:
                    import cv2
                    stamp = self.capture.get(cv2.CAP_PROP_POS_MSEC)
                with self.condition:
                    if not ok or frame is None:
                        self.failed = True
                        self.condition.notify_all()
                        break
                    self.frame = frame
                    self._timestamp = timestamp
                    self._capture_stats = getattr(self.capture, 'capture_stats', None)
                    if self._device_clock:
                        self._device_ms = stamp
                    self.sequence += 1
                    self.condition.notify_all()
        finally:
            self.capture.release()
            with self.condition:
                self.failed = True
                self.condition.notify_all()

    def read(self, timeout=None):
        with self.condition:
            # Some UVC cameras need more than a second to start MJPEG. Keep
            # the independent freshness watchdog active throughout startup.
            if timeout is None:
                timeout = 4.0 if self.sequence == 0 else 1.0
            ready = self.condition.wait_for(
                lambda: self.sequence != self.consumed or self.failed or self.stopped.is_set(), timeout=timeout
            )
            if not ready or self.failed or self.stopped.is_set():
                return False, None
            self.dropped_frames += max(0, self.sequence - self.consumed - 1)
            self.consumed = self.sequence
            self.last_capture_monotonic = self._timestamp
            self.last_capture_stats = self._capture_stats
            self.last_device_ms = self._device_ms
            return True, self.frame

    def release(self, timeout=1.5):
        """Request shutdown and report whether the reader actually released UVC.

        False means capture.read() is still blocked and the device remains owned
        by this reader. The runtime must stop instead of opening another capture.
        Only the reader may call the underlying capture.release().
        """
        self.stopped.set()
        with self.condition:
            self.condition.notify_all()
        # The reader owns release(); avoid releasing VideoCapture during a driver read.
        self.thread.join(timeout=timeout)
        return not self.thread.is_alive()


class GrayMjpeg:
    """Decode a monochrome MJPEG camera directly to one byte/pixel on V4L2.

    Drivers without raw compressed delivery are handled via standard BGR mode. A negotiated size mismatch never silently rescales intrinsics.
    """
    def __init__(self, cap, width, height):
        self.cap = cap
        self.shape = (height, width)

    def read(self):
        import cv2
        import numpy as np
        ok, data = self.cap.read()
        if not ok or not isinstance(data, np.ndarray) or data.dtype != np.uint8:
            return False, None
        if data.shape == self.shape:
            return True, data
        if data.shape == (*self.shape, 3):
            return True, cv2.cvtColor(data, cv2.COLOR_BGR2GRAY)
        if data.ndim not in (1, 2) or (data.ndim == 2 and min(data.shape) != 1):
            return False, None
        raw = data.reshape(-1)
        if raw.size < 4 or raw[0] != 255 or raw[1] != 216:
            return False, None
        try:
            image = cv2.imdecode(raw, cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION)
        except cv2.error:
            return False, None
        if image is None or image.shape != self.shape:
            return False, None
        return True, image

    def release(self):
        return self.cap.release()


class ColorMjpeg:
    """Optional libjpeg-turbo reader for UVC cameras with extra bytes at markers."""

    def __init__(self, cap, width, height, decode):
        self.cap, self.width, self.height, self.decode = cap, width, height, decode
        self.capture_stats = None
        self.frames = self.padded = self.events = self.rejected = 0

    def read(self):
        import logging
        # Discard one malformed JPEG without tearing down a healthy UVC
        # stream. A failed USB read or consecutive failures still reconnect.
        # Each retry reads a NEW packet. Never reuse the previous pixels.
        for attempt in range(2):
            try:
                return self._read_packet()
            except (TypeError, ValueError) as error:
                self.rejected += 1
                if self.rejected == 1 or attempt:
                    logging.getLogger("custom_vision").warning("Rejected MJPEG frame: %s", error)
        return False, None

    def _read_packet(self):
        import logging
        import numpy as np
        ok, data = self.cap.read()
        if not ok or not isinstance(data, np.ndarray) or data.dtype != np.uint8:
            return False, None
        if data.shape == (self.height, self.width, 3):
            # Driver ignored the raw request. Do not decode BGR twice.
            self.capture_stats = {"decoder": "opencv"}
            return True, data
        if data.ndim not in (1, 2) or (data.ndim == 2 and min(data.shape) != 1):
            return False, None
        started = time.monotonic()
        image, count = self.decode(data.reshape(-1), self.width, self.height)
        elapsed = (time.monotonic() - started)*1000.
        self.frames += 1
        if count:
            self.padded += 1
            self.events += count
            if self.padded == 1:
                logging.getLogger("custom_vision").warning(
                    "Extra bytes at JPEG markers. See capture_decode counters in camera status.")
        # A new snapshot travels with each image, even if capture runs ahead.
        self.capture_stats = dict(decoder="libjpeg-turbo", decode_ms=elapsed, frames=self.frames,
                                  padded_frames=self.padded, padding_events=self.events,
                                  rejected_frames=self.rejected)
        return True, image

    def release(self):
        return self.cap.release()
