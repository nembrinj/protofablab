"""Timestamp and inference ownership without ROS dependencies."""


class PosePipeline:
    """Own one model on the worker thread and preserve acquisition times."""

    def __init__(self, factory, decode, rule):
        """Take what makes the model, what decodes a frame, and the rule that counts steps."""
        self._factory = factory
        self._decode = decode
        self._detector = None
        self._origin_ns = None
        self._last_ns = None
        self._last_ms = -1
        self.rule = rule

    def close(self):
        """Close on the same thread that created and used the model."""
        if self._detector is not None:
            self._detector.close()
            self._detector = None

    def __call__(self, item):
        """Process (integer acquisition nanoseconds, header, compressed bytes)."""
        stamp_ns, header, data = item
        if stamp_ns < 0:
            raise ValueError('negative acquisition time')
        if self._last_ns is not None and stamp_ns == self._last_ns:
            return None
        if self._last_ns is not None and stamp_ns < self._last_ns:
            if self._last_ns - stamp_ns < 1_000_000_000:
                return None  # slightly reordered DDS input is not a new bag epoch
            self.close()
            self.rule.reset()
            self._origin_ns = None
            self._last_ms = -1
        if self._origin_ns is None:
            self._origin_ns = stamp_ns
        timestamp_ms = (stamp_ns - self._origin_ns) // 1_000_000
        if timestamp_ms <= self._last_ms:
            return None
        frame = self._decode(data)
        if frame is None:
            raise ValueError('invalid compressed image')
        if self._detector is None:
            self._detector = self._factory()
        points = self._detector.detect(frame, timestamp_ms)
        gait, events = self.rule.update(stamp_ns * 1e-9, frame, points)
        self._last_ns, self._last_ms = stamp_ns, timestamp_ms
        return gait, events, header
