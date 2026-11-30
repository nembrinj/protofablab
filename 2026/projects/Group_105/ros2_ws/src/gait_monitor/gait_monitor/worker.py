"""Bounded latest-frame work queue, independent of ROS and inference backends."""

from queue import Empty, Full, Queue
from threading import Condition, Thread


class LatestFrameWorker:
    """Replace waiting input, but never silently drop completed step events."""

    def __init__(self, process, close=lambda: None):
        self._process = process
        self._close = close
        self._condition = Condition()
        self._pending = None
        self._stopping = False
        self._results = Queue(maxsize=4)
        self.dropped = 0
        self._thread = Thread(target=self._run, daemon=True)
        self._thread.start()

    def submit(self, frame):
        """Queue one frame without blocking its ROS callback."""
        with self._condition:
            if self._stopping:
                return
            if self._pending is not None:
                self.dropped += 1
            self._pending = frame
            self._condition.notify()

    def drain(self):
        """Return completed (result, error) pairs on the caller's thread."""
        results = []
        while True:
            try:
                results.append(self._results.get_nowait())
            except Empty:
                return results

    def stop(self, timeout=5.0):
        """Stop accepting frames; let the inference owner close its model."""
        with self._condition:
            self._stopping = True
            self._pending = None
            self._condition.notify_all()
        self._thread.join(timeout)
        return not self._thread.is_alive()

    def _run(self):
        try:
            while True:
                with self._condition:
                    self._condition.wait_for(lambda: self._stopping or self._pending is not None)
                    if self._stopping:
                        return
                    frame, self._pending = self._pending, None
                try:
                    result = self._process(frame), None
                except Exception as error:  # surface backend errors on the ROS thread
                    result = None, error
                while not self._stopping:
                    try:
                        self._results.put(result, timeout=0.1)
                        break
                    except Full:
                        continue
        finally:
            self._close()
