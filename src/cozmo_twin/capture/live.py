"""a camera (or a replayed folder) read on its own thread, so slow processing never queues frames"""

import threading
import time
from collections.abc import Callable
from pathlib import Path

import cv2
import numpy as np

from cozmo_twin.capture.sources import list_images, open_camera


class FrameGrabber:
    """calls `read()` in a loop on a thread and keeps only the newest frame.

    `wait_newer(seen)` blocks until a frame newer than index `seen` exists and returns it; frames
    that arrived while the caller was busy are skipped, so latency stays at one frame.
    read() returns a BGR frame, or None when the source has ended.
    """

    def __init__(self, read: Callable[[], np.ndarray | None], release: Callable[[], None]):
        self._read, self._release = read, release
        self._cond = threading.Condition()
        self._frame: np.ndarray | None = None
        self._time = 0.0
        self._index = 0
        self._stop = False
        self.ended = False
        self.error: str | None = None
        self._thread = threading.Thread(target=self._loop, name="frame-grabber", daemon=True)

    def start(self) -> "FrameGrabber":
        self._thread.start()
        return self

    def _loop(self) -> None:
        try:
            while not self._stop:
                frame = self._read()
                if frame is None:
                    break
                with self._cond:
                    self._frame, self._time, self._index = frame, time.time(), self._index + 1
                    self._cond.notify_all()
        except Exception as e:  # a camera that vanishes should end the stream, not hang it
            self.error = f"{type(e).__name__}: {e}"
        finally:
            self.ended = True
            self._release()
            with self._cond:
                self._cond.notify_all()

    def wait_newer(self, seen: int, timeout: float = 1.0) -> tuple[np.ndarray, float, int] | None:
        """(frame, capture time, index) of the newest frame after `seen`; None on timeout / end."""
        with self._cond:
            self._cond.wait_for(lambda: self._index > seen or self.ended, timeout)
            if self._index > seen:
                return self._frame, self._time, self._index
        return None

    def stop(self) -> None:
        self._stop = True


def camera_grabber(index: int, backend: str, flip: bool) -> FrameGrabber:
    """the webcam at 1280x720. `flip` mirrors like `twin calibrate capture --flip`, so use the
    same setting you captured the calibration with."""
    cap = open_camera(index, backend)

    def read():
        ok, frame = cap.read()
        if not ok:
            raise RuntimeError("camera stopped returning frames")
        return cv2.flip(frame, 1) if flip else frame

    return FrameGrabber(read, cap.release).start()


def replay_grabber(path: Path, fps: float) -> FrameGrabber:
    """image files played in a loop at `fps`, standing in for a camera."""
    frames = [cv2.imread(str(p)) for p in list_images(path)]
    frames = [f for f in frames if f is not None]
    if not frames:
        raise SystemExit(f"could not read any images in {path}")
    state = {"i": 0}

    def read():
        time.sleep(1 / fps)
        frame = frames[state["i"] % len(frames)]
        state["i"] += 1
        return frame.copy()

    return FrameGrabber(read, lambda: None).start()
