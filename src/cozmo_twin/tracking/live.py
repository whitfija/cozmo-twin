"""live tracking: camera -> pose -> viewer, in one process with the viewer's server"""

import asyncio
import json
import time
from collections.abc import Awaitable, Callable
from pathlib import Path

import cv2

from cozmo_twin.capture.live import FrameGrabber
from cozmo_twin.tracking.pose import Pose
from cozmo_twin.tracking.track import Tracker

PRIOR_TTL_S = 2.0  # a pose older than this no longer seeds the fast path
FULL_SOLVE_BUDGET_S = 0.12  # cap on the all-matches search, so one cluttered frame cannot stall


class LiveTracker:
    """pulls the newest frame, solves it, and hands the record and an overlay JPEG to callbacks.

    the previous good pose seeds the next frame (`Tracker.process` prior), which is what makes
    this fast; the full search only runs at the start, after a loss, or when the seed fails.
    """

    def __init__(
        self,
        tracker: Tracker,
        grabber: FrameGrabber,
        record_path: Path | None = None,
        jpeg_width: int = 960,
        jpeg_quality: int = 80,
    ):
        self.tracker, self.grabber = tracker, grabber
        self.record_path = record_path
        self.jpeg_width, self.jpeg_quality = jpeg_width, jpeg_quality
        self.fps = 0.0  # processed frames per second, smoothed

    def _work(self, frame, t: float, n: int, prior: Pose | None):
        start = time.perf_counter()
        result = self.tracker.process(frame, f"live_{n:06d}", t, prior)
        view = result.overlay
        if view.shape[1] > self.jpeg_width:
            h = round(view.shape[0] * self.jpeg_width / view.shape[1])
            view = cv2.resize(view, (self.jpeg_width, h), interpolation=cv2.INTER_AREA)
        ok, jpeg = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        ms = (time.perf_counter() - start) * 1000
        return result, (jpeg.tobytes() if ok else b""), ms

    async def run(
        self,
        on_record: Callable[[dict], Awaitable[None]],
        on_jpeg: Callable[[bytes], Awaitable[None]],
    ) -> None:
        loop = asyncio.get_running_loop()
        out = self.record_path.open("a", encoding="utf-8") if self.record_path else None
        seen, n, prior, prior_t, last_done = 0, 0, None, 0.0, time.perf_counter()
        try:
            while True:
                got = await loop.run_in_executor(None, self.grabber.wait_newer, seen, 1.0)
                if got is None:
                    if self.grabber.ended:
                        why = self.grabber.error or "source ended"
                        await on_record(
                            {"frame": "live_end", "t": time.time(), "ok": False, "reason": why,
                             "diag": {"n_markers": 0}}
                        )
                        print(f"live: stopped ({why})")
                        return
                    continue  # no new frame yet
                frame, t, seen = got
                if prior is not None and t - prior_t > PRIOR_TTL_S:
                    prior = None
                n += 1
                try:
                    result, jpeg, ms = await loop.run_in_executor(
                        None, self._work, frame, t, n, prior
                    )
                except ValueError as e:  # wrong camera resolution: every frame would fail
                    why = f"{e} (camera gives {frame.shape[1]}x{frame.shape[0]})"
                    await on_record(
                        {"frame": "live_end", "t": time.time(), "ok": False, "reason": why,
                         "diag": {"n_markers": 0}}
                    )
                    print(f"live: {why}")
                    return
                if result.pose is not None:
                    prior, prior_t = result.pose, t

                now = time.perf_counter()
                if n > 1:
                    inst = 1 / max(now - last_done, 1e-3)
                    self.fps = inst if n == 2 else self.fps + (inst - self.fps) * 0.15
                last_done = now
                record = result.record
                record["diag"] |= {"ms": round(ms, 1), "fps": round(self.fps, 1), "mode": result.mode}
                if out:
                    out.write(json.dumps(record) + "\n")
                    out.flush()
                await on_jpeg(jpeg)
                await on_record(record)
        finally:
            self.grabber.stop()
            if out:
                out.close()


def run(
    calib: Path,
    config_dir: str | None,
    index: int,
    backend: str,
    flip: bool,
    replay: Path | None,
    replay_fps: float,
    port: int,
    model: Path | None,
    record: Path | None,
    open_browser: bool,
) -> None:
    """`twin track --live`: open the source, then run the viewer server with the tracker in it."""
    from cozmo_twin.capture.live import camera_grabber, replay_grabber
    from cozmo_twin.viewer.server import serve

    tracker = Tracker(calib, config_dir, solve_budget_s=FULL_SOLVE_BUDGET_S)
    grabber = replay_grabber(replay, replay_fps) if replay else camera_grabber(index, backend, flip)
    record_path = None
    if record:
        record.mkdir(parents=True, exist_ok=True)
        record_path = record / "poses.jsonl"
        print(f"recording poses to {record_path}")
    live = LiveTracker(tracker, grabber, record_path)
    serve(None, model, port, config_dir, 0.0, live=live, open_browser=open_browser)
