import asyncio
import json
import time
from dataclasses import replace

import cv2
import numpy as np
import pytest
from aiohttp.test_utils import TestClient, TestServer
from test_synthetic_pose import _scene

from cozmo_twin.capture.live import FrameGrabber, replay_grabber
from cozmo_twin.tracking.live import LiveTracker
from cozmo_twin.tracking.pose import Pose, follow, solve
from cozmo_twin.tracking.track import Result
from cozmo_twin.viewer.server import build_app


def _prior(pose, dx=0.0, dy=0.0, dyaw_deg=0.0):
    return replace(pose, x=pose.x + dx, y=pose.y + dy, yaw=pose.yaw + np.radians(dyaw_deg))


# ---- follow: the quick path that starts from the previous pose


@pytest.mark.parametrize("yaw_deg", [-140, -40, 40, 140])
def test_follow_recovers_the_pose_from_a_nearby_prior(yaw_deg):
    robot, camera, blobs = _scene(yaw_deg)
    truth = solve(blobs, robot, camera, 1.0)
    pose = follow(blobs, robot, camera, 1.0, _prior(truth, 5, -4, 8))

    assert pose and not pose.ambiguous
    np.testing.assert_allclose([pose.x, pose.y], [95, 60], atol=0.2)
    assert abs(np.degrees(pose.yaw) - yaw_deg) < 0.2
    assert pose.matches == truth.matches


def test_follow_ignores_a_stray_blob_of_a_dot_color():
    robot, camera, blobs = _scene(40)
    truth = solve(blobs, robot, camera, 1.0)
    cluttered = {k: np.vstack([v, [[1100.0, 650.0]]]) for k, v in blobs.items()}
    pose = follow(cluttered, robot, camera, 1.0, _prior(truth, 3, 3, 5))

    assert pose
    np.testing.assert_allclose([pose.x, pose.y], [95, 60], atol=0.2)


def test_follow_drops_a_wrong_nearby_blob_instead_of_failing():
    robot, camera, blobs = _scene(40)
    truth = solve(blobs, robot, camera, 1.0)
    bad = {k: v.copy() for k, v in blobs.items()}
    color = next(iter(bad))
    bad[color] = np.vstack([bad[color], bad[color][0] + [18.0, 12.0]])  # a decoy next to a dot
    pose = follow(bad, robot, camera, 1.0, _prior(truth, 2, 2, 3))

    assert pose
    np.testing.assert_allclose([pose.x, pose.y], [95, 60], atol=0.5)


def test_follow_gives_up_when_the_prior_is_far_off():
    robot, camera, blobs = _scene(40)
    truth = solve(blobs, robot, camera, 1.0)
    assert follow(blobs, robot, camera, 1.0, _prior(truth, 45, 0, 0)) is None
    assert follow(blobs, robot, camera, 1.0, _prior(truth, 0, 0, 90)) is None


def test_follow_needs_two_dots():
    robot, camera, blobs = _scene(40)
    truth = solve(blobs, robot, camera, 1.0)
    one = {next(iter(blobs)): blobs[next(iter(blobs))][:1]}
    assert follow(one, robot, camera, 1.0, truth) is None


def test_solve_time_budget_caps_a_cluttered_frame():
    robot, camera, _ = _scene(0)
    rng = np.random.default_rng(1)
    blobs = {c: rng.uniform([300, 250], [900, 600], size=(3, 2)) for c in ("pink", "green", "yellow")}
    start = time.perf_counter()
    solve(blobs, robot, camera, 3.0, budget_s=0.1)  # unbounded this takes many seconds
    assert time.perf_counter() - start < 1.5


# ---- frame grabber


def test_grabber_hands_out_only_newer_frames_and_skips_the_ones_it_missed():
    counter = {"n": 0}

    def read():
        time.sleep(0.005)
        counter["n"] += 1
        return np.full((2, 2, 3), counter["n"] % 255, np.uint8)

    grabber = FrameGrabber(read, lambda: None).start()
    try:
        _, _, first = grabber.wait_newer(0, 1.0)
        time.sleep(0.1)  # a slow consumer
        _, _, second = grabber.wait_newer(first, 1.0)
        assert second > first + 1  # the frames in between were dropped, not queued
        assert grabber.wait_newer(second + 10_000, 0.05) is None
    finally:
        grabber.stop()


def test_grabber_reports_the_end_and_errors():
    def read():
        raise RuntimeError("camera stopped returning frames")

    grabber = FrameGrabber(read, lambda: None).start()
    assert grabber.wait_newer(0, 1.0) is None
    assert grabber.ended and "camera stopped" in grabber.error


def test_replay_grabber_loops_the_images(tmp_path):
    for i, v in enumerate((50, 200)):
        cv2.imwrite(str(tmp_path / f"f{i}.png"), np.full((4, 6, 3), v, np.uint8))
    grabber = replay_grabber(tmp_path, fps=500)
    try:
        seen, values = 0, []
        for _ in range(5):
            frame, _, seen = grabber.wait_newer(seen, 1.0)
            values.append(int(frame[0, 0, 0]))
        assert set(values) == {50, 200}
    finally:
        grabber.stop()


# ---- live loop + server, with a stand-in tracker so no calibration is needed


class FakeTracker:
    def __init__(self, fail=None):
        self.priors, self.fail = [], fail

    def process(self, frame, name, t, prior=None):
        if self.fail:
            raise self.fail
        self.priors.append(prior)
        pose = Pose(10.0, 20.0, 0.5, 0.3, {"left_front": 0, "left_back": 1})
        record = {
            "frame": name, "t": t, "ok": True, "pos_mm": [10.0, 20.0, 34.9], "yaw_deg": 28.6,
            "quat_wxyz": [0.97, 0, 0, 0.25], "diag": {"reproj_px": 0.3, "n_markers": 2},
            "reason": None,
        }
        return Result(record, frame, pose, "full" if prior is None else "follow")


def _grabber(tmp_path, n_frames=None):
    cv2.imwrite(str(tmp_path / "a.png"), np.full((40, 60, 3), 90, np.uint8))
    return replay_grabber(tmp_path, fps=100)


def test_live_stream_serves_records_video_and_seeds_each_frame_with_the_last_pose(tmp_path):
    fake = FakeTracker()
    record_file = tmp_path / "rec" / "poses.jsonl"
    record_file.parent.mkdir()
    img_dir = tmp_path / "imgs"
    img_dir.mkdir()
    live = LiveTracker(fake, _grabber(img_dir), record_file)

    async def go():
        async with TestClient(TestServer(build_app(live=live))) as c:
            assert (await (await c.get("/api/scene")).json())["live"] is True
            ws = await c.ws_connect("/ws")
            records = [await asyncio.wait_for(ws.receive_json(), 2) for _ in range(4)]
            assert records[0]["frame"].startswith("live_")
            d = records[-1]["diag"]
            assert d["mode"] == "follow" and d["ms"] >= 0 and d["n_markers"] == 2
            assert "fps" in d

            jpg = await c.get("/live.jpg")
            assert jpg.status == 200 and (await jpg.read())[:2] == b"\xff\xd8"

            stream = await c.get("/live.mjpg")
            assert stream.headers["Content-Type"].startswith("multipart/x-mixed-replace")
            head = await asyncio.wait_for(stream.content.readuntil(b"\r\n\r\n"), 2)
            assert head.startswith(b"--frame") and b"image/jpeg" in head
            stream.close()

    asyncio.run(go())
    assert fake.priors[0] is None and all(p is not None for p in fake.priors[1:])
    lines = [json.loads(x) for x in record_file.read_text().splitlines()]
    assert len(lines) >= 4 and lines[0]["diag"]["mode"] == "full"


def test_live_reports_a_wrong_camera_resolution_and_stops(tmp_path):
    live = LiveTracker(FakeTracker(fail=ValueError("resolution differs from the calibration")),
                       _grabber(tmp_path))

    async def go():
        async with TestClient(TestServer(build_app(live=live))) as c:
            ws = await c.ws_connect("/ws")
            msg = await asyncio.wait_for(ws.receive_json(), 2)
            assert msg["ok"] is False and "resolution" in msg["reason"] and "60x40" in msg["reason"]

    asyncio.run(go())


def test_live_reports_when_the_camera_dies():
    def read():
        raise RuntimeError("camera stopped returning frames")

    live = LiveTracker(FakeTracker(), FrameGrabber(read, lambda: None).start())

    async def go():
        async with TestClient(TestServer(build_app(live=live))) as c:
            ws = await c.ws_connect("/ws")
            msg = await asyncio.wait_for(ws.receive_json(), 3)
            assert msg["frame"] == "live_end" and "camera stopped" in msg["reason"]

    asyncio.run(go())


def test_live_jpg_is_404_before_the_first_frame_and_without_live(tmp_path):
    async def go():
        async with TestClient(TestServer(build_app())) as c:
            assert (await c.get("/live.jpg")).status == 404
            assert (await (await c.get("/api/scene")).json())["live"] is False

    asyncio.run(go())
