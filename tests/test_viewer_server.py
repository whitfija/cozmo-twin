import asyncio
import json

from aiohttp.test_utils import TestClient, TestServer

from cozmo_twin.evaluation.synth import synth_pose
from cozmo_twin.viewer.server import build_app


def _run(coro):
    return asyncio.run(coro)


def test_scene_poses_and_frames(tmp_path):
    (tmp_path / "overlays").mkdir()
    (tmp_path / "overlays" / "a.png").write_bytes(b"png")
    rec = {"frame": "a", "ok": True, "pos_mm": [1, 2, 3], "yaw_deg": 0}
    (tmp_path / "poses.jsonl").write_text(json.dumps(rec) + "\n")

    async def go():
        async with TestClient(TestServer(build_app(tmp_path, tmp_path / "none.glb"))) as c:
            scene = await (await c.get("/api/scene")).json()
            assert scene["model"] is False and scene["synth"] is False
            assert scene["floor"]["origin"] == [0, 0, 0]
            assert len(scene["robot"]["markers"]) == 6
            assert scene["robot"]["size_mm"][0] == 101.6
            assert (await (await c.get("/api/poses")).json()) == [rec]
            assert (await c.get("/frames/a.png")).status == 200
            assert (await c.get("/frames/missing.png")).status == 404
            assert (await c.get("/frames/..%2Fposes.jsonl.png")).status == 404
            assert (await c.get("/model.glb")).status == 404
            assert (await c.get("/")).status == 200
            assert (await c.get("/static/main.js")).status == 200
            assert (await c.get("/static/vendor/three/three.module.min.js")).status == 200

    _run(go())


def test_websocket_relays_to_other_viewers(tmp_path):
    async def go():
        async with TestClient(TestServer(build_app(tmp_path))) as c:
            producer, viewer = await c.ws_connect("/ws"), await c.ws_connect("/ws")
            await asyncio.sleep(0.05)
            await producer.send_str(json.dumps({"frame": "live1", "ok": False}))
            msg = await asyncio.wait_for(viewer.receive_json(), 1)
            assert msg["frame"] == "live1"

    _run(go())


def test_synth_stream(tmp_path):
    async def go():
        async with TestClient(TestServer(build_app(tmp_path, synth_fps=50))) as c:
            ws = await c.ws_connect("/ws")
            msg = await asyncio.wait_for(ws.receive_json(), 1)
            assert msg["frame"].startswith("synth_")

    _run(go())


def test_synth_poses_stay_on_the_sheet():
    for n in range(1, 400):
        p = synth_pose(n * 0.1, n, 34.9)
        if p["ok"]:
            x, y, z = p["pos_mm"]
            assert 20 < x < 170 and 15 < y < 112 and z == 34.9
        else:
            assert n % 97 == 0 and p["reason"]
