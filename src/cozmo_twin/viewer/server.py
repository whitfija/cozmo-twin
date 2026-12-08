"""serves the viewer, the scene description, saved poses, and live poses over a WebSocket.

live mode also streams the annotated camera view as MJPEG at /live.mjpg (latest frame: /live.jpg)."""

import asyncio
import contextlib
import json
import re
import time
import webbrowser
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np
from aiohttp import WSCloseCode, WSMsgType, web

from cozmo_twin.config import Board, Robot, load_board, load_robot
from cozmo_twin.evaluation.synth import synth_pose

if TYPE_CHECKING:
    from cozmo_twin.tracking.live import LiveTracker

STATIC = Path(__file__).resolve().parent / "static"
DEFAULT_MODEL = STATIC / "robot.glb"
_NAME = re.compile(r"^[\w.-]+$")


def scene_description(board: Board, robot: Robot) -> dict:
    """what the viewer needs to draw: the two sheets in world coordinates, and the robot's dots."""
    yaw, lean = np.radians([board.wall_yaw_deg, board.wall_lean_deg])

    def face(f, origin, u, v):
        return {
            "name": f.name,
            "origin": [float(c) for c in origin],
            "u": [float(c) for c in u],
            "v": [float(c) for c in v],
            "width_mm": f.sheet_width_mm,
            "height_mm": f.sheet_height_mm,
            "squares_x": f.squares_x,
            "squares_y": f.squares_y,
            "square_x_mm": f.square_x_mm,
            "square_y_mm": f.square_y_mm,
        }

    return {
        "floor": face(board.floor, (0, 0, 0), (1, 0, 0), (0, 1, 0)),
        "wall": face(
            board.wall,
            (board.wall_x_offset_mm, board.wall_plane_y_mm, board.wall_bottom_z_mm),
            (np.cos(yaw), np.sin(yaw), 0),
            (0, np.sin(lean), np.cos(lean)),
        ),
        "robot": {
            "height_mm": robot.plate_height_mm,
            "size_mm": robot.size_mm,
            "markers": [{"name": m.name, "pos": list(m.pos), "color": m.color} for m in robot.markers],
        },
    }


def read_poses(results: Path | None) -> list[dict]:
    path = results / "poses.jsonl" if results else None
    if not path or not path.exists():
        return []
    lines = path.read_text(encoding="utf-8").splitlines()
    return [json.loads(line) for line in lines if line.strip()]


def build_app(
    results: Path | None = None,
    model: Path | None = None,
    config_dir: str | None = None,
    synth_fps: float = 0.0,
    live: "LiveTracker | None" = None,
) -> web.Application:
    board, robot = load_board(config_dir), load_robot(config_dir)
    scene = scene_description(board, robot)
    model_path = model or DEFAULT_MODEL
    sockets: set[web.WebSocketResponse] = set()
    feed = {"jpeg": b"", "n": 0, "closed": False}  # newest annotated camera frame
    feed_changed = asyncio.Condition()

    @web.middleware
    async def no_cache(request, handler):
        response = await handler(request)
        response.headers["Cache-Control"] = "no-store"
        return response

    async def index(_):
        return web.FileResponse(STATIC / "index.html")

    async def api_scene(_):
        return web.json_response(
            scene | {"synth": synth_fps > 0, "live": live is not None, "model": model_path.exists()}
        )

    async def api_poses(_):
        return web.json_response(read_poses(results))

    async def frame(request):
        name = request.match_info["name"]
        path = results / "overlays" / f"{name}.png" if results else None
        if not _NAME.match(name) or not path or not path.exists():
            raise web.HTTPNotFound
        return web.FileResponse(path)

    async def glb(_):
        if not model_path.exists():
            raise web.HTTPNotFound(text=f"no model at {model_path}")
        return web.FileResponse(model_path)

    async def publish_jpeg(data: bytes):
        async with feed_changed:
            feed["jpeg"], feed["n"] = data, feed["n"] + 1
            feed_changed.notify_all()

    async def live_jpg(_):
        if not feed["jpeg"]:
            raise web.HTTPNotFound(text="no live frame yet")
        return web.Response(body=feed["jpeg"], content_type="image/jpeg")

    async def live_mjpg(request):
        """multipart stream of the newest frame; a slow browser skips frames instead of lagging."""
        response = web.StreamResponse(
            headers={"Content-Type": "multipart/x-mixed-replace; boundary=frame"}
        )
        await response.prepare(request)
        last = 0
        try:
            while True:
                async with feed_changed:
                    await feed_changed.wait_for(lambda: feed["n"] > last or feed["closed"])
                    if feed["closed"]:
                        break
                    data, last = feed["jpeg"], feed["n"]
                head = f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(data)}\r\n\r\n"
                await response.write(head.encode() + data + b"\r\n")
        except (ConnectionResetError, asyncio.CancelledError):
            pass
        return response

    ended: list[dict] = []  # the live stream's final message, for viewers that connect later

    async def broadcast(record: dict, skip=None):
        if record.get("frame") == "live_end":
            ended[:] = [record]
        text = json.dumps(record)
        for ws in list(sockets):
            if ws is not skip and not ws.closed:
                await ws.send_str(text)

    async def ws_handler(request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        sockets.add(ws)
        if ended:
            await ws.send_str(json.dumps(ended[0]))
        try:
            async for msg in ws:  # a producer (the live tracker) sends poses; viewers receive
                if msg.type == WSMsgType.TEXT:
                    await broadcast(json.loads(msg.data), skip=ws)
        finally:
            sockets.discard(ws)
        return ws

    async def run_synth(app):
        async def loop():
            start, n = time.time(), 0
            while True:
                record = synth_pose(time.time() - start, n, robot.plate_height_mm)
                await broadcast(record)
                n += 1
                await asyncio.sleep(1 / synth_fps)

        task = asyncio.create_task(loop())
        yield
        task.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await task

    async def run_live(app):
        task = asyncio.create_task(live.run(broadcast, publish_jpeg))

        def report(t):
            if not t.cancelled() and t.exception():
                print(f"live: {type(t.exception()).__name__}: {t.exception()}")

        task.add_done_callback(report)
        yield
        task.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await task

    async def close_streams(app):  # let Ctrl-C finish instead of waiting for open connections
        async with feed_changed:
            feed["closed"] = True
            feed_changed.notify_all()
        for ws in list(sockets):
            await ws.close(code=WSCloseCode.GOING_AWAY)

    app = web.Application(middlewares=[no_cache])
    app.on_shutdown.append(close_streams)
    app.add_routes(
        [
            web.get("/", index),
            web.get("/api/scene", api_scene),
            web.get("/api/poses", api_poses),
            web.get("/frames/{name}.png", frame),
            web.get("/model.glb", glb),
            web.get("/live.jpg", live_jpg),
            web.get("/live.mjpg", live_mjpg),
            web.get("/ws", ws_handler),
            web.static("/static", STATIC),
        ]
    )
    if synth_fps > 0:
        app.cleanup_ctx.append(run_synth)
    if live is not None:
        app.cleanup_ctx.append(run_live)
    return app


def serve(
    results: Path | None,
    model: Path | None,
    port: int,
    config_dir: str | None,
    synth_fps: float,
    live: "LiveTracker | None" = None,
    open_browser: bool = False,
) -> None:
    app = build_app(results, model, config_dir, synth_fps, live)
    url = f"http://127.0.0.1:{port}/"
    print(f"viewer: {url}   (add ?demo=1 for the recording layout)")
    if open_browser:

        async def opener(app):
            webbrowser.open(url)

        app.on_startup.append(opener)
    web.run_app(app, host="127.0.0.1", port=port, print=None, shutdown_timeout=2)
