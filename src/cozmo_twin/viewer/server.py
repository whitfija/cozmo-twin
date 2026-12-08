"""serves the viewer, the scene description, saved poses and (later) live poses over a WebSocket."""

import asyncio
import contextlib
import json
import re
import time
from pathlib import Path

import numpy as np
from aiohttp import WSMsgType, web

from cozmo_twin.config import Board, Robot, load_board, load_robot
from cozmo_twin.evaluation.synth import synth_pose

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
) -> web.Application:
    board, robot = load_board(config_dir), load_robot(config_dir)
    scene = scene_description(board, robot)
    model_path = model or DEFAULT_MODEL
    sockets: set[web.WebSocketResponse] = set()

    @web.middleware
    async def no_cache(request, handler):
        response = await handler(request)
        response.headers["Cache-Control"] = "no-store"
        return response

    async def index(_):
        return web.FileResponse(STATIC / "index.html")

    async def api_scene(_):
        return web.json_response(scene | {"synth": synth_fps > 0, "model": model_path.exists()})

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

    async def broadcast(record: dict, skip=None):
        text = json.dumps(record)
        for ws in list(sockets):
            if ws is not skip and not ws.closed:
                await ws.send_str(text)

    async def ws_handler(request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        sockets.add(ws)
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

    app = web.Application(middlewares=[no_cache])
    app.add_routes(
        [
            web.get("/", index),
            web.get("/api/scene", api_scene),
            web.get("/api/poses", api_poses),
            web.get("/frames/{name}.png", frame),
            web.get("/model.glb", glb),
            web.get("/ws", ws_handler),
            web.static("/static", STATIC),
        ]
    )
    if synth_fps > 0:
        app.cleanup_ctx.append(run_synth)
    return app


def serve(
    results: Path | None, model: Path | None, port: int, config_dir: str | None, synth_fps: float
) -> None:
    app = build_app(results, model, config_dir, synth_fps)
    print(f"viewer: http://127.0.0.1:{port}/   (add ?demo=1 for the recording layout)")
    web.run_app(app, host="127.0.0.1", port=port, print=None)
