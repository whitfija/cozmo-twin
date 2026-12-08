"""command line interface"""

import argparse
from pathlib import Path

from cozmo_twin.config import load_board, load_robot, load_tracking


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(prog="twin", description="cozmo digital twin")
    parser.add_argument("--config", help="config directory")
    sub = parser.add_subparsers(dest="command")
    sub.add_parser("check-config", help="load and validate the TOML files")
    tune = sub.add_parser("tune", help="tune marker colors with the camera")
    tune.add_argument("--input", type=Path, help="image or folder instead of the camera")
    tune.add_argument("--index", type=int, default=0, help="camera index")
    tune.add_argument("--backend", choices=["dshow", "msmf", "any"], default="dshow")
    tune.add_argument("--flip", action="store_true", help="mirror the frame horizontally")
    calibrate = sub.add_parser("calibrate", help="camera calibration")
    steps = calibrate.add_subparsers(dest="step", required=True)
    capture = steps.add_parser("capture", help="take the calibration images")
    capture.add_argument("--out", type=Path, default=Path("data"))
    capture.add_argument("--views", type=int, default=10)
    capture.add_argument("--index", type=int, default=0, help="camera index")
    capture.add_argument("--backend", choices=["dshow", "msmf", "any"], default="dshow")
    capture.add_argument("--flip", action="store_true", help="mirror the frame horizontally")
    for step, default, text in (
        ("board", "data/calib", "measure where the wall is"),
        ("intrinsics", "data/calib", "camera model from the calibration views"),
        ("extrinsics", "data/session/empty_L.png", "camera pose from the empty-L shot"),
    ):
        p = steps.add_parser(step, help=text)
        p.add_argument("--input", type=Path, default=Path(default))
        p.add_argument("--out", type=Path, default=Path("out/calib"))
    track = sub.add_parser("track", help="robot pose from saved images")
    track.add_argument("--input", type=Path, required=True, help="image or folder")
    track.add_argument("--out", type=Path, default=Path("out"))
    track.add_argument("--calib", type=Path, default=Path("out/calib"))
    serve = sub.add_parser("serve", help="3D viewer in the browser")
    serve.add_argument("--results", type=Path, default=Path("out"), help="folder with poses.jsonl")
    serve.add_argument("--model", type=Path, help="glb file (default viewer/static/robot.glb)")
    serve.add_argument("--port", type=int, default=8000)
    synth = sub.add_parser("synth", help="viewer driven by fake poses, no camera")
    synth.add_argument("--model", type=Path)
    synth.add_argument("--port", type=int, default=8000)
    synth.add_argument("--fps", type=float, default=20.0)
    args = parser.parse_args(argv)

    if args.command == "check-config":
        load_board(args.config)
        load_robot(args.config)
        load_tracking(args.config)
        print("config ok")
    elif args.command == "calibrate" and args.step != "capture":
        from cozmo_twin.calibration import calibrate as cal

        step = {
            "board": cal.measure_wall,
            "intrinsics": cal.intrinsics,
            "extrinsics": cal.extrinsics,
        }[args.step]
        step(args.input, args.out, args.config)
    elif args.command == "calibrate":
        from cozmo_twin.calibration.capture import run as run_capture

        run_capture(args.config, args.out, args.views, args.index, args.backend, args.flip)
    elif args.command == "track":
        from cozmo_twin.tracking.track import run as run_track

        run_track(args.input, args.out, args.calib, args.config)
    elif args.command in ("serve", "synth"):
        from cozmo_twin.viewer.server import serve as run_server

        synthetic = args.command == "synth"
        results = None if synthetic else args.results
        run_server(results, args.model, args.port, args.config, args.fps if synthetic else 0.0)
    elif args.command == "tune":
        from cozmo_twin.vision.tune import run

        run(args.config, args.input, args.index, args.backend, args.flip)
    else:
        parser.print_help()
