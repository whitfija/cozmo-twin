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
    track = sub.add_parser("track", help="robot pose from saved images, or live from the camera")
    track.add_argument("--input", type=Path, help="image or folder (-> out/poses.jsonl)")
    track.add_argument("--live", action="store_true", help="camera -> viewer in real time")
    track.add_argument("--out", type=Path, default=Path("out"))
    track.add_argument("--calib", type=Path, default=Path("out/calib"))
    track.add_argument("--index", type=int, default=0, help="camera index (--live)")
    track.add_argument("--backend", choices=["dshow", "msmf", "any"], default="dshow")
    track.add_argument("--flip", action="store_true", help="mirror like the calibration capture")
    track.add_argument("--replay", type=Path, help="--live from an image folder, no camera")
    track.add_argument("--replay-fps", type=float, default=10.0)
    track.add_argument("--port", type=int, default=8000, help="viewer port (--live)")
    track.add_argument("--model", type=Path, help="glb file (--live)")
    track.add_argument("--record", type=Path, help="--live: also write poses.jsonl to this folder")
    track.add_argument("--open", action="store_true", help="--live: open the viewer in a browser")
    validate = sub.add_parser("validate", help="accuracy against known placements")
    vsteps = validate.add_subparsers(dest="step", required=True)
    truth_default = Path("data/validation/truth.csv")
    vplan = vsteps.add_parser("plan", help="write a truth csv of placements on the floor corners")
    vplan.add_argument("--truth", type=Path, default=truth_default)
    vplan.add_argument("--force", action="store_true", help="overwrite an existing csv")
    vcap = vsteps.add_parser("capture", help="take one shot per truth row with the camera")
    vcap.add_argument("--truth", type=Path, default=truth_default)
    vcap.add_argument("--images", type=Path, default=Path("data/validation"))
    vcap.add_argument("--calib", type=Path, default=Path("out/calib"))
    vcap.add_argument("--index", type=int, default=0, help="camera index")
    vcap.add_argument("--backend", choices=["dshow", "msmf", "any"], default="dshow")
    vcap.add_argument("--flip", action="store_true", help="mirror like the calibration capture")
    vrun = vsteps.add_parser("run", help="track the shots, compare with the truth, write a report")
    vrun.add_argument("--truth", type=Path, default=truth_default)
    vrun.add_argument("--images", type=Path, default=Path("data/validation"))
    vrun.add_argument("--out", type=Path, default=Path("out/validation"))
    vrun.add_argument("--calib", type=Path, default=Path("out/calib"))
    vrun.add_argument("--no-plots", action="store_true")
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
        if args.live == (args.input is not None):
            parser.error("track: give exactly one of --input or --live")
        if args.replay and not args.live:
            parser.error("track: --replay goes with --live")
        if args.live:
            from cozmo_twin.tracking.live import run as run_live

            run_live(
                args.calib, args.config, args.index, args.backend, args.flip, args.replay,
                args.replay_fps, args.port, args.model, args.record, args.open,
            )
        else:
            from cozmo_twin.tracking.track import run as run_track

            run_track(args.input, args.out, args.calib, args.config)
    elif args.command in ("serve", "synth"):
        from cozmo_twin.viewer.server import serve as run_server

        synthetic = args.command == "synth"
        results = None if synthetic else args.results
        run_server(results, args.model, args.port, args.config, args.fps if synthetic else 0.0)
    elif args.command == "validate":
        from cozmo_twin.evaluation import validate as val

        if args.step == "plan":
            val.plan(args.truth, args.force, args.config)
        elif args.step == "capture":
            from cozmo_twin.evaluation.capture import run as run_capture

            run_capture(
                args.truth, args.images, args.calib, args.config, args.index, args.backend, args.flip
            )
        else:
            val.run(args.truth, args.images, args.out, args.calib, args.config, not args.no_plots)
    elif args.command == "tune":
        from cozmo_twin.vision.tune import run

        run(args.config, args.input, args.index, args.backend, args.flip)
    else:
        parser.print_help()
