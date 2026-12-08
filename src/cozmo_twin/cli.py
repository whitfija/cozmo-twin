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
    args = parser.parse_args(argv)

    if args.command == "check-config":
        load_board(args.config)
        load_robot(args.config)
        load_tracking(args.config)
        print("config ok")
    elif args.command == "tune":
        from cozmo_twin.vision.tune import run

        run(args.config, args.input, args.index, args.backend, args.flip)
    else:
        parser.print_help()
