"""command line interface"""

import argparse

from cozmo_twin.config import load_board, load_robot, load_tracking


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(prog="twin", description="cozmo digital twin")
    parser.add_argument("--config", help="config directory")
    sub = parser.add_subparsers(dest="command")
    sub.add_parser("check-config", help="load and validate the TOML files")
    args = parser.parse_args(argv)

    if args.command == "check-config":
        load_board(args.config)
        load_robot(args.config)
        load_tracking(args.config)
        print("config ok")
    else:
        parser.print_help()
