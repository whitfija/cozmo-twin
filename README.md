# cozmo-twin

digital twin experiments for an [anki cozmo](https://anki.bot/products/cozmo-robot), for CCNY [CSC I6716 - Computer Vision](https://ccny-graduate.catalog.cuny.edu/courses/0458041/general-aoYks) Fall 2026 course

![logo](docs/img/logo.png)

## current scope:

1. calibrate camera from printed checkerboard L (floor + back wall)
2. find colored marker stickers (pink, green, yellow) on the robot
3. solve the robot's floor pose (x, y, yaw) from the visible dots, in the checkerboard's world frame
4. write json pose per frame, view on webpage with matching 3d cozmo model

### cozmo model

see [model info](src/cozmo_twin/viewer/static/README.md)

## install

needs [uv](https://docs.astral.sh/uv/).

```bash
uv sync
```

requires python 3.14+

### prep platform

```
uv run python src/tools/build_platform_pdf.py
```

writes `out/platform.pdf` (floor and back wall, US Letter; `--paper a4` for A4). print at 100% / actual size and check the scale bar.
`--card` writes `out/card.pdf` instead: robot placement cards for `twin validate`.

## usage

```bash
uv run twin tune                                   # tune marker colors
uv run twin calibrate capture                      # 10 views + empty-L shot
uv run twin calibrate board                        # measure the wall
uv run twin calibrate intrinsics
uv run twin calibrate extrinsics
uv run twin track --input data/captures            # image or folder -> out/poses.jsonl
uv run twin serve --results out                    # viewer over out/poses.jsonl
uv run twin track --live --open                    # webcam -> pose -> viewer, in real time
uv run twin synth                                  # viewer with fake poses, no camera
uv run twin validate plan                          # truth csv: 29 placements on floor corners
uv run twin validate capture                       # one camera shot per placement
uv run twin validate run                           # error tables + plots in out/validation/
```

step by step, what to redo when something changes, and troubleshooting: see [pipeline](pipeline.md).
accuracy validation is step 5 there.

## status

see the status section of the [project plan](PROJECT_PLAN.md). robot dot positions are in `config/robot.toml` (origin at the robot center).

## layout

```
config/        board, robot, and tracking settings (TOML)
src/cozmo_twin/  package: geometry, imaging, calibration, markers, pose, server, viewer
tests/         synthetic-world tests
```

## docs

- [pipeline](docs/pipeline.md): full walkthrough, setup to live
- [package layout](src/cozmo_twin/README.md): every command's keys and options
