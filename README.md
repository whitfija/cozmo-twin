# cozmo-twin

digital twin experiments for an [anki cozmo](https://anki.bot/products/cozmo-robot), for CCNY [CSC I6716 - Computer Vision](https://ccny-graduate.catalog.cuny.edu/courses/0458041/general-aoYks) Fall 2026 course

## current scope:
1. calibrate camera from printed checkerboard L (floor + back wall)
2. find colored marker stickers
3. solve plate's pose from marker points, in the checkboard's world frame
4. write json pose per frame, view on webpage with matching 3d cozmo model

### cozmo model
not included in repo. get at https://codeberg.org/RazuProject/og-cozmo-model.git.
- expects glb from blender
- check measurements and licenses

## install

needs [uv](https://docs.astral.sh/uv/).

```bash
uv sync
```
requires python 3.11+

### prep platform
```
uv run python src/tools/build_platform_pdf.py
```

writes `out/platform.pdf` (floor and back wall, US Letter; `--paper a4` for A4). print at 100% / actual size and check the scale bar.

## usage
```bash
uv run twin calibrate intrinsics --input data/calib/
uv run twin calibrate extrinsics --input data/session/empty_L.jpg
uv run twin track --input data/session/frames/
uv run twin track --live --source 0
uv run twin serve --results out/
uv run twin synth            # fake poses, no camera
```

## layout

```
config/        board, robot, and tracking settings (TOML)
src/cozmo_twin/  package: geometry, imaging, calibration, markers, pose, server, viewer
tests/         synthetic-world tests
```

## docs
see - [package layout](src/cozmo_twin/README.md)
