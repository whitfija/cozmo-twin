# cozmo_twin package

| path | content | status |
| --- | --- | --- |
| `cli.py` | `twin` entry point | `check-config`, `tune`, `calibrate`, `track` (`--input` / `--live`), `serve`, `synth` |
| `config.py` | loads and validates `config/*.toml` | done |
| `core/` | geometry, frame conversions | `geometry.py`, `frames.py` (world <-> viewer) |
| `capture/` | webcam, image and folder sources | `sources.py` (camera, image files), `live.py` (frame-grabber thread, folder replay) |
| `vision/` | HSV, Harris, blobs, markers | `markers.py`, `tune.py` |
| `calibration/` | board control points, calibration | `board.py`, `capture.py`, `calibrate.py` |
| `tracking/` | robot pose (x, y, yaw), overlays | `pose.py`, `track.py` (`Tracker`), `live.py` (live loop) (no 6-DOF diagnostic yet) |
| `evaluation/` | validation, synthetic data | `synth.py` (planned: `twin validate`) |
| `viewer/` | server and static web app | `server.py`, `static/` (page, three.js vendored) |

printable platform: `src/tools/build_platform_pdf.py`. See the [project plan](../../PROJECT_PLAN.md).

## color tuning

run from the repo root:

```
uv run twin tune
```

| option | what it does |
| --- | --- |
| `--index N` | camera number (default 0) |
| `--backend dshow\|msmf\|any` | camera backend (default `dshow`) |
| `--flip` | mirror the frame |
| `--input PATH` | tune on an image or folder instead of the camera |

### controls

| control | action |
| --- | --- |
| `1` `2` `3` | select pink, green, yellow |
| left-click a dot | set the selected color from that spot (replaces its ranges) |
| right-click a dot | widen the selected color to also cover that spot |
| `m` | show the selected color's mask |
| `space` | freeze / unfreeze the camera |
| `n` `p` | next / previous image (`--input` only) |
| `s` | save to `config/colors.toml` |
| `w` | save a snapshot to `data/captures/` (no overlay) |
| `d` | camera driver settings (camera only, may not work on every webcam or backend) |
| `q` or `Esc` | quit without saving |

sliders: hue low / high (degrees, low > high wraps through red), min saturation, min value, min / max blob area (pixels). area limits apply to all colors.

### workflow

1. press `1`, left-click one pink dot, right-click the other pink dots
2. turn the robot and right-click any dot that is missed
3. repeat with `2` (green) and `3` (yellow)
4. check `m` for stray areas; raise min saturation or min value if there are many
5. press `s`

## calibration capture

```
uv run twin calibrate capture
```

takes 10 views of the L (move the L, not the camera), then one final empty shot where you will track.
views go to `data/calib/`, the final shot to `data/session/empty_L.png`.

| key | action |
| --- | --- |
| `s` | take the shot. refused unless both faces are detected, or if too close to an earlier view |
| `u` | delete the last view |
| `d` | camera driver settings |
| `q` or `Esc` | quit; running again resumes |

options: `--views N`, `--out DIR`, `--index N`, `--backend dshow|msmf|any`, `--flip`.
to start over, delete `data/calib/`.

## calibration

run after capture, in this order:

```
uv run twin calibrate board        # measures the wall position; paste the values into board.toml
uv run twin calibrate intrinsics   # writes out/calib/camera.json
uv run twin calibrate extrinsics   # writes out/calib/extrinsics.json and an overlay image
```

- redo `board` only if the L is rebuilt or bent.
- redo `extrinsics` (with a new empty shot) whenever the camera or the L moves.
- corners are found with `cv2.findChessboardCornersSB`. `board` and the lens distortion also use cv2; the projection matrix, decomposition and extrinsics are in `core/geometry.py`.

## tracking

```
uv run twin track --input data/shots     # an image or a folder
```

writes `out/poses.jsonl` and `out/overlays/`. in an overlay, black crosses are detected dots,
red circles are model dots used for the pose, grey circles are model dots not used.

- needs measured dot positions in `config/robot.toml`.
- a frame is `ok: false` if fewer than 2 dots agree, or if two different poses fit about equally
  well (for example only the two yellow dots visible).

## viewer

```
uv run twin synth                    # fake poses on a lap of the floor, no camera needed
uv run twin serve --results out      # pages through out/poses.jsonl with the overlay images
```

open http://127.0.0.1:8000/. options: `--port N`, `--model PATH` (default `viewer/static/robot.glb`), `synth --fps N`.
see [model notes](viewer/static/README.md) for exporting the robot from Blender.

| control | action |
| --- | --- |
| drag / wheel / right-drag | rotate / zoom / pan the view |
| `front` `top` `side` `angle` | view presets (the front one is roughly the webcam's view) |
| follow robot | orbit centre tracks the robot |
| show: floor, wall, stickers, model, trail, robot axes, grid | toggles |
| stickers see-through, model opacity | see the dots through the body |
| left / right, Home / End, slider, list | step through frames (`serve` only) |
| `?demo=1` | recording layout: overlay image left, 3D right |

frames with `ok: false` stay in the list and the 3D robot is hidden for them. the scene is in mm: world X right, Y toward the wall, Z up, converted by `core/frames.py` (and `scene.js`, which must match).
a producer can send pose JSON to `ws://127.0.0.1:8000/ws` and every open viewer shows it.

## live

```
uv run twin track --live --open                        # webcam 0, opens the viewer
uv run twin track --live --index 1 --flip              # another camera; --flip if you captured with it
uv run twin track --live --record out/live             # also write out/live/poses.jsonl
uv run twin track --live --replay data/captures        # no camera: loop a folder at --replay-fps
```

runs the viewer server and the tracker in one process (`--port`, default 8000). the camera must give the calibrated
resolution (1280x720) or the stream stops with a message. the page shows the annotated camera view
(`/live.mjpg`) and a `rate` line: fps, ms per frame, and `follow` (started from the last pose) or `full`
(searched every match, capped at 120 ms). `smooth live motion` eases the model between poses; short dropouts
(under 0.5 s) keep the last pose, longer ones hide the robot, and the page says when no data arrives.
use the same camera index, backend and `--flip` as `twin calibrate capture`, and redo `extrinsics` if the camera moved.
