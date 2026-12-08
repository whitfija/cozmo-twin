# cozmo_twin package

| path | content | status |
| --- | --- | --- |
| `cli.py` | `twin` entry point | `check-config`, `tune`, `calibrate`, `track` |
| `config.py` | loads and validates `config/*.toml` | done |
| `core/` | geometry, frame conversions | `geometry.py` (no W -> V helper yet) |
| `capture/` | webcam, image and folder sources | `sources.py` (camera, image files) |
| `vision/` | HSV, Harris, blobs, markers | `markers.py`, `tune.py` |
| `calibration/` | board control points, calibration | `board.py`, `capture.py`, `calibrate.py` |
| `tracking/` | robot pose (x, y, yaw), overlays | `pose.py`, `track.py` (no 6-DOF diagnostic yet) |
| `evaluation/` | validation, synthetic data | empty (planned: `twin validate`, `twin synth`) |
| `viewer/` | server and static web app | empty (model files only, gitignored) |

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