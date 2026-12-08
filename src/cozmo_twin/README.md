# cozmo_twin package

| path | content | status |
| --- | --- | --- |
| `cli.py` | `twin` entry point | `check-config`, `tune` |
| `config.py` | loads and validates `config/*.toml` | done |
| `core/` | geometry, frame conversions | empty |
| `capture/` | webcam, image and folder sources | `sources.py` (camera, image files) |
| `vision/` | HSV, Harris, blobs, markers | `markers.py`, `tune.py` |
| `calibration/` | board control points, calibration | `board.py` |
| `tracking/` | plate pose, overlays | empty |
| `evaluation/` | validation, synthetic data | empty |
| `viewer/` | server and static web app | empty |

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
