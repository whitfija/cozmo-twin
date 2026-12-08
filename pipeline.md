# pipeline

run everything from the repo root. details for each command (keys, options) are in the
[package README](src/cozmo_twin/README.md). use the same camera settings (`--index`, `--backend`,
`--flip`) for every camera step: capture, tune and live.

## 0. once: build the rig

1. `uv run python src/tools/build_platform_pdf.py`, print `out/platform.pdf` at 100%, check the scale bar.
2. glue the floor and wall sheets to cardboard, brace the wall at about 90°.
3. measure the squares, put them in `config/board.toml`. measure the sticker centres on the robot
   (x front, y left, z up, origin at the robot centre), put them in `config/robot.toml`.
4. export the model to `src/cozmo_twin/viewer/static/robot.glb` (see [model info](src/cozmo_twin/viewer/static/README.md)).
5. `uv run twin check-config`

## 1. set up the camera

1. fix the camera about 25-30 cm above the rig, tilted down, with both sheets near the middle of the image.
2. lock focus, exposure and white balance (`d` in `capture` or `tune` opens the driver settings).
   autofocus or auto exposure changing between steps is the most common cause of bad results.
3. set the lighting you will track in (soft light, no glare on the stickers). don't move it afterwards.

## 2. calibrate the camera

```bash
uv run twin calibrate capture      # 10 views of the L (move the L, not the camera), then the empty L where you will track
uv run twin calibrate board        # only when the L is new, rebuilt or bent: paste the printed values into board.toml
uv run twin calibrate intrinsics   # -> out/calib/camera.json, prints the reprojection error
uv run twin calibrate extrinsics   # -> out/calib/extrinsics.json + out/calib/extrinsics_overlay.png
```

check `extrinsics_overlay.png`: the drawn corners should sit on the board. the reprojection error should be
about 1 px or less. after the final empty shot, keep the camera and the L where they are.

## 3. tune the sticker colors

```bash
uv run twin tune                   # live camera, robot on the rig
uv run twin tune --input data/captures    # or tune on saved shots
```

`1` `2` `3` pick pink / green / yellow, left-click a dot to set the color, right-click to widen it, `m` shows the
mask, `s` saves `config/colors.toml`. turn the robot so every dot gets checked. retune when the lighting changes.

## 4a. track saved images, view them

```bash
uv run twin tune                   # press w to save shots to data/captures (robot in different places)
uv run twin track --input data/captures   # -> out/poses.jsonl + out/overlays/
uv run twin serve --results out    # open http://127.0.0.1:8000/, step through frames
```

## 4b. or track live

```bash
uv run twin track --live --open                  # camera -> pose -> viewer
uv run twin track --live --record out/live       # also save the poses
uv run twin track --live --replay data/captures  # test without a camera
```

## what to redo when something changes

| change | redo |
| --- | --- |
| camera or L moved (even slightly) | `capture` again (with the views already in `data/calib/` it goes straight to a new empty-L shot), then `extrinsics`. if poses are still off, redo all of step 2 |
| camera focus, zoom or resolution changed | all of step 2 |
| lighting changed, or dots missed / stray blobs | step 3 |
| L rebuilt or bent | `board`, then all of step 2 |
| stickers moved | re-measure them in `robot.toml` (and step 3 if the colors changed) |

## if tracking is finicky

- run `twin track --input` on a few saved shots and look at `out/overlays/`: black crosses are the detected dots,
  red circles are the model dots used for the pose. crosses with no circle mean extra blobs (retune or clear the
  background). circles away from their crosses mean a calibration or `robot.toml` problem.
- a frame needs at least 2 dots that agree. if only the two yellow top dots show, the heading can be ambiguous.
- in live mode the `rate` line should mostly say `follow`. if it says `full` a lot, the dots keep getting lost,
  so check the lighting and the color tuning first.

other commands: `uv run twin synth` drives the viewer with fake poses, no camera needed. planned, not built yet: `twin validate`.
