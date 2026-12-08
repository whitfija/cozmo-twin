cozmo model at https://codeberg.org/RazuProject/og-cozmo-model.git

L-box
- checkerboard (black and white)
- 2 sheets, 7.5 inches by 5 inches
- square = 0.875in (22.225 mm), 8 x 5 squares, 7 x 4 inner corners
- wall measured with `twin calibrate board` (plane_y 130.1, lean 2.0 deg)

color calibration sheets
- notecard with all colors, mapping
- (replaced by `twin tune` on live camera / saved shots -> config/colors.toml)

checkerboard theme for slides

camera (1280x720 webcam)
- fx 913, fy 909, strong radial distortion (k1 -0.198, k2 0.456)
- sits ~267 mm in front of the floor, ~212 mm up, pitched ~24 deg down
- reprojection: intrinsics 0.84 px own / 0.54 cv2, extrinsics 0.77 px own / 0.44 cv2

robot markers (as built, differs from plan)
- no flat plate. 6 stickers straight on cozmo: pink x2 (left), green x2 (right), yellow x2 (top)
- measured in inches, converted to mm, in `config/robot.toml`. origin = robot center, `plate.height_mm` = 34.925 (center height above floor)
- 4 x 2.25 x 2.75 in (length x width x height)
- pose = (x, y, yaw) on the floor, solved from any 2+ visible dots

---
# checklist

## 0. foundation

- [x] uv project, folders, configs, config loader
- [x] board corner points, platform PDF generator
- [x] `uv sync`, `pytest`, `twin check-config` pass (9 tests)
- [x] frame conversion helpers (`core/frames.py`, tested); geometry (project, projection matrix, decompose, extrinsics) done
- [x] synthetic tests: calibration and pose recover known values

## 1. viewer with fake poses

- [x] export cozmo to `viewer/static/robot.glb` (glb, +Y up; no origin / scale / rotation needed, viewer fits it)
- [x] viewer shows the L (toggleable) and the model, stickers toggleable, orbit camera
- [ ] `twin synth` drives it around, 90° yaw looks right (built; transforms checked in node, eyeball it)

## 2. physical setup

- [x] print sheets at 100% (check scale bar)
- [x] glue to cardboard, brace wall at 90°
- [x] measure squares and wall position, update `board.toml` (confirm 22.225 was measured, not just 7/8 in converted)
- [x] marker plate -> changed: stickers go directly on cozmo (pink L/R, green, yellow top)
- [x] measure dots (x fwd, y left, z up) and update `robot.toml`
- [x] robot origin = center of robot (`plate_to_body` still loaded but unused; match to model origin in the viewer)
- [ ] recheck yellow back dot z (1.225 in vs 1.375 front)
- [ ] check no dot sits on the head or lift, or hold head/lift at fixed angles while tracking
- [x] ~~color notecard photo~~ colors tuned with `twin tune`
- [x] mount camera
- [ ] confirm focus / exposure / white balance are locked (`d` in capture/tune opens driver settings)
- [x] capture 10 calibration images + empty-L shot

## 3. calibration

- [x] corner find (auto, `findChessboardCornersSB`, replaced click + snap)
- [x] intrinsics, reprojection RMS recorded (own 0.84 px)
- [x] compare with `cv2.calibrateCamera` (0.54 px, distortion terms used to undistort)
- [x] extrinsics (own 0.77 px, cv2 0.44)

## 4-6. tracking

- [x] marker detection: pink / green / yellow blobs, labeled by color (cv2 HSV + contours)
- [x] constrained pose (x, y, yaw) with overlay, ambiguity flag for weak 2-dot cases
- [ ] full 6-DOF diagnostic (tilt, z offset); plan's homography path no longer fits non-coplanar dots, use `cv2.solvePnP` as reference
- [x] folder mode -> `poses.jsonl` + overlays
- [x] paged viewer for the folder results (`twin serve --results out`)
- [x] re-run `twin track` on `data/captures` with measured dots: 0.1-2.7 px, all 4 ok
- [ ] tests for markers / track (only pose is covered)

## 7. validation

- [ ] capture accuracy set: known positions + headings, truth in a csv
- [ ] grid placement error table
- [ ] translation and rotation tests
- [ ] repeatability: same spot x5
- [ ] z / tilt consistency plot (needs 6-DOF diagnostic)
- [ ] compare with `cv2.solvePnP`
- [ ] `twin validate` (evaluation/ is empty)

## 8. live + deliverables

- [x] `twin track --live`: camera thread (newest frame only), fast `follow` from the last pose, full search capped at 120 ms, MJPEG overlay + WebSocket poses, viewer smoothing / hold / stall notice, `--record`, `--replay` (no camera). 34 tests
- [ ] run `--live` on the real webcam: check fps, `follow` vs `full` share, dropouts while driving
- [ ] demo layout, record with OBS
- [ ] report
- [ ] presentation

## later

- [ ] head and lift angles
- [ ] one stretch goal

## decisions open

- [ ] corners + color thresholding: keep cv2 (say so in report) or write by hand (A1/A4)?

---
# next

1. try `twin track --live` with the real camera and robot (then `--record` a short drive)
2. accuracy capture pipeline (grid + rotations, truth csv) + `twin validate`
3. demo recording (`?demo=1` + OBS)
