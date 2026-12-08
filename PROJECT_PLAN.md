# Cozmo Digital Twin: Final Scope and Plan

Track a Cozmo toy robot from **one laptop camera**, recover its 3D position and orientation using course fundamentals (camera model, calibration, homography, SVD, color blobs, corners), and show it live in a **web 3D viewer** driven by a static Cozmo model.

This supersedes `PROJECT_PLAN_REVISED.md` (box + SDK ground truth + VR) and the two-view / markerless variants in `project_pitch.md`.

---

## 0. Status (updated 2026-12-08)

Calibration, colour tuning and floor-pose tracking work on saved images. Robot dots are measured (`config/robot.toml`, origin at robot center). The viewer and live mode work (live checked on replayed captures, not yet on the webcam). Still open: an accuracy capture set and validation. The design below is the original plan; where the build differs, the deviation table says so, and the "as built" notes in later sections win.

**Working now**
- Config loading, board model, platform PDF (`src/tools/build_platform_pdf.py`).
- `twin tune` (HSV colours -> `config/colors.toml`), `twin calibrate capture | board | intrinsics | extrinsics`, `twin track --input`, `twin track --live`, `twin serve`, `twin synth`.
- Camera 1280x720: fx 913, fy 909, strong radial distortion (k1 -0.198, k2 0.456). RMS: intrinsics 0.84 px own / 0.54 px cv2; extrinsics 0.77 px own / 0.44 px cv2. Camera is about 267 mm in front of and 212 mm above the floor origin, pitched about 24° down.
- Tracking on `data/captures` (4 frames) with measured dots: all `ok`, reprojection 0.1-2.7 px (limit 3.0), one frame solved from only 2 dots. No ground truth yet, so accuracy is unquantified.
- Viewer: `twin synth` and `twin serve --results out` (aiohttp + vendored three.js): the L as two checkerboard sheets (toggle), stickers (toggle, see-through), orbit camera, view presets, trail, paged frames with the overlay image, `?demo=1` layout, WebSocket relay for live. Model is `viewer/static/robot.glb`, centered and scaled by the viewer. Checked in the browser with the real glb.
- Live (`twin track --live`): a camera thread keeps only the newest frame; each frame starts from the last good pose (`pose.follow`: nearest blob per dot, drop the worst dot if over the limit, jump limit 60 mm / 60°) and falls back to the full search, capped at 120 ms. Poses go out over the WebSocket, the overlay as MJPEG (`/live.mjpg`). The viewer smooths motion, holds the last pose through 0.5 s dropouts and says when the tracker stalls. `--record DIR` writes `poses.jsonl`; `--replay DIR` stands in for the camera. On the replayed captures: about 30-40 ms per frame on the fast path, 50-140 ms on the full search.
- 34 tests pass (config, calibration, pose, frames, server, live).

**Deviations from this plan**

| Plan | As built | Note |
| --- | --- | --- |
| L: 10x7 / 10x5 squares of 35 mm | Two 7.5x5 in sheets, 8x5 squares of 0.875 in (22.225 mm), 7x4 inner corners | Odd x even kept. Floor is only 190 x 127 mm, so placement tests have limited room. |
| Wall assumed at 90° | `twin calibrate board` measures it: plane y 130.1 mm, bottom z 1.9, x offset 0.3, yaw 0.7°, lean 2.0° | Lean is modelled, not rebuilt. |
| Click 4 corners + Harris snap | `cv2.findChessboardCornersSB` finds corners automatically | Harris by hand not written. |
| Flat marker plate, 4 dots (red/green/blue/yellow) | 6 stickers directly on Cozmo: pink x2 (left), green x2 (right), yellow x2 (top) | Dots are non-coplanar, so no plate homography. |
| Homography decomposition + constrained refine; 6-DOF diagnostic | Direct LM on (x, y, yaw) over every blob-to-dot assignment; dots must face the camera; `ambiguous` flag if a different pose fits about as well | Needs 2+ dots. No tilt / z diagnostic yet. |
| Marker detection by hand | cv2 HSV, contours, ellipse fill test | See library policy; say so in the report. |
| Pose origin at plate centre | Origin at the robot center, `plate.height_mm = 34.925` (center height above floor); `plate_to_body` is loaded but unused | Pick the origin to match the model origin. |
| Python 3.11, flat modules, `calib/` | Python 3.14, subpackages (`core capture vision calibration tracking evaluation viewer`), calibration in `out/calib/` | |
| CLI incl. `serve synth validate --live` | `check-config tune calibrate track (--input / --live) serve synth`; `validate` missing | Live runs the server in the same process (`--port`, `--record`, `--replay`, `--open`). |
| Viewer at `viewer/` with `models/cozmo.glb`; split `server.py` at package root | `viewer/server.py`, `viewer/static/`, model at `viewer/static/robot.glb`; frames in `core/frames.py`, synth in `evaluation/synth.py` | Viewer scales and centers the glb itself (length from `[size]` in `robot.toml`), so no Blender origin / scale prep. |

**Open decisions**
1. Corners and colour blobs: keep cv2 and declare it, or write them by hand for the class.
2. 6-DOF diagnostic: `cv2.solvePnP` on the matched dots is the simplest reference. `geometry.projection_matrix` needs 6+ visible non-coplanar dots, rare in practice.
3. Head and lift: if any sticker sits on them, it moves with the joint. Keep them at fixed angles while tracking, or move the sticker.
4. Two-dot poses are weak in yaw. Decide whether to raise the minimum to 3, or keep two plus the ambiguity check.

**Next**
1. Run `twin track --live` on the webcam with the robot driving; note fps and dropouts.
2. Accuracy capture pipeline (grid positions, 45° / 90° rotations, a 3-square slide, 5 repeats, truth csv) and `twin validate`.
3. Demo recording (`?demo=1` + OBS).

---

## 1. Decisions (locked)

| Topic | Decision |
| --- | --- |
| Camera | One laptop webcam. Fixed during a session. Camera input is abstracted so a phone stream or virtual camera can be added later. |
| Tracking target | Whole-robot pose, treated as one rigid body (static model). Arms and head come later (§9, phase 2). |
| Markers | Colored circle stickers on Cozmo (v1). *As built: 6 stickers on the body (pink, green, yellow), no flat plate.* Markerless is out of scope. |
| Calibration rig | A checkerboard **L** (floor + back wall). Also serves as the working platform and world frame. |
| Ground truth | None at start. Validation uses sanity checks (§8). Cozmo SDK is a future validation tool. |
| Viewer | Web app (three.js), fed by `poses.jsonl` (folder/image mode) or a WebSocket (live). |
| Model | **User-supplied, not in the repo** (link only). GLB export of the Blender Cozmo model, rescaled to the real robot. Either a single mesh, or separate `body` / `head` / `lift` nodes for phase 2. The viewer must work with either. |
| Tooling | `uv`, `src/` layout, a single `twin` CLI. |
| Platform | Windows, Python 3.14 (`pyproject.toml`). |
| Libraries | No restrictions. Class methods are implemented by hand and drive the pipeline. `cv2` is used for robustness extras and as a reference (§7). |
| Deliverables | Report, presentation, recorded demo (OBS). The viewer has a demo layout (§9). |
| L build | Printed and glued to cardboard. *As built: 7.5x5 in sheets, 22.225 mm squares (§5.1 note).* |
| Inputs | Live camera, single image, or folder (folder mode gets a paged/scrollable view). |

---

## 2. Your open questions, answered

**Does the platform/box need markers, or does calibration work it out?**
The platform needs only the **checkerboard**. No extra stickers. The checkerboard is what makes calibration work, and it doubles as the world frame. Stickers go on the robot only. Calibration recovers the camera (`K`) and, from one empty shot, where the camera sits relative to the platform (`R, T`).

**Checkerboard vs colors for the platform:** checkerboard. Corners are precisely localizable (Harris), and black/white has near-zero saturation, so it will not trigger your color-marker thresholds. Keep every color on the robot and nothing colorful on the platform.

**Box vs flat platform:** build the **L**: a floor sheet plus a back wall at 90°. Reasons:
- A flat board alone gives a homography, but not the class's projection-matrix calibration, which needs **non-coplanar** points (floor + wall).
- A permanent back wall is a free stability reference. Reproject its corners every frame and warn if the camera got bumped.
- Cost: one extra piece of cardboard. If it doesn't fit your desk setup, fall back to floor only. Then the camera calibration uses `cv2.calibrateCamera` with several views of the flat board, and you lose the class-method calibration.

**Why the platform is also a big win for tracking:** Cozmo drives on the floor, so its plate sits at a fixed height with roll ≈ pitch ≈ 0. That gives you two things:
1. A **constrained solver** with 3 unknowns (x, y, yaw) that is far better conditioned than the full 6-DOF solve. This fixes the "noisy tilt from a small plate" problem.
2. A **free validation signal**. If the unconstrained 6-DOF solve says Cozmo is tilted 8° or floating 15 mm up, you have a measurement of your error with no ground truth.

---

## 3. Scope

**In**
1. Camera calibration from the L (projection-matrix method, SVD), compared against `cv2.calibrateCamera` as reference.
2. Session extrinsics: camera pose relative to the L.
3. Color marker detection (HSV threshold, connected components, centroids).
4. Pose of the marker plate from 4 coplanar points (homography + decomposition + SVD cleanup), expressed in the L/world frame.
5. Constrained (on-floor) pose as the default output, full 6-DOF as a diagnostic.
6. Overlay debug images and a pose JSON per frame.
7. Web viewer: live and folder modes, static GLB Cozmo, platform, camera, trail.
8. Sanity-check validation (§8).
9. A demo layout that is easy to screen-record (§9).

**Phase 2 (after the above works):** split head and lift out of the rigid body and track their joint angles.

**Future / stretch:** Cozmo SDK ground truth, virtual camera input, clicked-landmark pose (no stickers), second camera + triangulation, WebXR, radial distortion in the live path, temporal smoothing.

**Out:** fully markerless model-fitting, automatic board detection beyond what Harris + snapping gives.

---

## 4. Pipeline and frames

```
setup (once):   L images ──► corners ──► calibrate ──► K (+ optional distortion)      -> calib/camera.json
session (once): empty-L image ──► extrinsics ──► T_C<-W                               -> calib/extrinsics.json
per frame:      frame ──► color markers ──► centroids ──► plate pose in camera ──► into W ──► constrain ──► JSON ──► viewer
                                                                  └─► reprojection overlay + diagnostics
```

| Frame | Definition |
| --- | --- |
| **C** camera | OpenCV convention: x right, y down, z forward |
| **W** world | Floor sheet corner is the origin, X along the floor's long edge, Y along the short edge (toward the wall), Z up. Right-handed, mm. |
| **P** plate | Origin at plate center, +X Cozmo's front, +Y left, +Z up |
| **V** viewer | three.js: y up, z toward the viewer. Meters in the viewer, or just keep mm and scale the scene. |

Pose chain: `T_W<-P = (T_C<-W)^-1 · T_C<-P`.

**Conversions live in one tested function each, in `frames.py`:**
- `W -> V`: `(x, y, z) -> (x, z, -y)` (Z-up to Y-up, keeps handedness).
- `C -> V` (only if you draw the camera or frustum): `(x, y, z) -> (x, -y, -z)` before applying `W -> V` as appropriate.
- Put a note on the sign convention at the top of `geometry.py` and unit-test round trips and a known rotation (90° yaw).

---

## 5. Physical setup

### 5.1 The L (platform + wall), hand-made

> **As built:** two 190.5 x 127 mm sheets, 8x5 squares of 22.225 mm, 7x4 inner corners, measured wall pose in `board.toml`. The 35 mm numbers below are the original plan.

- **Floor:** 10 × 7 squares of 35 mm (350 × 245 mm), inner corners 9 × 6.
- **Back wall:** 10 × 5 squares of 35 mm (350 × 175 mm), inner corners 9 × 4.
- Inner corners are odd × even on both faces. That breaks 180° symmetry, so labeling can't silently flip. **Don't change the square counts to even × even or odd × odd.**
- Larger squares than a printed board (35 mm vs 30 mm) because hand-drawn error is a smaller fraction of a bigger square, and the corners are easier to snap to.
- **Build tips (cardboard):**
  - Use flat, stiff pieces. Corrugated cardboard warps, so glue or tape it to a second layer, or use foam board if you can get some.
  - Brown cardboard is a poor white. Cover it with white paper (glued flat, no bubbles) or paint it matte white.
  - Pencil the grid first with a ruler and a square, then fill alternate squares with **matte black** (marker or flat paint). Glossy black produces glare in the lamp.
  - Alternative: print the pattern on regular paper at 35 mm squares, one tile per sheet cut on square boundaries, and glue them down tight. Tile seams cost about as much accuracy as hand drawing, so pick whichever is less work.
  - Join the floor and wall at 90° with a rigid brace (glued cardboard triangles, or a book corner during use). Check the angle with a square. This is your biggest geometric risk: if the wall leans, calibration absorbs the error.
- **Measure what you actually made.** Don't trust 35 mm. Measure the span across the whole 9-corner row and divide, which averages out per-square error, and do the same along the other axis and on the wall. Put the measured values in `config/board.toml`. These feed straight into calibration and every mm you report.
- If the two axes measure differently (say 35.2 and 34.8), allow separate `square_x_mm` and `square_y_mm` per face.
- Optional small dot at the origin corner so you never mix up (0,0).
- World coordinates: floor inner corner `(i, j)` maps to `(35(i+1), 35(j+1), 0)`, using your measured values. Wall corners lie in the plane `y = 245` with `z` going up.
- Cozmo needs room to roll about. 350 × 245 mm is fine for small moves. If it feels cramped, make the floor larger and keep the wall the same width.

### 5.2 Marker plate

> **As built:** no plate. Six stickers on the robot (pink L, green R, yellow top), positions in robot frame (x front, y left, z up, origin on the floor). Positions in `robot.toml` are measured (origin at the robot center). The plate text below is the original plan.

- Flat card roughly 60 × 50 mm on top of Cozmo. **Check it clears the lift, head and cliff sensors.**
- **4 matte dots, ~12 mm**, near the corners (farther apart is better conditioned). Colors with hues well apart: red, green, blue, yellow. A fifth (orange or purple) is optional.
- Check none of Cozmo's own colors match the sticker colors.
- Measure dot centers with calipers relative to the plate center. Record in `config/robot.toml`, along with the plate's height above the floor (needed for the constrained solver).
- Buy: matte (not glossy) circle stickers, ~13 mm or 19 mm, in several colors. Get extras of each so you can swap if one reads badly under your lamp.

```toml
# config/robot.toml (replace with your measurements)
[plate]
height_mm = 55.0              # plate center height above the floor, measured

[[markers]]
name = "red";    pos = [ 25.0,  18.0, 0.0]; hue = [345, 15]
[[markers]]
name = "green";  pos = [ 25.0, -18.0, 0.0]; hue = [90, 150]
[[markers]]
name = "blue";   pos = [-25.0, -18.0, 0.0]; hue = [200, 250]
[[markers]]
name = "yellow"; pos = [-25.0,  18.0, 0.0]; hue = [45, 70]

[plate_to_body]               # fixed offset: plate frame -> model/body origin
x = 0.0; y = 0.0; z = 0.0; yaw_deg = 0.0
```

### 5.3 Camera and lighting

- Laptop webcam, **raised on books** so the lens is roughly 25–30 cm above the platform and tilted down 30–40°. A webcam at table height sees the floor at a grazing angle and your depth gets poor. Place the L 35–50 cm from the laptop so you see the floor and the wall.
- **Lock focus, exposure and white balance.** Autofocus changes `f` and silently breaks calibration. Use the same resolution every time.
  - On Windows, open the camera in OpenCV with `cv2.VideoCapture(index, cv2.CAP_DSHOW)`. It is more likely to honor `CAP_PROP_AUTOFOCUS`, `CAP_PROP_FOCUS` and `CAP_PROP_EXPOSURE` than the default MSMF backend, though many laptop webcams ignore them. Expose `--backend` and `--index` flags.
  - If OpenCV can't set them, use the camera's own app or driver panel to lock focus and exposure, or lock them in OBS (Properties on the video capture device) and read the **OBS Virtual Camera** as a normal camera index. The same trick works for recording the demo.
  - If focus can't be locked at all, calibrate and track in the same session with the L and the robot at the same distance, and expect a larger reprojection error.
- Laptop webcams are usually wide-angle with visible radial distortion. The class model ignores it. Plan: check the reprojection error near image edges, keep the L toward the center, and use the `cv2.calibrateCamera` distortion terms to undistort (§6.1).
- Soft lamp light bounced off a wall or ceiling to avoid specular glare on Cozmo and hard shadows. Matte everything.
- Phone as camera over a stream URL is an easy upgrade later: it's just another frame source.

---

## 6. Algorithms and where class material applies

### 6.1 Calibrate camera (`calibrate.py`)

> **As built:** corners from `findChessboardCornersSB` (steps 2-3 not by hand), 10 views, projection-matrix SVD by hand, cv2 distortion used to undistort.
1. Capture 10–15 images of the L from varied tilt and distance. Since the laptop camera is fixed, move the L instead (rigid L, so the angle between floor and wall stays exact).
2. RGB to gray, **Harris corners** (A4 code).
3. **Label corners (semi-manual for v1):** click the 4 outer corners of each face, fit a planar homography face-to-image, predict where all inner corners should be, **snap** each to the nearest Harris peak in a small radius. Output: `(Xw, Yw, Zw) <-> (x, y)` pairs from two non-coplanar faces.
4. **Projection-matrix method:** build the `2N × 12` system, solve by SVD (last right singular vector), decompose to `fx, fy, ox, oy, R, T`, then clean up with `R = U V^T`. (Review §4.3b, §4.2.)
5. Take the **median** intrinsics across images and flag outliers. Save `calib/camera.json`.
6. **Report reprojection RMS (px)** for your method.
7. **Quality path (for "works decently well"):** run `cv2.calibrateCamera` on the same labeled corners to get a distortion estimate and a second `K`. If radial distortion is noticeable (webcams often have it), **undistort the marker centroids and the L corners with those coefficients, then run your own pinhole pipeline on the undistorted points.** Re-run your calibration on the undistorted L corners and compare RMS before and after. Report both numbers. Your class code stays the core, and `cv2` only supplies the lens correction.
8. Keep a `--backend own|cv2` switch for calibration and pose, so you can show your method against the reference.

*Class:* camera model and coordinate systems (§3), direct vs projection-matrix calibration (§4), SVD toolbox, A3.

### 6.2 Session extrinsics
One empty-L image with `K` known: `K^-1 M ∝ [R | T]`, scale so rows of `R` have unit norm, SVD cleanup. Save `T_C<-W`. During tracking, reproject several L corners each frame and warn on drift.

### 6.3 Marker detection (`markers.py`)
1. RGB to HSV, threshold each marker's hue range (handle hue wraparound for red).
2. Clean up, **connected components**, reject by area and circularity.
3. Intensity-weighted **centroid** per blob. Four colors give four labeled points. If fewer than 4, emit `ok: false` with a reason.

*Class:* A1 (thresholding, connected components, centroids).

### 6.4 Pose of the plate (`pose.py`)

> **As built:** no homography. LM on (x, y, yaw) with z fixed, trying all blob-to-dot matches (see Status). Full 6-DOF is not implemented.
1. **DLT homography** `H` from plate `(X, Y)` to image `(x, y)` over 4+ points, with point normalization (your A4 8-point code) and SVD.
2. Decompose with known `K`: `r1 = K^-1 h1 / |K^-1 h1|`, `r2 = K^-1 h2 / |K^-1 h2|`, `r3 = r1 × r2`, `t = K^-1 h3 / |K^-1 h1|`. Force `t_z > 0`.
3. Orthonormalize `R = [r1 r2 r3]` with SVD.
4. Chain into W. This gives the full 6-DOF pose.
5. **Constrained solve (default output):** hold `z = plate.height_mm`, roll = pitch = 0, and solve `x, y, yaw` by minimizing marker reprojection error (Gauss-Newton or a small `scipy.optimize` call). Start from the unconstrained result.
6. Emit both. The difference (tilt, z offset) is a diagnostic.

*Class:* perspective projection, planar homography, rotation matrices, SVD (§1, §3, §4). The constrained solve is the one non-class piece; keep it small and tested.

### 6.5 Reference check
Compare against `cv2.solvePnP` (planar IPPE) on the same points. Expect close agreement; large gaps point at a bug.

---

## 7. Repo layout (`uv`, `src/`)

> **As built:** subpackages `core/ capture/ vision/ calibration/ tracking/ evaluation/ viewer/` under `src/cozmo_twin/`; `src/tools/`; generated files in `out/calib/`. See `src/cozmo_twin/README.md`.

```
cozmo-twin/
├── README.md
├── PROJECT_PLAN.md
├── pyproject.toml
├── config/
│   ├── board.toml          # L faces, grid sizes, MEASURED square size
│   ├── robot.toml          # plate markers, plate height, plate_to_body
│   └── tracking.toml       # hue tolerances, blob area, snap radius, RMS limits
├── calib/                  # GENERATED: camera.json, extrinsics.json
├── data/                   # your images, sessions (gitignored if large)
├── out/                    # GENERATED: poses.jsonl, overlays, plots
├── src/cozmo_twin/
│   ├── __init__.py
│   ├── cli.py              # `twin` entry point
│   ├── config.py           # TOML loading
│   ├── sources.py          # FrameSource: Webcam, ImageFile, Folder (later Stream, VirtualCam)
│   ├── geometry.py         # rotations, projection, DLT, SVD helpers, homography (pure math)
│   ├── imaging.py          # gray, HSV, Harris, blobs (lifted from A1/A4; pure arrays)
│   ├── frames.py           # W/C/V conversions
│   ├── board.py            # 3D control points, corner click + snap
│   ├── calibrate.py        # intrinsics + extrinsics
│   ├── markers.py          # find + label centroids
│   ├── pose.py             # homography pose, constrained solve, frame chain
│   ├── overlay.py          # draw reprojected markers, axes, L corners
│   ├── validate.py         # sanity-check helpers and plots
│   ├── synth.py            # synthetic world / fake pose streams (tests and viewer dev)
│   ├── server.py           # serves viewer + WebSocket + folder results
│   └── viewer/             # static web app
│       ├── index.html
│       ├── main.js
│       ├── vendor/three/   # vendored three.js (works offline)
│       └── models/cozmo.glb
├── tools/
│   └── make_board_pdf.py   # optional: render the printable faces from board.toml
└── tests/
    ├── test_geometry.py
    ├── test_frames.py
    ├── test_synthetic_calibration.py
    └── test_synthetic_pose.py
```

Keep pure math in `geometry.py` / `imaging.py` (arrays in, arrays out) so it's easy to test. **Write the synthetic test first:** project known 3D points through a known `K, R, T` with noise and confirm calibration and pose recover them.

### Dependencies
- Runtime: `numpy`, `opencv-python` (capture, display, file I/O, reference checks; the core steps stay in your own code), `aiohttp` (static files + WebSocket in one process).
- Dev: `pytest`, `ruff`. Add `scipy` only if you use it for the constrained solve.
- `tomllib` is in the stdlib (Python ≥ 3.11).

### Library policy
- Do by hand (so the class material is visible in the report): Harris corners, color thresholding and connected components, projection-matrix calibration and extrinsics, DLT homography, plane-pose decomposition, SVD rotation cleanup.
- Use `cv2` freely for: capture and display, `cv2.undistort`/`undistortPoints`, and as a **reference/fallback** (`calibrateCamera`, `findChessboardCorners` + `cornerSubPix`, `solvePnP`, `solvePnPRefineLM`).
- Where `cv2` is meaningfully better (subpixel corners, PnP refinement), you may use it on the production path. Say so in the report and always show your own method next to it with the error numbers.
- Always keep a `--backend` switch so a demo can run whichever is more robust.

### Windows notes
- Use `pathlib` everywhere. Avoid shell-specific scripts. `uv run twin ...` works in PowerShell.
- `uv add` installs prebuilt wheels for numpy and opencv, so no compiler is needed.
- Keep the viewer's server on `127.0.0.1` so Windows Firewall doesn't prompt.
- Add `src/cozmo_twin/viewer/models/` to `.gitignore` (the Cozmo model is not shipped).

---

## 8. Validation without ground truth

1. **Synthetic tests:** known world in, recovered values out, with noise.
2. **Reprojection overlay:** draw the projected markers and plate axes on the image. They should land on the stickers and the robot. Report mean reprojection error (px).
3. **Grid-cell placement test:** the checkerboard is a ruler. Mark ~6 positions on the floor (cell corners) and a few headings with a protractor sheet. Place Cozmo there, run, and compare to the known world coordinates. This is your quantitative accuracy table: position error in mm, yaw error in degrees.
4. **Translation test:** slide Cozmo 10 cm (about 3 squares) along a grid line. Check distance and straightness.
5. **Rotation test:** rotate in 45° or 90° steps on a printed protractor. Check yaw differences with wraparound.
6. **Floor-plane consistency:** with the unconstrained solve, plot `z` and roll/pitch over a session. Ideal is flat at the plate height and near 0°. The spread is your noise estimate.
7. **Reference solver:** compare with `cv2.solvePnP`.
8. **Camera stability:** reprojected L corners should stay put across a session.
9. **Future:** Cozmo SDK `turn_in_place` or `go_to_pose` gives relative yaw and distance. Needs a separate Python environment (the SDK is old; verify requirements) and writes poses to a file your code can read. Not needed for v1.

---

## 9. Viewer

**Stack:** static page with three.js loaded from a vendored local copy (no npm, no bundler). `twin serve` runs aiohttp, serving the viewer, the GLB, and results.

**Modes**
- **Live:** `twin track --live` streams poses to the server over WebSocket. The viewer updates the model, a trail, and optionally a small live camera inset.
- **Folder:** `twin track --input DIR` writes `out/poses.jsonl` plus overlay images. `twin serve --results out/` shows one frame at a time with the source/overlay image beside the 3D scene, prev/next buttons, arrow keys, and a thumbnail strip. Frames with `ok: false` are marked, not hidden.
- **Single image:** same as folder with one frame.
- **Demo layout (`?demo=1`):** one page, no chrome. Camera feed with the overlay on the left, 3D view on the right, a small readout (x, y, yaw, reprojection error). One OBS window capture records the whole thing.

**Scene:** the L (floor with a checker texture and a wall), the Cozmo GLB, an axes helper, a camera frustum, and the last N positions as a trail.

**Model prep (Blender)**
- Source: `codeberg.org/RazuProject/og-cozmo-model`. Used for personal use only and **not committed to the repo**. The README tells users to supply their own GLB at `src/cozmo_twin/viewer/models/cozmo.glb` (path overridable with `twin serve --model PATH`).
- The viewer takes two kinds of model:
  - **Single mesh:** the whole thing moves as one rigid body. This is all phase 1 needs.
  - **Split model:** nodes named `body`, `head`, `lift` (pivots at the joints). The viewer looks the nodes up by name and animates them if present. If a name is missing, it logs a warning and keeps going.
- If no model file exists, fall back to a simple box with a front-facing arrow, so the viewer and the pose math still work without it.
- Measure the real Cozmo and rescale the model to match (mm). Set the model origin to a point that matches `plate_to_body`.
- Export **GLB**. Keep `body`, `head`, `lift` (and optionally `treads`) as separate named nodes with pivots at their joints, so phase 2 can rotate them.
- Optionally add the plate and sticker positions to the model so the viewer shows the same markers you tracked.

**Phase 2 (arms and head):** each is a hinge with one angle. Put a sticker (or two) on the lift and the head, compute their pose relative to the plate/body, and extract the single joint angle about the known axis. Send `head_deg` and `lift_deg` in the JSON. The viewer sets the node rotations. Cozmo's SDK can later cross-check both angles.

### Pose JSON (the viewer contract)
One line per frame in `poses.jsonl`, same object over WebSocket:

```json
{"frame": "0007", "t": 1733600000.12, "ok": true,
 "pos_mm": [182.4, 140.9, 55.0], "yaw_deg": 47.3,
 "quat_wxyz": [0.91, 0.0, 0.0, 0.41],
 "diag": {"reproj_px": 0.8, "n_markers": 4, "tilt_deg": 2.1, "z_offset_mm": -1.3},
 "reason": null}
```

A failed frame is `ok: false` with a reason, never a garbage pose. Phase 2 adds `head_deg` and `lift_deg`.

---

## 10. CLI

```
twin calibrate intrinsics --input data/calib/           # folder of L images
twin calibrate extrinsics --input data/session/empty_L.jpg

twin track --input data/session/frames/                 # folder
twin track --input data/session/frames/0007.jpg         # single image
twin track --live --source 0                            # camera index or stream URL

twin serve [--results out/] [--port 8000]               # viewer
twin synth                                              # fake pose stream (viewer dev, no camera)
twin validate --poses out/poses.jsonl [--plot]          # grid-cell/consistency checks
```

Common flags: `--config DIR`, `--out DIR`, `--show` (overlay window), `--save-overlay`, `--debug` (dump masks and centroids). Exactly one of `--input` / `--live`. Live keys: `q` quit, `space` pause, `r` redo extrinsics.

CLI flags override config. Per-machine values (camera index, stream URL) go in a `.env`.

---

## 11. Build order

Vertical slice first: settle the riskiest integration (frames and viewer) before the CV is done.

| # | Milestone | Done when | Status |
| --- | --- | --- | --- |
| 0 | `uv` project, config loader, geometry + frames helpers, synthetic tests | Synthetic calibration and plate pose recover known values | Done |
| 1 | Viewer with **synthetic** poses (`twin synth`) | GLB Cozmo drives around the L in the browser, and a 90° yaw looks right | Done |
| 2 | Print and build the L, mark the robot, capture calibration images and an empty-L shot | Sharp, focus locked, corners on both faces | L, captures done. Robot dots measured. |
| 3 | Corner labeling + calibration | Reprojection RMS reported, `K` consistent across images | Done (0.84 px own, 0.54 px cv2) |
| 4 | Marker detection | Labeled centroids on every test frame, overlay looks right | Done (cv2 based) |
| 5 | Pose (full + constrained) + overlay | Axes drawn on the robot, `(x, y, yaw)` per frame in W | Constrained done; full 6-DOF open; accuracy unquantified until validation |
| 6 | Folder mode end to end | Folder -> `poses.jsonl` -> paged viewer | Done |
| 7 | Validation (§8) | Error table and plots | Not started |
| 8 | `--live` + WebSocket | Model follows the real robot | Built, works on replayed captures; not yet tried on the webcam |
| 8b | Demo and report material | A recorded take with the demo layout, validation table, own-vs-`cv2` comparison, and figures for the report | Not started |
| 9 | Phase 2: head and lift | Joint angles tracked, nodes animate | Not started |
| 10 | Stretch (pick one) | SDK validation, virtual camera, clicked-landmark pose, second camera | Not started |

Rule of thumb: don't start a milestone until the previous one has a passing check you can show.

---

## 12. Risks

- **Corner labeling flips or fails:** keep the manual-click fallback. The odd/even grid breaks 180° symmetry.
- **Hand-made board inaccuracy:** measure the real squares (span over the whole row), brace the 90° joint, keep the board flat, record measured values. Expect a calibration error floor of roughly a few tenths of a millimeter per square. Don't chase accuracy below that.
- **Warped cardboard:** a bowed floor or leaning wall breaks the assumed plane equations. Check with a straightedge, and if calibration RMS is stubbornly high, suspect the board before the code.
- **Webcam distortion and autofocus:** keep the L near the image center, lock focus, same resolution always.
- **Marker color confusion** (yellow vs red under warm light): hues well apart, diffuse white light, tune on real images. Don't use glossy stickers.
- **Small flat plate, noisy tilt:** the constrained on-floor solve is the default; mast marker only if you later need real tilt.
- **Pose flip with weak perspective:** reject solutions with `t_z < 0` or high reprojection error, and compare against the previous frame in live mode.
- **Plate height wrong:** constrained solve bias in position. Measure it, and check against the unconstrained `z`.
- **Blender model doesn't match the real robot:** only use it for display and scale. Tracking never depends on it.
- **Viewer rabbit hole:** time-box it. Plain three.js, no framework.

---

## 13. Where the class goes in the report

| Course topic | Where it shows up |
| --- | --- |
| Pinhole and perspective projection | Camera model, reprojection overlay |
| Digitization, color, thresholding, connected components (A1) | Marker detection |
| Harris corners (A4) | L corner detection |
| Coordinate frames, rotation matrices | Frame chain W/C/P, viewer conversion |
| Camera calibration: direct and projection-matrix methods, SVD (A3) | `calibrate.py` |
| Planar homography, DLT, SVD cleanup | Plate pose |
| Stereo and triangulation | Stretch only (second camera) |
| Visual motion | Not used. Optionally frame-to-frame smoothing later |
