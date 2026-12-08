"""intrinsics from several views of the L, then the camera pose from the empty shot"""

import json
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

from cozmo_twin.calibration.board import floor_points, wall_points
from cozmo_twin.calibration.capture import find_faces
from cozmo_twin.capture.sources import list_images
from cozmo_twin.config import Board, load_board
from cozmo_twin.core import geometry as g


def order_corners(corners: np.ndarray, cols: int, rows: int) -> np.ndarray:
    """left to right, bottom row first, matching board.py. assumes an upright camera."""
    grid = corners.reshape(rows, cols, 2)
    if grid[:, -1, 0].mean() < grid[:, 0, 0].mean():
        grid = grid[:, ::-1]
    if grid[-1, :, 1].mean() > grid[0, :, 1].mean():
        grid = grid[::-1]
    return grid.reshape(-1, 2).astype(float)


def detect(path: Path, board: Board):
    """(world, pixels, image size) for one image, or None if a face is missing."""
    gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    faces = find_faces(gray, board)
    if len(faces) != 2:
        return None
    wall, floor = faces
    pixels = np.vstack(
        [
            order_corners(floor, *board.floor.inner_corners),
            order_corners(wall, *board.wall.inner_corners),
        ]
    )
    world = np.vstack([floor_points(board), wall_points(board)])
    return world, pixels, gray.shape[::-1]


def own_view(world, pixels):
    K, R, T = g.decompose(g.projection_matrix(world, pixels))
    return K, g.rms(g.project(world, K, R, T), pixels)


def undistort(pixels: np.ndarray, K: np.ndarray, dist: np.ndarray) -> np.ndarray:
    return cv2.undistortPoints(pixels.reshape(-1, 1, 2), K, dist, P=K).reshape(-1, 2)


def _median_K(Ks: list[np.ndarray]) -> np.ndarray:
    return np.median(np.array(Ks), axis=0)


def intrinsics(input_dir: Path, out: Path, config_dir: str | None = None) -> None:
    board = load_board(config_dir)
    names, views = [], []
    for path in list_images(input_dir):
        view = detect(path, board)
        if view is None:
            print(f"skipped {path.name}: both faces not found")
            continue
        names.append(path.name)
        views.append(view)
    if len(views) < 3:
        raise SystemExit("need at least 3 usable views")
    size = views[0][2]

    raw = [own_view(w, p) for w, p, _ in views]
    guess = _median_K([K for K, _ in raw])
    guess[0, 2], guess[1, 2] = size[0] / 2, size[1] / 2
    flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST
    cv_rms, cv_K, dist, _, _ = cv2.calibrateCamera(
        [w.astype(np.float32) for w, _, _ in views],
        [p.astype(np.float32) for _, p, _ in views],
        size,
        guess,
        None,
        flags=flags,
    )
    fixed = [own_view(w, undistort(p, cv_K, dist)) for w, p, _ in views]
    K = _median_K([k for k, _ in fixed])

    print("\nown method per view      raw RMS | undistorted RMS      fx      fy      ox      oy")
    for name, (_, before), (k, after) in zip(names, raw, fixed, strict=True):
        print(
            f"  {name:20s}  {before:7.2f} | {after:7.2f}          "
            f"{k[0, 0]:8.1f}{k[1, 1]:8.1f}{k[0, 2]:8.1f}{k[1, 2]:8.1f}"
        )
    for label, k in (("own (median)", K), ("cv2", cv_K)):
        print(f"{label:13s} fx {k[0, 0]:.1f}  fy {k[1, 1]:.1f}  ox {k[0, 2]:.1f}  oy {k[1, 2]:.1f}")
    print(f"cv2 RMS {cv_rms:.2f} px, distortion k1 {dist[0, 0]:.3f} k2 {dist[0, 1]:.3f}")

    out.mkdir(parents=True, exist_ok=True)
    data = {
        "image_size": list(size),
        "K": K.tolist(),
        "undistort": {"K": cv_K.tolist(), "dist": dist.ravel().tolist()},
        "rms_px": {
            "own_raw_median": float(np.median([e for _, e in raw])),
            "own_undistorted_median": float(np.median([e for _, e in fixed])),
            "cv2": float(cv_rms),
        },
        "views": names,
    }
    (out / "camera.json").write_text(json.dumps(data, indent=2), encoding="utf-8")
    print(f"wrote {out / 'camera.json'}")


def measure_wall(input_dir: Path, out: Path, config_dir: str | None = None) -> None:
    """where the wall really is, treating each face as a flat board of its own (cv2)."""
    board = load_board(config_dir)
    views = [v for v in (detect(p, board) for p in list_images(input_dir)) if v]
    if len(views) < 3:
        raise SystemExit("need at least 3 usable views")
    n = len(floor_points(board))
    flat = [floor_points(board), wall_points(replace(board, wall_yaw_deg=0, wall_lean_deg=0))]
    wall_local = flat[1][:, [0, 2, 1]].copy()  # the wall as a flat board: (x, height, 0)
    wall_local[:, 0] -= board.wall_x_offset_mm
    wall_local[:, 1] -= board.wall_bottom_z_mm
    wall_local[:, 2] = 0
    objects, images = [], []
    for _, pixels, _ in views:
        objects += [flat[0].astype(np.float32), wall_local.astype(np.float32)]
        images += [pixels[:n].astype(np.float32), pixels[n:].astype(np.float32)]
    error, _, _, rvecs, tvecs = cv2.calibrateCamera(
        objects, images, views[0][2], None, None, flags=cv2.CALIB_FIX_K3
    )

    in_floor = []  # wall corners expressed in the floor (world) frame, per view
    for k in range(len(views)):
        R_floor, R_wall = (cv2.Rodrigues(rvecs[2 * k + i])[0] for i in (0, 1))
        camera = wall_local @ R_wall.T + tvecs[2 * k + 1].ravel()
        in_floor.append((camera - tvecs[2 * k].ravel()) @ R_floor)
    points = np.mean(in_floor, axis=0)
    spread = float(np.std(in_floor, axis=0).max())

    A = np.c_[np.ones(len(points)), wall_local[:, :2]]
    origin, along, up = np.linalg.lstsq(A, points, rcond=None)[0]
    print(f"flat-face RMS {error:.2f} px over {len(views)} views, wall spread {spread:.1f} mm")
    print("put these under [wall] in board.toml:\n")
    print(f"plane_y_mm = {origin[1]:.1f}")
    print(f"bottom_z_mm = {origin[2]:.1f}")
    print(f"x_offset_mm = {origin[0]:.1f}")
    print(f"yaw_deg = {np.degrees(np.arctan2(along[1], along[0])):.1f}")
    print(f"lean_deg = {np.degrees(np.arctan2(up[1], up[2])):.1f}")


def extrinsics(image: Path, out: Path, config_dir: str | None = None) -> None:
    board = load_board(config_dir)
    camera_path = out / "camera.json"
    if not camera_path.is_file():
        raise SystemExit(f"{camera_path} not found: run `twin calibrate intrinsics` first")
    camera = json.loads(camera_path.read_text(encoding="utf-8"))
    view = detect(image, board)
    if view is None:
        raise SystemExit(f"both faces not found in {image}")
    world, pixels, size = view
    if list(size) != camera["image_size"]:
        raise SystemExit("image resolution differs from the calibration images")
    K = np.array(camera["K"])
    lens_K = np.array(camera["undistort"]["K"])
    dist = np.array(camera["undistort"]["dist"])
    straight = undistort(pixels, lens_K, dist)

    R, T = g.extrinsics(world, straight, K)
    own = g.rms(g.project(world, K, R, T), straight)
    _, rvec, tvec = cv2.solvePnP(world, pixels, lens_K, dist)
    projected = cv2.projectPoints(world, rvec, tvec, lens_K, dist)[0].reshape(-1, 2)
    reference = g.rms(projected, pixels)
    position = -R.T @ T
    print(f"own RMS {own:.2f} px | cv2.solvePnP RMS {reference:.2f} px")
    print("camera position in world (mm): " + ", ".join(f"{v:.0f}" for v in position))

    data = {"R": R.tolist(), "T": T.tolist(), "rms_px": {"own": own, "cv2": reference}}
    (out / "extrinsics.json").write_text(json.dumps(data, indent=2), encoding="utf-8")

    # overlay: detected corners (green) and reprojected (red), in undistorted pixels
    overlay = cv2.undistort(cv2.imread(str(image)), lens_K, dist)
    for seen, model in zip(straight, g.project(world, K, R, T), strict=True):
        cv2.circle(overlay, (round(seen[0]), round(seen[1])), 5, (0, 255, 0), 1)
        cv2.drawMarker(overlay, (round(model[0]), round(model[1])), (0, 0, 255), 0, 8, 1)
    axes = g.project(np.array([[0, 0, 0], [50, 0, 0], [0, 50, 0], [0, 0, 50]]), K, R, T)
    origin = tuple(int(v) for v in axes[0])
    for tip, color in zip(axes[1:], [(0, 0, 255), (0, 255, 0), (255, 0, 0)], strict=True):
        cv2.line(overlay, origin, tuple(int(v) for v in tip), color, 2)
    cv2.imwrite(str(out / "extrinsics_overlay.png"), overlay)
    print(f"wrote {out / 'extrinsics.json'} and extrinsics_overlay.png")
