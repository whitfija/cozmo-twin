"""run the pose pipeline on saved images"""

import json
import tomllib
from pathlib import Path

import cv2
import numpy as np

from cozmo_twin.calibration.calibrate import undistort
from cozmo_twin.capture.sources import list_images
from cozmo_twin.config import DEFAULT_CONFIG_DIR, load_board, load_robot, load_tracking
from cozmo_twin.core import geometry as g
from cozmo_twin.tracking.pose import Camera, place, solve
from cozmo_twin.vision.markers import color_mask, find_blobs, to_hsv

MAX_PER_COLOR = 3
MAX_HEIGHT_MM = 100.0


def load_camera(calib: Path):
    try:
        intr = json.loads((calib / "camera.json").read_text(encoding="utf-8"))
        extr = json.loads((calib / "extrinsics.json").read_text(encoding="utf-8"))
    except FileNotFoundError as e:
        raise SystemExit(f"{e.filename} not found: run `twin calibrate` first") from e
    camera = Camera(np.array(intr["K"]), np.array(extr["R"]), np.array(extr["T"]))
    lens = (np.array(intr["undistort"]["K"]), np.array(intr["undistort"]["dist"]))
    return camera, lens, tuple(intr["image_size"])


def working_area(camera: Camera, board) -> np.ndarray:
    """image outline of the space above the floor sheet; dots outside it are background."""
    w, d = board.floor.sheet_width_mm, board.floor.sheet_height_mm
    box = np.array([[x, y, z] for x in (-10, w + 10) for y in (-10, d) for z in (0, MAX_HEIGHT_MM)])
    return cv2.convexHull(g.project(box, camera.K, camera.R, camera.T).astype(np.float32))


def run(input_path: Path, out: Path, calib: Path, config_dir: str | None = None) -> None:
    board, robot = load_board(config_dir), load_robot(config_dir)
    max_rms = load_tracking(config_dir)["limits"]["max_reproj_px"]
    with (Path(config_dir or DEFAULT_CONFIG_DIR) / "colors.toml").open("rb") as f:
        colors = tomllib.load(f)
    limits = colors.pop("blob")
    camera, lens, size = load_camera(calib)
    area = working_area(camera, board)
    overlays = out / "overlays"
    overlays.mkdir(parents=True, exist_ok=True)

    records = []
    for path in list_images(input_path):
        frame = cv2.imread(str(path))
        if frame.shape[1::-1] != size:
            raise SystemExit(f"{path.name}: resolution differs from the calibration")
        view = cv2.undistort(frame, *lens)
        hsv = to_hsv(frame)
        blobs = {}
        for name, color in colors.items():
            found = find_blobs(color_mask(hsv, color), name, limits)
            if not found:
                continue
            centers = undistort(np.array([[b.x, b.y] for b in found]), *lens)
            inside = [
                (b.area, c)
                for b, c in zip(found, centers, strict=True)
                if cv2.pointPolygonTest(area, (float(c[0]), float(c[1])), False) >= 0
            ]
            inside.sort(key=lambda item: -item[0])
            if inside:
                blobs[name] = np.array([c for _, c in inside[:MAX_PER_COLOR]])

        count = sum(len(v) for v in blobs.values())
        pose = solve(blobs, robot, camera, max_rms)
        record = {
            "frame": path.stem,
            "t": path.stat().st_mtime,
            "ok": pose is not None and not pose.ambiguous,
        }
        for points in blobs.values():
            for x, y in points:
                cv2.drawMarker(view, (round(x), round(y)), (0, 0, 0), cv2.MARKER_CROSS, 12, 2)
        if pose and not pose.ambiguous:
            half = pose.yaw / 2
            record |= {
                "pos_mm": [round(pose.x, 1), round(pose.y, 1), robot.plate_height_mm],
                "yaw_deg": round(float(np.degrees(pose.yaw)), 1),
                "quat_wxyz": [round(float(np.cos(half)), 4), 0, 0, round(float(np.sin(half)), 4)],
                "diag": {"reproj_px": round(pose.rms_px, 2), "n_markers": len(pose.matches)},
                "reason": None,
            }
            local = np.array([m.pos for m in robot.markers])
            world = place(local, pose.x, pose.y, pose.yaw, robot.plate_height_mm)
            for marker, (x, y) in zip(
                robot.markers, g.project(world, camera.K, camera.R, camera.T), strict=True
            ):
                used = marker.name in pose.matches
                color = (0, 0, 255) if used else (160, 160, 160)
                cv2.circle(view, (round(x), round(y)), 6, color, 2)
            axis = place(np.array([[0, 0, 0], [60, 0, 0.0]]), pose.x, pose.y, pose.yaw)
            a, b = g.project(axis, camera.K, camera.R, camera.T)
            cv2.arrowedLine(view, a.astype(int).tolist(), b.astype(int).tolist(), (0, 0, 255), 2)
            text = (
                f"x {pose.x:.0f}  y {pose.y:.0f}  yaw {np.degrees(pose.yaw):.0f}  "
                f"err {pose.rms_px:.1f}px  dots {len(pose.matches)}"
            )
        else:
            reason = (
                f"heading ambiguous from {count} dots"
                if pose
                else f"no consistent pose from {count} dots"
            )
            record |= {"diag": {"n_markers": count}, "reason": reason}
            text = reason
        cv2.rectangle(view, (0, 0), (620, 40), (0, 0, 0), -1)
        cv2.putText(view, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1)
        cv2.imwrite(str(overlays / f"{path.stem}.png"), view)
        records.append(record)
        print(f"{path.name}: {text}")

    with (out / "poses.jsonl").open("w", encoding="utf-8") as f:
        f.writelines(json.dumps(r) + "\n" for r in records)
    print(f"wrote {out / 'poses.jsonl'} and {overlays}")
