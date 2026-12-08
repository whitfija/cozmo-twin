"""run the pose pipeline on saved images or a live stream"""

import json
import tomllib
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from cozmo_twin.calibration.calibrate import undistort
from cozmo_twin.capture.sources import list_images
from cozmo_twin.config import DEFAULT_CONFIG_DIR, load_board, load_robot, load_tracking
from cozmo_twin.core import geometry as g
from cozmo_twin.tracking.pnp import pnp_check
from cozmo_twin.tracking.pose import Camera, Pose, follow, place, solve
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


@dataclass
class Result:
    record: dict  # one poses.jsonl line
    overlay: np.ndarray  # the undistorted frame with the pose drawn on it
    pose: Pose | None  # set only when the record is ok
    mode: str  # "full" (all matches tried) or "follow" (started from the previous pose)
    pnp: dict | None = None  # free 6-DOF solve of the matched dots (4+ dots), else None


class Tracker:
    """everything loaded once: calibration, robot, colors. `process` turns one frame into a pose."""

    def __init__(
        self, calib: Path, config_dir: str | None = None, solve_budget_s: float | None = None
    ):
        self.solve_budget_s = solve_budget_s  # cap on the full search (live); None = no cap
        self.board, self.robot = load_board(config_dir), load_robot(config_dir)
        limits = load_tracking(config_dir)["limits"]
        self.max_rms = limits["max_reproj_px"]
        self.min_dots = int(limits.get("min_dots", 2))  # fewer matched dots = no pose
        with (Path(config_dir or DEFAULT_CONFIG_DIR) / "colors.toml").open("rb") as f:
            colors = tomllib.load(f)
        self.limits = colors.pop("blob")
        self.colors = colors
        self.camera, self.lens, self.size = load_camera(calib)
        self.area = working_area(self.camera, self.board)

    def find_blobs(self, frame: np.ndarray) -> dict[str, np.ndarray]:
        """undistorted centroids per color, inside the working area, biggest first."""
        hsv = to_hsv(frame)
        blobs = {}
        for name, color in self.colors.items():
            found = find_blobs(color_mask(hsv, color), name, self.limits)
            if not found:
                continue
            centers = undistort(np.array([[b.x, b.y] for b in found]), *self.lens)
            inside = [
                (b.area, c)
                for b, c in zip(found, centers, strict=True)
                if cv2.pointPolygonTest(self.area, (float(c[0]), float(c[1])), False) >= 0
            ]
            inside.sort(key=lambda item: -item[0])
            if inside:
                blobs[name] = np.array([c for _, c in inside[:MAX_PER_COLOR]])
        return blobs

    def process(
        self, frame: np.ndarray, name: str, t: float, prior: Pose | None = None
    ) -> Result:
        """pose for one frame. with a prior (the previous good pose) the quick `follow` is tried
        first; without one, or if it fails, every blob-to-dot match is tried."""
        if frame.shape[1::-1] != self.size:
            raise ValueError("resolution differs from the calibration")
        view = cv2.undistort(frame, *self.lens)
        blobs = self.find_blobs(frame)
        count = sum(len(v) for v in blobs.values())

        pose, mode = None, "full"
        if prior is not None:
            pose = follow(blobs, self.robot, self.camera, self.max_rms, prior, min_dots=self.min_dots)
            if pose is not None:
                mode = "follow"
        if pose is None:
            pose = solve(
                blobs, self.robot, self.camera, self.max_rms, self.solve_budget_s, self.min_dots
            )

        record = {"frame": name, "t": t, "ok": pose is not None and not pose.ambiguous}
        free = pnp_check(self.robot, self.camera, blobs, pose) if record["ok"] else None
        for points in blobs.values():
            for x, y in points:
                cv2.drawMarker(view, (round(x), round(y)), (0, 0, 0), cv2.MARKER_CROSS, 12, 2)
        if record["ok"]:
            half = pose.yaw / 2
            record |= {
                "pos_mm": [round(pose.x, 1), round(pose.y, 1), self.robot.plate_height_mm],
                "yaw_deg": round(float(np.degrees(pose.yaw)), 1),
                "quat_wxyz": [round(float(np.cos(half)), 4), 0, 0, round(float(np.sin(half)), 4)],
                "diag": {"reproj_px": round(pose.rms_px, 2), "n_markers": len(pose.matches)},
                "reason": None,
            }
            if free:
                record["diag"] |= {
                    "tilt_deg": round(free["tilt_deg"], 2),
                    "z_offset_mm": round(free["dz_mm"], 2),
                }
            self._draw_pose(view, pose)
            text = (
                f"x {pose.x:.0f}  y {pose.y:.0f}  yaw {np.degrees(pose.yaw):.0f}  "
                f"err {pose.rms_px:.1f}px  dots {len(pose.matches)}"
            )
        else:
            if pose:
                text = f"heading ambiguous from {count} dots"
            elif count < self.min_dots:
                text = f"{count} dots seen, need {self.min_dots}+"
            else:
                text = f"no consistent pose from {count} dots"
            record |= {"diag": {"n_markers": count}, "reason": text}
        cv2.rectangle(view, (0, 0), (620, 40), (0, 0, 0), -1)
        cv2.putText(view, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1)
        return Result(record, view, pose if record["ok"] else None, mode, free)

    def _draw_pose(self, view: np.ndarray, pose: Pose) -> None:
        cam, robot = self.camera, self.robot
        local = np.array([m.pos for m in robot.markers])
        world = place(local, pose.x, pose.y, pose.yaw, robot.plate_height_mm)
        for marker, (x, y) in zip(robot.markers, g.project(world, cam.K, cam.R, cam.T), strict=True):
            color = (0, 0, 255) if marker.name in pose.matches else (160, 160, 160)
            cv2.circle(view, (round(x), round(y)), 6, color, 2)
        axis = place(np.array([[0, 0, 0], [60, 0, 0.0]]), pose.x, pose.y, pose.yaw)
        a, b = g.project(axis, cam.K, cam.R, cam.T)
        cv2.arrowedLine(view, a.astype(int).tolist(), b.astype(int).tolist(), (0, 0, 255), 2)


def run(input_path: Path, out: Path, calib: Path, config_dir: str | None = None) -> None:
    tracker = Tracker(calib, config_dir)
    overlays = out / "overlays"
    overlays.mkdir(parents=True, exist_ok=True)

    records = []
    for path in list_images(input_path):
        frame = cv2.imread(str(path))
        try:
            result = tracker.process(frame, path.stem, path.stat().st_mtime)
        except ValueError as e:
            raise SystemExit(f"{path.name}: {e}") from e
        cv2.imwrite(str(overlays / f"{path.stem}.png"), result.overlay)
        records.append(result.record)
        print(f"{path.name}: {result.record['reason'] or _summary(result.record)}")

    with (out / "poses.jsonl").open("w", encoding="utf-8") as f:
        f.writelines(json.dumps(r) + "\n" for r in records)
    print(f"wrote {out / 'poses.jsonl'} and {overlays}")


def _summary(record: dict) -> str:
    x, y, _ = record["pos_mm"]
    d = record["diag"]
    return f"x {x:.0f}  y {y:.0f}  yaw {record['yaw_deg']:.0f}  err {d['reproj_px']:.1f}px  dots {d['n_markers']}"
