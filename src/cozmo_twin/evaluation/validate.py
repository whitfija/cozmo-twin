"""accuracy against known placements: truth csv + one shot per row -> error tables and plots.

truth csv columns: name, group, x_mm, y_mm, yaw_deg (world frame, yaw 0 = robot front along +X,
90 = front toward the wall). every row is compared with its own truth (absolute error). rows of a
group are also compared step by step (relative error, which cancels a placement offset shared by
the group), groups whose truths are all the same give the repeatability spread, and groups along a
straight line give the straightness.
"""

import csv
import json
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path

import cv2
import numpy as np

from cozmo_twin.calibration.board import floor_points
from cozmo_twin.config import Board, Robot, load_board
from cozmo_twin.core import geometry as g
from cozmo_twin.tracking.pose import Camera, Pose

FIELDS = ["name", "group", "x_mm", "y_mm", "yaw_deg"]
IMAGE_SUFFIXES = (".png", ".jpg", ".jpeg", ".bmp")
STEP_GROUPS = ("slide", "rotation")  # groups compared shot to shot
CYAN = (255, 255, 0)  # BGR


@dataclass(frozen=True)
class Truth:
    name: str
    group: str
    x: float
    y: float
    yaw_deg: float


def wrap_deg(a: float) -> float:
    return float((a + 180.0) % 360.0 - 180.0)


# ---- the plan: which placements to shoot


def floor_corner(board: Board, i: int, j: int) -> tuple[float, float]:
    """world (x, y) of floor inner corner (i, j): column i from the left, row j from the front,
    both counted from 1."""
    cols, rows = board.floor.inner_corners
    if not (1 <= i <= cols and 1 <= j <= rows):
        raise ValueError(f"corner ({i}, {j}) is outside the {cols} x {rows} inner corners")
    x, y, _ = floor_points(board)[(j - 1) * cols + (i - 1)]
    return round(float(x), 3), round(float(y), 3)


def corner_label(board: Board, x: float, y: float, tol_mm: float = 1.0) -> str:
    """'corner (col 4, row 2)' if (x, y) sits on a floor inner corner, else the coordinates."""
    cols = board.floor.inner_corners[0]
    d = np.hypot(*(floor_points(board)[:, :2] - [x, y]).T)
    k = int(np.argmin(d))
    if d[k] <= tol_mm:
        return f"corner (col {k % cols + 1}, row {k // cols + 1})"
    return f"({x:.1f}, {y:.1f}) mm"


def default_plan(board: Board) -> list[Truth]:
    """placements on floor corners that keep a ~102 x 57 mm robot on the 190 x 127 mm sheet.

    grid: 6 corners at 0 and at 90 degrees. rotation: one corner, 45 degree steps. slide: 3 squares
    along a grid line. repeat: the same placement 5 times (lift the robot and put it back).
    """
    rows: list[Truth] = []
    for yaw in (0, 90):
        for j in (2, 3):
            for i in (3, 4, 5):
                x, y = floor_corner(board, i, j)
                rows.append(Truth(f"grid_{yaw:03d}_c{i}r{j}", "grid", x, y, yaw))
    x, y = floor_corner(board, 4, 2)
    for yaw in (0, 45, 90, 135, 180, -135, -90, -45):
        rows.append(Truth(f"rot_{yaw + 180:03d}", "rotation", x, y, yaw))
    for step, i in enumerate((3, 4, 5, 6)):
        x, y = floor_corner(board, i, 2)
        rows.append(Truth(f"slide_{step}", "slide", x, y, 0))
    x, y = floor_corner(board, 4, 3)
    for k in range(5):
        rows.append(Truth(f"repeat_{k}", "repeat", x, y, 0))
    return rows


def write_truth(path: Path, rows: list[Truth]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(FIELDS)
        w.writerows([t.name, t.group, f"{t.x:g}", f"{t.y:g}", f"{t.yaw_deg:g}"] for t in rows)


def read_truth(path: Path) -> list[Truth]:
    if not path.is_file():
        raise SystemExit(f"{path} not found: run `twin validate plan` first")
    with path.open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        missing = [c for c in FIELDS if c not in (reader.fieldnames or [])]
        if missing:
            raise SystemExit(f"{path}: missing columns {', '.join(missing)}")
        try:
            rows = [
                Truth(r["name"].strip(), r["group"].strip(), float(r["x_mm"]), float(r["y_mm"]),
                      float(r["yaw_deg"]))
                for r in reader
                if any(r.values())
            ]
        except (TypeError, ValueError) as e:
            raise SystemExit(f"{path}: bad row ({e})") from e
    names = [t.name for t in rows]
    if not rows:
        raise SystemExit(f"{path} has no rows")
    if len(set(names)) != len(names):
        raise SystemExit(f"{path}: names must be unique")
    if any(not t.name.replace("_", "").replace("-", "").replace(".", "").isalnum() for t in rows):
        raise SystemExit(f"{path}: names may only use letters, digits and _ - .")
    return rows


def plan(truth_path: Path, force: bool = False, config_dir: str | None = None) -> None:
    if truth_path.exists() and not force:
        print(f"{truth_path} exists; edit it, or pass --force to overwrite")
        return
    rows = default_plan(load_board(config_dir))
    write_truth(truth_path, rows)
    groups: dict[str, int] = {}
    for t in rows:
        groups[t.group] = groups.get(t.group, 0) + 1
    detail = ", ".join(f"{k} {n}" for k, n in groups.items())
    print(f"wrote {truth_path}: {len(rows)} placements ({detail})")
    print("print the placement card: uv run python src/tools/build_platform_pdf.py --card")
    print("then shoot them: uv run twin validate capture")


def find_image(images: Path, name: str) -> Path | None:
    for suffix in IMAGE_SUFFIXES:
        path = images / f"{name}{suffix}"
        if path.is_file():
            return path
    return None


# ---- geometry of a placement


def footprint(t: Truth, size_mm: tuple[float, float, float] | None) -> np.ndarray:
    """4 x 2 floor corners of the robot's outline (length x width, centred on x, y)."""
    length, width = (size_mm or (101.6, 57.15, 0.0))[:2]
    box = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * [length / 2, width / 2]
    c, s = np.cos(np.radians(t.yaw_deg)), np.sin(np.radians(t.yaw_deg))
    return box @ np.array([[c, s], [-s, c]]) + [t.x, t.y]


def draw_truth(view: np.ndarray, camera: Camera, t: Truth, size_mm) -> None:
    """true placement on the overlay: footprint outline and heading, in cyan."""
    corners = footprint(t, size_mm)
    pts = np.c_[corners, np.zeros(4)]
    px = np.round(g.project(pts, camera.K, camera.R, camera.T)).astype(np.int32)
    cv2.polylines(view, [px.reshape(-1, 1, 2)], True, CYAN, 1, cv2.LINE_AA)
    yaw = np.radians(t.yaw_deg)
    length = (size_mm or (101.6,))[0]
    tip = [t.x + np.cos(yaw) * length * 0.8, t.y + np.sin(yaw) * length * 0.8, 0.0]
    p0, p1 = np.round(g.project(np.array([[t.x, t.y, 0.0], tip]), camera.K, camera.R, camera.T))
    cv2.arrowedLine(view, tuple(p0.astype(int).tolist()), tuple(p1.astype(int).tolist()), CYAN, 2,
                    cv2.LINE_AA)


# ---- measuring


@dataclass
class Measurement:
    truth: Truth
    status: str  # "ok", "failed" (no usable pose) or "missing" (no image)
    reason: str | None = None
    x: float | None = None
    y: float | None = None
    yaw_deg: float | None = None
    dots: int = 0
    reproj_px: float | None = None
    pnp: dict | None = None  # free 6-DOF solve of the same dots

    @property
    def ok(self) -> bool:
        return self.status == "ok"

    @property
    def dx(self) -> float:
        return self.x - self.truth.x

    @property
    def dy(self) -> float:
        return self.y - self.truth.y

    @property
    def pos_err(self) -> float:
        return float(np.hypot(self.dx, self.dy))

    @property
    def yaw_err(self) -> float:
        return wrap_deg(self.yaw_deg - self.truth.yaw_deg)


def pnp_check(robot: Robot, camera: Camera, blobs: dict, pose: Pose) -> dict | None:
    """free 6-DOF pose of the matched dots with cv2.solvePnP, expressed in the world.

    the floor solve assumes the robot is level at plate.height_mm; this one assumes nothing, so
    its tilt and height offset measure how well that assumption (and the dot measurements) hold.
    needs 4+ matched dots.
    """
    names = [m.name for m in robot.markers if m.name in pose.matches]
    if len(names) < 4:
        return None
    local = np.array([m.pos for m in robot.markers if m.name in names], dtype=np.float64)
    pixels = np.array(
        [blobs[m.color][pose.matches[m.name]] for m in robot.markers if m.name in names],
        dtype=np.float64,
    )
    ok, rvec, tvec = cv2.solvePnP(local, pixels, camera.K, None, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        return None
    rvec, tvec = cv2.solvePnPRefineLM(local, pixels, camera.K, None, rvec, tvec)
    Rp = cv2.Rodrigues(rvec)[0]
    Rw = camera.R.T @ Rp  # robot -> world
    tw = camera.R.T @ (tvec.ravel() - camera.T)
    back = g.project(local, camera.K, Rp, tvec.ravel())
    return {
        "x": float(tw[0]),
        "y": float(tw[1]),
        "yaw_deg": float(np.degrees(np.arctan2(Rw[1, 0], Rw[0, 0]))),
        "tilt_deg": float(np.degrees(np.arccos(np.clip(Rw[2, 2], -1, 1)))),
        "dz_mm": float(tw[2] - robot.plate_height_mm),
        "reproj_px": g.rms(back, pixels),
        "dots": len(names),
    }


def measure_all(rows, images: Path, tracker, overlays: Path | None = None):
    """track every shot. returns (measurements, poses.jsonl records for the viewer)."""
    results, records = [], []
    size = tracker.robot.size_mm
    for t in rows:
        path = find_image(images, t.name)
        if path is None:
            results.append(Measurement(t, "missing", "no image"))
            continue
        frame = cv2.imread(str(path))
        try:
            res = tracker.process(frame, t.name, path.stat().st_mtime)
        except ValueError as e:
            results.append(Measurement(t, "failed", str(e)))
            continue
        record = res.record
        m = Measurement(t, "ok" if record["ok"] else "failed", record["reason"])
        m.dots = record["diag"].get("n_markers", 0)
        if record["ok"]:
            m.x, m.y, m.yaw_deg = record["pos_mm"][0], record["pos_mm"][1], record["yaw_deg"]
            m.reproj_px = record["diag"]["reproj_px"]
            m.pnp = pnp_check(tracker.robot, tracker.camera, tracker.find_blobs(frame), res.pose)
            if m.pnp:
                record["diag"] |= {
                    "tilt_deg": round(m.pnp["tilt_deg"], 2),
                    "z_offset_mm": round(m.pnp["dz_mm"], 2),
                }
            record["err"] = {
                "pos_mm": round(m.pos_err, 2), "dx": round(m.dx, 2), "dy": round(m.dy, 2),
                "yaw_deg": round(m.yaw_err, 2),
            }
        record["truth"] = {
            "group": t.group,
            "pos_mm": [t.x, t.y, tracker.robot.plate_height_mm],
            "yaw_deg": t.yaw_deg,
        }
        records.append(record)
        if overlays is not None:
            draw_truth(res.overlay, tracker.camera, t, size)
            cv2.imwrite(str(overlays / f"{t.name}.png"), res.overlay)
        results.append(m)
    return results, records


# ---- statistics


def _stats(ms: list[Measurement]) -> dict:
    ok = [m for m in ms if m.ok]
    out = {"shots": len(ms), "ok": len(ok)}
    if not ok:
        return out
    pos = np.array([m.pos_err for m in ok])
    yaw = np.array([m.yaw_err for m in ok])
    return out | {
        "pos_mean": pos.mean(), "pos_median": float(np.median(pos)),
        "pos_rms": float(np.sqrt(np.mean(pos**2))), "pos_max": pos.max(),
        "yaw_mean": np.abs(yaw).mean(), "yaw_rms": float(np.sqrt(np.mean(yaw**2))),
        "yaw_max": np.abs(yaw).max(),
        "bias_x": float(np.mean([m.dx for m in ok])), "bias_y": float(np.mean([m.dy for m in ok])),
        "bias_yaw": float(yaw.mean()),
    }


def _steps(ms: list[Measurement]) -> dict | None:
    """compare each shot with the next one in the csv: measured change vs true change."""
    vec, yaw = [], []
    for a, b in pairwise(ms):
        if not (a.ok and b.ok):
            continue
        true = np.array([b.truth.x - a.truth.x, b.truth.y - a.truth.y])
        meas = np.array([b.x - a.x, b.y - a.y])
        vec.append(float(np.linalg.norm(meas - true)))
        yaw.append(abs(wrap_deg(wrap_deg(b.yaw_deg - a.yaw_deg) - wrap_deg(b.truth.yaw_deg - a.truth.yaw_deg))))
    if not vec:
        return None
    return {"n": len(vec), "vec_mean": np.mean(vec), "vec_max": max(vec),
            "yaw_mean": np.mean(yaw), "yaw_max": max(yaw)}


def _straightness(ms: list[Measurement]) -> dict | None:
    """for a group whose truths lie on one line: length and distance off the fitted line."""
    ok = [m for m in ms if m.ok]
    if len(ok) < 3:
        return None
    truth = np.array([[m.truth.x, m.truth.y] for m in ok])
    spread = np.linalg.svd(truth - truth.mean(axis=0), compute_uv=False)
    if spread[1] > 1e-3 or spread[0] < 1.0:
        return None  # truths are not on a line (or are all one point: that is repeatability)
    pts = np.array([[m.x, m.y] for m in ok])
    center = pts.mean(axis=0)
    direction = np.linalg.svd(pts - center)[2][0]
    off = (pts - center) @ np.array([-direction[1], direction[0]])
    ends = np.argmin(truth @ direction), np.argmax(truth @ direction)
    return {
        "n": len(ok),
        "true_length_mm": float(np.linalg.norm(truth[ends[1]] - truth[ends[0]])),
        "measured_length_mm": float(np.linalg.norm(pts[ends[1]] - pts[ends[0]])),
        "max_off_line_mm": float(np.abs(off).max()),
        "rms_off_line_mm": float(np.sqrt(np.mean(off**2))),
    }


def _repeatability(ms: list[Measurement]) -> dict | None:
    """for a group whose truths are all the same: how far the answers scatter."""
    ok = [m for m in ms if m.ok]
    if len(ok) < 3 or len(ms) < 3:
        return None
    t0 = ms[0].truth
    if any(abs(m.truth.x - t0.x) + abs(m.truth.y - t0.y) + abs(wrap_deg(m.truth.yaw_deg - t0.yaw_deg))
           > 1e-6 for m in ms):
        return None
    pts = np.array([[m.x, m.y] for m in ok])
    angles = np.radians([m.yaw_deg for m in ok])
    mean_angle = np.angle(np.mean(np.exp(1j * angles)))
    dev_yaw = np.degrees(np.angle(np.exp(1j * (angles - mean_angle))))
    dev = np.hypot(*(pts - pts.mean(axis=0)).T)
    return {
        "n": len(ok),
        "std_x_mm": float(pts[:, 0].std(ddof=1)), "std_y_mm": float(pts[:, 1].std(ddof=1)),
        "std_yaw_deg": float(dev_yaw.std(ddof=1)),
        "max_dev_mm": float(dev.max()), "max_dev_yaw_deg": float(np.abs(dev_yaw).max()),
        "mean_pos_err_mm": float(np.mean([m.pos_err for m in ok])),
    }


def _pnp_summary(ms: list[Measurement]) -> dict | None:
    have = [m for m in ms if m.ok and m.pnp]
    if not have:
        return None
    tilt = np.array([m.pnp["tilt_deg"] for m in have])
    dz = np.array([m.pnp["dz_mm"] for m in have])
    gap = np.array([np.hypot(m.pnp["x"] - m.x, m.pnp["y"] - m.y) for m in have])
    yaw_gap = np.array([abs(wrap_deg(m.pnp["yaw_deg"] - m.yaw_deg)) for m in have])
    own = np.array([m.pos_err for m in have])
    theirs = np.array([np.hypot(m.pnp["x"] - m.truth.x, m.pnp["y"] - m.truth.y) for m in have])
    return {
        "n": len(have),
        "tilt_mean_deg": tilt.mean(), "tilt_max_deg": tilt.max(),
        "z_offset_signed_mean": dz.mean(), "z_offset_abs_mean": np.abs(dz).mean(),
        "z_offset_std": dz.std(ddof=1) if len(dz) > 1 else 0.0, "z_offset_abs_max": np.abs(dz).max(),
        "pos_gap_mean": gap.mean(), "pos_gap_max": gap.max(),
        "yaw_gap_mean": yaw_gap.mean(), "yaw_gap_max": yaw_gap.max(),
        "floor_pos_err_mean": own.mean(), "pnp_pos_err_mean": theirs.mean(),
    }


def summarize(ms: list[Measurement]) -> dict:
    order = list(dict.fromkeys(m.truth.group for m in ms))
    by_group = {k: [m for m in ms if m.truth.group == k] for k in order}
    out: dict = {
        "shots": len(ms),
        "ok": sum(m.ok for m in ms),
        "failed": [m.truth.name for m in ms if m.status == "failed"],
        "missing": [m.truth.name for m in ms if m.status == "missing"],
        "groups": {k: _stats(v) for k, v in by_group.items()} | {"all": _stats(ms)},
        "steps": {}, "straightness": {}, "repeatability": {},
    }
    for k, v in by_group.items():
        if k in STEP_GROUPS and (s := _steps(v)):
            out["steps"][k] = s
        if (s := _straightness(v)):
            out["straightness"][k] = s
        if (s := _repeatability(v)):
            out["repeatability"][k] = s
    out["pnp"] = _pnp_summary(ms)
    return out


# ---- report


def _f(v, d: int = 1) -> str:
    return "-" if v is None else f"{v:.{d}f}"


def report_md(s: dict, ms: list[Measurement], images: Path) -> str:
    ok_count = s["ok"]
    lines = [
        "# validation",
        "",
        (f"{s['shots']} placements, {ok_count} tracked, {len(s['failed'])} failed, "
         f"{len(s['missing'])} without an image (in `{images}`)."),
        "",
        "## absolute error (tracked pose vs placement)",
        "",
        ("| group | ok / shots | pos mean | pos median | pos RMS | pos max | yaw mean | yaw RMS "
         "| yaw max | bias x | bias y | bias yaw |"),
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for k, st in s["groups"].items():
        n = f"{st['ok']} / {st['shots']}"
        if st["ok"] == 0:
            lines.append(f"| {k} | {n} |" + " - |" * 10)
            continue
        cells = [_f(st[c], 2) for c in ("pos_mean", "pos_median", "pos_rms", "pos_max", "yaw_mean",
                                        "yaw_rms", "yaw_max", "bias_x", "bias_y", "bias_yaw")]
        lines.append(f"| {k} | {n} | " + " | ".join(cells) + " |")
    lines += [
        "",
        ("position in mm, yaw in degrees. mean / median / RMS / max are of the error size; bias is "
         "the signed mean (measured - true). absolute error includes how well the robot was placed."),
    ]

    if s["steps"]:
        lines += ["", "## step to step (relative error)", "",
                  "| group | steps | step vector err mean | max | yaw step err mean | max |",
                  "| --- | --- | --- | --- | --- | --- |"]
        for k, st in s["steps"].items():
            lines.append(f"| {k} | {st['n']} | {_f(st['vec_mean'], 2)} mm | {_f(st['vec_max'], 2)} mm "
                         f"| {_f(st['yaw_mean'], 2)} deg | {_f(st['yaw_max'], 2)} deg |")
        lines += ["", ("each shot against the next one: measured change minus true change. a placement "
                       "offset shared by both shots cancels.")]
    for name, st in s["straightness"].items():
        lines += [
            "",
            (f"**{name}, straightness:** measured {_f(st['measured_length_mm'])} mm for a true "
             f"{_f(st['true_length_mm'])} mm, off the line by at most "
             f"{_f(st['max_off_line_mm'], 2)} mm (RMS {_f(st['rms_off_line_mm'], 2)})."),
        ]
    for name, rp in s["repeatability"].items():
        lines += [
            "",
            (f"**{name}, repeatability ({rp['n']} placements):** std x {_f(rp['std_x_mm'], 2)} mm, "
             f"y {_f(rp['std_y_mm'], 2)} mm, yaw {_f(rp['std_yaw_deg'], 2)} deg; largest "
             f"deviation from the mean {_f(rp['max_dev_mm'], 2)} mm, "
             f"{_f(rp['max_dev_yaw_deg'], 2)} deg. mean error against the truth "
             f"{_f(rp['mean_pos_err_mm'], 2)} mm."),
        ]

    p = s["pnp"]
    lines += ["", "## 6-DOF cross-check (cv2.solvePnP)", ""]
    if p is None:
        lines.append("no shot had 4 or more dots matched, so there is nothing to compare.")
    else:
        lines += [
            (f"{p['n']} shots had 4 or more dots. the floor solve assumes the robot is level at "
             "`plate.height_mm`; the free 6-DOF solve says:"),
            "",
            "| | mean | max |",
            "| --- | --- | --- |",
            f"| tilt | {_f(p['tilt_mean_deg'], 2)} deg | {_f(p['tilt_max_deg'], 2)} deg |",
            (f"| height offset (|dz|) | {_f(p['z_offset_abs_mean'], 2)} mm "
             f"| {_f(p['z_offset_abs_max'], 2)} mm |"),
            f"| position gap to the floor solve | {_f(p['pos_gap_mean'], 2)} mm | {_f(p['pos_gap_max'], 2)} mm |",
            f"| yaw gap to the floor solve | {_f(p['yaw_gap_mean'], 2)} deg | {_f(p['yaw_gap_max'], 2)} deg |",
            "",
            (f"signed mean height offset {_f(p['z_offset_signed_mean'], 2)} mm (a consistent offset "
             "suggests `plate.height_mm` or the dot heights in `robot.toml` are off), spread "
             f"{_f(p['z_offset_std'], 2)} mm. position error against the truth, same shots: floor solve "
             f"{_f(p['floor_pos_err_mean'], 2)} mm, solvePnP {_f(p['pnp_pos_err_mean'], 2)} mm."),
        ]

    lines += ["", "## every shot", "",
              ("| shot | group | true x, y, yaw | measured x, y, yaw | pos err | yaw err | dots | reproj "
               "| tilt | dz |"),
              "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for m in ms:
        t = m.truth
        true = f"{t.x:.1f}, {t.y:.1f}, {t.yaw_deg:g}"
        if m.ok:
            pn = m.pnp
            lines.append(
                f"| {t.name} | {t.group} | {true} | {m.x:.1f}, {m.y:.1f}, {m.yaw_deg:.1f} "
                f"| {m.pos_err:.2f} | {m.yaw_err:+.2f} | {m.dots} | {_f(m.reproj_px, 2)} "
                f"| {_f(pn['tilt_deg'], 1) if pn else '-'} | {_f(pn['dz_mm'], 1) if pn else '-'} |")
        else:
            lines.append(f"| {t.name} | {t.group} | {true} | {m.status}: {m.reason} | - | - "
                         f"| {m.dots} | - | - | - |")
    lines += ["", ("plots: `floor_map.png`, `errors.png`, `pnp.png`. step through the shots with the "
                   "true placement drawn as a ghost: `uv run twin serve --results <this folder>`."), ""]
    return "\n".join(lines)


# ---- plots, drawn with cv2 so nothing beyond the package dependencies is needed

BG, INK, GRID = (255, 255, 255), (40, 40, 40), (220, 220, 220)
GROUP_COLORS = [(200, 110, 30), (60, 150, 60), (30, 90, 220), (150, 60, 160), (40, 160, 200)]


def _text(img, text, org, scale=0.5, color=INK, thick=1):
    cv2.putText(img, text, (int(org[0]), int(org[1])), cv2.FONT_HERSHEY_SIMPLEX, scale, color,
                thick, cv2.LINE_AA)


def _group_color(groups: list[str], group: str):
    return GROUP_COLORS[groups.index(group) % len(GROUP_COLORS)]


def floor_map(ms: list[Measurement], board: Board, size_mm=None, exaggerate: float = 10.0) -> np.ndarray:
    """top view of the floor sheet: each true placement (dot, grey heading tick), the measured
    heading (colour tick) and an arrow from the truth toward the measurement, drawn larger."""
    k, pad, tick = 5.0, 40, 22.0
    w, h = board.floor.sheet_width_mm, board.floor.sheet_height_mm
    img = np.full((int(h * k) + 2 * pad + 30, int(w * k) + 2 * pad, 3), BG, np.uint8)

    def px(x, y):
        return (int(pad + x * k), int(pad + (h - y) * k))  # y up on the picture

    def heading(x, y, deg, color, thick):
        r = np.radians(deg)
        cv2.line(img, px(x, y), px(x + tick * np.cos(r), y + tick * np.sin(r)), color, thick, cv2.LINE_AA)

    cv2.rectangle(img, px(0, h), px(w, 0), INK, 1)
    for x, y, _ in floor_points(board):
        cv2.circle(img, px(x, y), 2, (170, 170, 170), -1, cv2.LINE_AA)
    groups = list(dict.fromkeys(m.truth.group for m in ms))
    for m in ms:
        t = m.truth
        color = _group_color(groups, t.group)
        heading(t.x, t.y, t.yaw_deg, (150, 150, 150), 3)
        if not m.ok:
            cv2.drawMarker(img, px(t.x, t.y), (0, 0, 220), cv2.MARKER_TILTED_CROSS, 14, 2)
            continue
        heading(m.x, m.y, m.yaw_deg, color, 1)
        arrow = (px(t.x, t.y), px(t.x + exaggerate * m.dx, t.y + exaggerate * m.dy))
        if arrow[0] != arrow[1]:
            cv2.arrowedLine(img, *arrow, color, 2, cv2.LINE_AA, tipLength=0.25)
        cv2.circle(img, arrow[0], 3, INK, -1, cv2.LINE_AA)
    _text(img, f"position error arrows x{exaggerate:g}. headings: grey = true, colour = measured. "
               "red x = no pose", (pad, img.shape[0] - 12), 0.45)
    for i, grp in enumerate(groups):
        _text(img, grp, (pad + i * 110, 24), 0.5, _group_color(groups, grp), 2)
    return img


def _bars(img, box, values, colors, title, unit, span: float | None = None, signed: bool = True):
    """bars per value. signed: zero line in the middle; otherwise bars grow up from the bottom."""
    x0, y0, x1, y1 = box
    top = span or max(1e-9, max((abs(v) for v in values if v is not None), default=1.0) * 1.15)
    base = (y0 + y1) // 2 if signed else y1
    room = base - y0
    cv2.rectangle(img, (x0, y0), (x1, y1), GRID, 1)
    cv2.line(img, (x0, base), (x1, base), (170, 170, 170), 1)
    _text(img, title, (x0, y0 - 8), 0.55, INK, 1)
    _text(img, f"{'+' if signed else ''}{top:.2f} {unit}", (x1 + 6, y0 + 10), 0.4)
    if signed:
        _text(img, f"-{top:.2f} {unit}", (x1 + 6, y1), 0.4)
    step = (x1 - x0) / max(len(values), 1)
    for i, (v, c) in enumerate(zip(values, colors, strict=True)):
        left = int(x0 + i * step + step * 0.15)
        right = int(x0 + (i + 1) * step - step * 0.15)
        if v is None:
            cv2.drawMarker(img, ((left + right) // 2, base), (0, 0, 220), cv2.MARKER_TILTED_CROSS, 8, 1)
            continue
        y = int(base - (v / top) * room)
        cv2.rectangle(img, (left, min(y, base)), (right, max(y, base)), c, -1)


def error_plot(ms: list[Measurement]) -> np.ndarray:
    """position error (always positive) and signed yaw error for every shot, in csv order."""
    width = max(900, 14 * len(ms) + 160)
    img = np.full((520, width, 3), BG, np.uint8)
    groups = list(dict.fromkeys(m.truth.group for m in ms))
    colors = [_group_color(groups, m.truth.group) for m in ms]
    pos = [m.pos_err if m.ok else None for m in ms]
    yaw = [m.yaw_err if m.ok else None for m in ms]
    box_w = width - 130
    _bars(img, (50, 60, box_w, 210), pos, colors, "position error", "mm", signed=False)
    _bars(img, (50, 300, box_w, 450), yaw, colors, "yaw error (signed)", "deg")
    step = (box_w - 50) / len(ms)
    for i in range(len(ms)):
        _text(img, str(i + 1), (50 + i * step + step * 0.2, 470), 0.33)
    x = 10
    for grp in groups:
        _text(img, grp, (x + 40, 30), 0.5, _group_color(groups, grp), 2)
        x += 120
    _text(img, "shot number (row order of truth.csv)", (50, 495), 0.45)
    return img


def pnp_plot(ms: list[Measurement]) -> np.ndarray | None:
    """tilt against height offset from the free 6-DOF solve. a level robot at the assumed height
    sits at the origin; the cloud's size is the noise, its offset is a systematic error."""
    have = [(i + 1, m) for i, m in enumerate(ms) if m.ok and m.pnp]
    if not have:
        return None
    tilts = [m.pnp["tilt_deg"] for _, m in have]
    dzs = [m.pnp["dz_mm"] for _, m in have]
    tmax = max(max(tilts) * 1.2, 1.0)
    zmax = max(max(abs(d) for d in dzs) * 1.2, 1.0)
    w, h, pad = 640, 480, 60
    img = np.full((h, w, 3), BG, np.uint8)
    cv2.rectangle(img, (pad, pad), (w - pad, h - pad), GRID, 1)
    mid = h // 2
    cv2.line(img, (pad, mid), (w - pad, mid), (170, 170, 170), 1)
    groups = list(dict.fromkeys(m.truth.group for m in ms))
    for (n, m), t, d in zip(have, tilts, dzs, strict=True):
        x = int(pad + t / tmax * (w - 2 * pad))
        y = int(mid - d / zmax * (mid - pad))
        c = _group_color(groups, m.truth.group)
        cv2.circle(img, (x, y), 5, c, -1, cv2.LINE_AA)
        _text(img, str(n), (x + 6, y - 4), 0.35)
    _text(img, "free 6-DOF solve: tilt vs height offset", (pad, 30), 0.55)
    _text(img, f"tilt 0..{tmax:.1f} deg", (pad, h - 22), 0.45)
    _text(img, f"dz +{zmax:.1f} / -{zmax:.1f} mm", (pad, h - 6), 0.45)
    return img


# ---- the command


def run(
    truth_path: Path,
    images: Path,
    out: Path,
    calib: Path,
    config_dir: str | None = None,
    plots: bool = True,
) -> dict:
    from cozmo_twin.tracking.track import Tracker

    rows = read_truth(truth_path)
    tracker = Tracker(calib, config_dir)
    overlays = out / "overlays"
    overlays.mkdir(parents=True, exist_ok=True)
    ms, records = measure_all(rows, images, tracker, overlays)
    s = summarize(ms)

    (out / "poses.jsonl").write_text("".join(json.dumps(r) + "\n" for r in records), encoding="utf-8")
    (out / "summary.json").write_text(json.dumps(s, indent=2, default=float), encoding="utf-8")
    (out / "report.md").write_text(report_md(s, ms, images), encoding="utf-8")
    with (out / "results.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(FIELDS + ["status", "x_meas", "y_meas", "yaw_meas", "pos_err_mm", "yaw_err_deg",
                             "dots", "reproj_px", "tilt_deg", "dz_mm"])
        for m in ms:
            t = m.truth
            base = [t.name, t.group, t.x, t.y, t.yaw_deg, m.status]
            if m.ok:
                pn = m.pnp or {}
                w.writerow(base + [m.x, m.y, m.yaw_deg, round(m.pos_err, 3), round(m.yaw_err, 3),
                                   m.dots, m.reproj_px, round(pn["tilt_deg"], 3) if pn else "",
                                   round(pn["dz_mm"], 3) if pn else ""])
            else:
                w.writerow(base + [""] * 9)
    if plots:
        cv2.imwrite(str(out / "floor_map.png"), floor_map(ms, tracker.board))
        cv2.imwrite(str(out / "errors.png"), error_plot(ms))
        if (img := pnp_plot(ms)) is not None:
            cv2.imwrite(str(out / "pnp.png"), img)

    a = s["groups"]["all"]
    print(f"{s['shots']} placements: {s['ok']} tracked, {len(s['failed'])} failed, "
          f"{len(s['missing'])} missing")
    if a["ok"]:
        print(f"position error: mean {a['pos_mean']:.2f} mm, RMS {a['pos_rms']:.2f}, max {a['pos_max']:.2f}")
        print(f"yaw error: mean {a['yaw_mean']:.2f} deg, RMS {a['yaw_rms']:.2f}, max {a['yaw_max']:.2f}")
    print(f"wrote {out / 'report.md'} (+ summary.json, results.csv, poses.jsonl, overlays, plots)")
    print(f"look at it: uv run twin serve --results {out}")
    return s
