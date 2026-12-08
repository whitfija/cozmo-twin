import json

import cv2
import numpy as np
import pytest

from cozmo_twin.config import load_board, load_robot
from cozmo_twin.core import geometry as g
from cozmo_twin.evaluation import validate as v
from cozmo_twin.tracking.pose import Camera, place

HSV = {"pink": (160, 210, 230), "green": (65, 200, 200), "yellow": (26, 210, 235)}  # opencv units


def _camera():
    """the same camera as test_synthetic_pose: in front of the board, looking back and down."""
    center = np.array([95.0, -260.0, 210.0])
    forward = np.array([95.0, 60.0, 30.0]) - center
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    R = np.array([right, np.cross(forward, right), forward])
    return Camera(g.intrinsic_matrix(915, 910, 620, 355), R, -R @ center), center


def _render(robot, camera, center, x, y, yaw_deg, size=(1280, 720)):
    """a grey frame with the robot's visible dots drawn as filled discs of their color."""
    img = np.full((size[1], size[0], 3), 110, np.uint8)
    yaw = np.radians(yaw_deg)
    z = robot.plate_height_mm
    for m in robot.markers:
        normal = np.array([0, np.sign(m.pos[1]), 0.0]) if abs(m.pos[1]) > 1 else np.array([0, 0, 1.0])
        world_c = place(np.array([m.pos]), x, y, yaw, z)[0]
        world_n = place(normal[None], 0, 0, yaw)[0]
        if world_n @ (center - world_c) <= 0:
            continue  # facing away
        a = np.cross(world_n, [1, 0, 0] if abs(world_n[0]) < 0.9 else [0, 1, 0])
        a /= np.linalg.norm(a)
        b = np.cross(world_n, a)
        t = np.linspace(0, 2 * np.pi, 48, endpoint=False)
        ring = world_c + 8.0 * (np.outer(np.cos(t), a) + np.outer(np.sin(t), b))
        px = g.project(ring, camera.K, camera.R, camera.T)
        color = cv2.cvtColor(np.uint8([[HSV[m.color]]]), cv2.COLOR_HSV2BGR)[0, 0].tolist()
        cv2.fillPoly(img, [np.round(px).astype(np.int32)], color, cv2.LINE_AA)
    return img


@pytest.fixture
def synthetic_set(tmp_path):
    """calibration files, a truth csv and rendered shots. shot "b" has the robot 3 mm off its
    truth, "blank" has no robot at all, and "missing" has no image."""
    robot = load_robot()
    camera, center = _camera()
    calib = tmp_path / "calib"
    calib.mkdir()
    K = camera.K.tolist()
    (calib / "camera.json").write_text(json.dumps(
        {"image_size": [1280, 720], "K": K, "undistort": {"K": K, "dist": [0, 0, 0, 0, 0]}}))
    (calib / "extrinsics.json").write_text(json.dumps(
        {"R": camera.R.tolist(), "T": camera.T.tolist()}))

    truths = [
        v.Truth("a", "grid", 73.025, 52.388, 0),
        v.Truth("b", "grid", 117.475, 74.613, 0),
        v.Truth("c", "grid", 95.25, 52.388, 45),
        v.Truth("s0", "slide", 73.025, 52.388, -30),
        v.Truth("s1", "slide", 95.25, 52.388, -30),
        v.Truth("s2", "slide", 117.475, 52.388, -30),
        v.Truth("r0", "repeat", 95.25, 74.613, 20),
        v.Truth("r1", "repeat", 95.25, 74.613, 20),
        v.Truth("r2", "repeat", 95.25, 74.613, 20),
        v.Truth("missing", "repeat", 95.25, 74.613, 20),
        v.Truth("blank", "other", 95.25, 74.613, 0),
    ]
    images = tmp_path / "shots"
    images.mkdir()
    for t in truths:
        if t.name == "missing":
            continue
        if t.name == "blank":
            frame = np.full((720, 1280, 3), 110, np.uint8)
        else:
            x = t.x + (3.0 if t.name == "b" else 0.0)
            frame = _render(robot, camera, center, x, t.y, t.yaw_deg)
        cv2.imwrite(str(images / f"{t.name}.png"), frame)
    truth_csv = tmp_path / "truth.csv"
    v.write_truth(truth_csv, truths)
    return truth_csv, images, calib, truths


# ---- the plan and the csv


def test_default_plan_is_on_floor_corners_and_on_the_sheet():
    board, robot = load_board(), load_robot()
    rows = v.default_plan(board)
    assert len(rows) == 29 and len({t.name for t in rows}) == 29
    assert {t.yaw_deg for t in rows if t.group == "grid"} == {0, 180}  # 90 shows only 2 dots
    assert {t.group for t in rows} == {"grid", "rotation", "slide", "repeat"}
    for t in rows:
        assert v.corner_label(board, t.x, t.y).startswith("corner")
        f = v.footprint(t, robot.size_mm)
        over = max(-f[:, 0].min(), -f[:, 1].min(), f[:, 0].max() - 190.5, f[:, 1].max() - 127.0, 0)
        assert over < 4.0  # at 45 degrees the robot overhangs the front edge by ~3.7 mm


def test_floor_corner_matches_the_sheet_and_rejects_outside():
    board = load_board()
    f = board.floor
    assert v.floor_corner(board, 1, 1) == (
        round((f.sheet_width_mm - f.squares_x * f.square_x_mm) / 2 + f.square_x_mm, 3),
        round((f.sheet_height_mm - f.squares_y * f.square_y_mm) / 2 + f.square_y_mm, 3))
    with pytest.raises(ValueError):
        v.floor_corner(board, 8, 1)
    assert v.corner_label(board, 3.0, 4.0) == "(3.0, 4.0) mm"


def test_truth_csv_round_trip_and_checks(tmp_path):
    rows = v.default_plan(load_board())
    path = tmp_path / "t.csv"
    v.write_truth(path, rows)
    assert v.read_truth(path) == rows

    path.write_text("name,group,x_mm,y_mm\na,g,1,2\n")
    with pytest.raises(SystemExit, match="missing columns yaw_deg"):
        v.read_truth(path)
    path.write_text("name,group,x_mm,y_mm,yaw_deg\na,g,1,2,0\na,g,1,2,0\n")
    with pytest.raises(SystemExit, match="unique"):
        v.read_truth(path)
    path.write_text("name,group,x_mm,y_mm,yaw_deg\na,g,x,2,0\n")
    with pytest.raises(SystemExit, match="bad row"):
        v.read_truth(path)
    with pytest.raises(SystemExit, match="validate plan"):
        v.read_truth(tmp_path / "nope.csv")


def test_plan_writes_once_and_keeps_an_edited_file(tmp_path, capsys):
    path = tmp_path / "v" / "truth.csv"
    v.plan(path)
    assert "29 placements" in capsys.readouterr().out
    path.write_text(path.read_text() + "extra,grid,1,1,0\n")
    v.plan(path)  # no --force: must not overwrite
    assert "exists" in capsys.readouterr().out and "extra" in path.read_text()
    v.plan(path, force=True)
    assert "extra" not in path.read_text()


def test_footprint_turns_with_yaw():
    t0, t90 = v.Truth("a", "g", 10, 20, 0), v.Truth("a", "g", 10, 20, 90)
    f0, f90 = v.footprint(t0, (100, 50, 70)), v.footprint(t90, (100, 50, 70))
    assert np.ptp(f0[:, 0]) == pytest.approx(100) and np.ptp(f0[:, 1]) == pytest.approx(50)
    assert np.ptp(f90[:, 0]) == pytest.approx(50) and np.ptp(f90[:, 1]) == pytest.approx(100)
    np.testing.assert_allclose(f0.mean(axis=0), [10, 20])


def test_yaw_error_wraps_around_180():
    m = v.Measurement(v.Truth("a", "g", 0, 0, 179), "ok", x=0, y=0, yaw_deg=-179)
    assert m.yaw_err == pytest.approx(2.0)
    assert v.wrap_deg(-190) == pytest.approx(170)


# ---- tracking the shots and comparing


def test_run_on_synthetic_shots(synthetic_set, tmp_path):
    truth_csv, images, calib, _ = synthetic_set
    out = tmp_path / "out"
    s = v.run(truth_csv, images, out, calib)

    assert s["shots"] == 11 and s["missing"] == ["missing"] and s["failed"] == ["blank"]
    assert s["ok"] == 9
    grid = s["groups"]["grid"]
    assert grid["ok"] == 3 and grid["shots"] == 3
    assert grid["pos_max"] == pytest.approx(3.0, abs=0.8)  # shot b was set 3 mm off
    assert s["groups"]["slide"]["pos_max"] < 1.5
    assert s["groups"]["slide"]["yaw_max"] < 1.5
    assert s["groups"]["repeat"]["pos_max"] < 1.5

    records = [json.loads(line) for line in (out / "poses.jsonl").read_text().splitlines()]
    assert [r["frame"] for r in records][:2] == ["a", "b"] and len(records) == 10  # no "missing"
    a = records[0]
    assert a["ok"] and a["truth"]["pos_mm"][:2] == [73.025, 52.388] and a["err"]["pos_mm"] < 1.5
    assert abs(a["diag"]["tilt_deg"]) < 3 and abs(a["diag"]["z_offset_mm"]) < 5  # live records too
    blank = records[-1]
    assert not blank["ok"] and "truth" in blank and "err" not in blank
    for name in ("report.md", "summary.json", "results.csv", "floor_map.png", "errors.png",
                 "overlays/a.png", "overlays/blank.png"):
        assert (out / name).is_file(), name
    assert not (out / "overlays" / "missing.png").exists()
    json.loads((out / "summary.json").read_text())
    report = (out / "report.md").read_text()
    assert "absolute error" in report and "repeatability" in report and "straightness" in report
    assert "missing: no image" in report and "failed:" in report


def test_slide_straightness_steps_and_repeatability(synthetic_set, tmp_path):
    truth_csv, images, calib, _ = synthetic_set
    s = v.run(truth_csv, images, tmp_path / "o", calib, plots=False)

    st = s["straightness"]["slide"]
    assert st["true_length_mm"] == pytest.approx(44.45)
    assert st["measured_length_mm"] == pytest.approx(44.45, abs=1.5)
    assert st["max_off_line_mm"] < 1.0
    steps = s["steps"]["slide"]
    assert steps["n"] == 2 and steps["vec_max"] < 1.5 and steps["yaw_max"] < 1.5
    rp = s["repeatability"]["repeat"]
    assert rp["n"] == 3 and rp["std_x_mm"] < 0.1  # identical renderings: no scatter
    assert "grid" not in s["repeatability"] and "grid" not in s["straightness"]


def test_floor_solve_is_checked_against_solvepnp(synthetic_set, tmp_path):
    truth_csv, images, calib, _ = synthetic_set
    s = v.run(truth_csv, images, tmp_path / "o", calib, plots=False)
    p = s["pnp"]
    assert p and p["n"] >= 2  # shots with 4+ dots matched
    assert p["tilt_max_deg"] < 3.0 and p["z_offset_abs_max"] < 5.0  # level robot, true height
    assert p["pos_gap_max"] < 3.0


def test_relative_error_cancels_a_shared_offset():
    def m(name, x, y, yaw, dx=0.0):
        return v.Measurement(v.Truth(name, "slide", x, y, yaw), "ok", x=x + dx, y=y, yaw_deg=yaw)

    shifted = [m("a", 0, 0, 0, 5), m("b", 20, 0, 0, 5), m("c", 40, 0, 0, 5)]  # all 5 mm off
    s = v.summarize(shifted)
    assert s["groups"]["slide"]["pos_mean"] == pytest.approx(5.0)
    assert s["steps"]["slide"]["vec_max"] == pytest.approx(0.0)
    assert s["straightness"]["slide"]["max_off_line_mm"] == pytest.approx(0.0, abs=1e-9)


def test_rotation_steps_wrap_through_180():
    def m(deg, meas):
        return v.Measurement(v.Truth(f"r{deg}", "rotation", 0, 0, deg), "ok", x=0, y=0, yaw_deg=meas)

    s = v.summarize([m(135, 136), m(180, -179), m(-135, -134)])  # all +1 deg off, across the seam
    assert s["steps"]["rotation"]["yaw_max"] == pytest.approx(0.0, abs=1e-9)
    assert s["groups"]["rotation"]["bias_yaw"] == pytest.approx(1.0)


def test_summary_handles_nothing_tracked():
    ms = [v.Measurement(v.Truth("a", "grid", 1, 1, 0), "failed", "x"),
          v.Measurement(v.Truth("b", "grid", 1, 1, 0), "missing", "no image")]
    s = v.summarize(ms)
    assert s["ok"] == 0 and s["pnp"] is None
    text = v.report_md(s, ms, "shots")
    assert "0 tracked" in text and "no shot had 4 or more dots" in text
    assert v.error_plot(ms).shape[2] == 3 and v.pnp_plot(ms) is None


# ---- capture guide, driven by a fake camera and scripted keys


def test_heading_text():
    from cozmo_twin.evaluation.capture import heading_text

    assert heading_text(0) == "front right (+X)"
    assert heading_text(-180) == heading_text(180) == "front left"
    assert heading_text(270) == "front toward the camera"
    assert heading_text(45) == "front 45 deg"


def test_capture_saves_one_shot_per_row_and_skips_taken_ones(synthetic_set, monkeypatch):
    from cozmo_twin.evaluation import capture as cap_mod

    truth_csv, shots, calib, _ = synthetic_set
    frame = cv2.imread(str(shots / "a.png"))
    images = shots.parent / "new_shots"
    images.mkdir()
    cv2.imwrite(str(images / "b.png"), frame)  # already taken: the guide starts at "a", then "c"

    class FakeCamera:
        def read(self):
            return True, frame.copy()

        def set(self, *_):
            pass

        def release(self):
            pass

    keys = iter([ord("s"), ord("s"), ord("p"), ord("s"), ord("q")])
    monkeypatch.setattr(cap_mod, "open_camera", lambda *a: FakeCamera())
    monkeypatch.setattr(cap_mod.cv2, "namedWindow", lambda *a: None)
    monkeypatch.setattr(cap_mod.cv2, "imshow", lambda *a: None)
    monkeypatch.setattr(cap_mod.cv2, "destroyAllWindows", lambda: None)
    monkeypatch.setattr(cap_mod.cv2, "waitKey", lambda *_: next(keys))

    cap_mod.run(truth_csv, images, calib)

    # s saves a; s saves c (b was taken); p steps back from s0 to c; s retakes c
    assert sorted(p.stem for p in images.glob("*.png")) == ["a", "b", "c"]


def test_next_missing_wraps_and_stays_when_done(synthetic_set):
    from cozmo_twin.evaluation.capture import next_missing, save_shot

    truth_csv, shots, _, _ = synthetic_set
    rows = v.read_truth(truth_csv)
    names = [r.name for r in rows]
    assert next_missing(rows, shots, 0) == names.index("missing")  # the only one without an image
    assert next_missing(rows, shots, names.index("missing") + 1) == names.index("missing")  # wraps
    save_shot(shots, "missing", np.zeros((4, 4, 3), np.uint8))
    assert next_missing(rows, shots, 3) == 3  # all taken: stay where we are
    (shots / "missing.png").rename(shots / "missing.jpg")
    save_shot(shots, "missing", np.zeros((4, 4, 3), np.uint8))  # a retake replaces the jpg
    assert not (shots / "missing.jpg").exists() and (shots / "missing.png").exists()


def test_a_group_of_one_point_is_not_a_line():
    ms = [v.Measurement(v.Truth(f"r{k}", "repeat", 5, 5, 0), "ok", x=5, y=5, yaw_deg=0) for k in range(4)]
    s = v.summarize(ms)
    assert s["straightness"] == {} and "repeat" in s["repeatability"]


def test_tracker_needs_the_configured_number_of_dots(tmp_path):
    from cozmo_twin.tracking.track import Tracker

    robot, camera, center = load_robot(), *_camera()
    calib = tmp_path / "calib"
    calib.mkdir()
    K = camera.K.tolist()
    (calib / "camera.json").write_text(json.dumps(
        {"image_size": [1280, 720], "K": K, "undistort": {"K": K, "dist": [0, 0, 0, 0, 0]}}))
    (calib / "extrinsics.json").write_text(json.dumps(
        {"R": camera.R.tolist(), "T": camera.T.tolist()}))
    tracker = Tracker(calib)
    assert tracker.min_dots == 3  # config/tracking.toml
    away = _render(robot, camera, center, 95.25, 74.613, 90)  # only the two yellow dots face us
    result = tracker.process(away, "away", 0.0)
    assert not result.record["ok"] and "need 3+" in result.record["reason"]
    tracker.min_dots = 2
    assert tracker.process(away, "away", 0.0).record["ok"]
    front = tracker.process(_render(robot, camera, center, 95.25, 74.613, 0), "front", 0.0)
    assert front.pnp and "tilt_deg" in front.record["diag"]
