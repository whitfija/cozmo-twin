"""fake pose stream for viewer development: a lap around the floor with the robot facing along it."""

import numpy as np

from cozmo_twin.core.frames import yaw_quat


def synth_pose(t: float, n: int, height_mm: float, floor=(190.5, 127.0)) -> dict:
    """one poses.jsonl record at time t (seconds). every 97th frame is a dropout."""
    cx, cy = floor[0] / 2, floor[1] / 2
    ax, ay = 0.28 * floor[0], 0.22 * floor[1]  # keeps a ~100 mm robot on the sheet
    w = 0.5
    x, y = cx + ax * np.cos(w * t), cy + ay * np.sin(2 * w * t)
    dx, dy = -ax * w * np.sin(w * t), 2 * ay * w * np.cos(2 * w * t)
    yaw = float(np.arctan2(dy, dx))
    record = {"frame": f"synth_{n:05d}", "t": t, "ok": n % 97 != 0}
    if record["ok"]:
        q = yaw_quat(yaw)
        record |= {
            "pos_mm": [round(float(x), 1), round(float(y), 1), height_mm],
            "yaw_deg": round(float(np.degrees(yaw)), 1),
            "quat_wxyz": [round(float(v), 4) for v in q],
            "diag": {"reproj_px": 0.5, "n_markers": 6},
            "reason": None,
        }
    else:
        record |= {"diag": {"n_markers": 0}, "reason": "synthetic dropout"}
    return record
