"""free 6-DOF pose of the matched dots (cv2.solvePnP), as a check on the floor solve"""

import cv2
import numpy as np

from cozmo_twin.config import Robot
from cozmo_twin.core import geometry as g
from cozmo_twin.tracking.pose import Camera, Pose

MIN_DOTS = 4  # fewer matched dots leave the free solve ambiguous


def pnp_check(robot: Robot, camera: Camera, blobs: dict, pose: Pose) -> dict | None:
    """free 6-DOF pose of the matched dots with cv2.solvePnP, expressed in the world.

    the floor solve assumes the robot is level at plate.height_mm; this one assumes nothing, so
    its tilt and height offset measure how well that assumption (and the dot measurements) hold.
    needs 4+ matched dots; None otherwise.
    """
    names = [m.name for m in robot.markers if m.name in pose.matches]
    if len(names) < MIN_DOTS:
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
