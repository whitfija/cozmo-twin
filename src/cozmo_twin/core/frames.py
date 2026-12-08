"""world <-> viewer frame conversions. the viewer (three.js) does the same maths in scene.js.

W world: X right along the floor sheet, Y toward the wall, Z up, right-handed, mm.
V viewer: three.js, X right, Y up, Z toward the viewer.

    (x, y, z)_W -> (x, z, -y)_V

this is a proper rotation (determinant +1): -90 degrees about X. a yaw about +Z in W (counter-
clockwise seen from above) is the same angle about +Y in V. quaternions are (w, x, y, z) in W.
"""

import numpy as np


def w_to_v(points) -> np.ndarray:
    p = np.asarray(points, dtype=float)
    return np.stack([p[..., 0], p[..., 2], -p[..., 1]], axis=-1)


def v_to_w(points) -> np.ndarray:
    p = np.asarray(points, dtype=float)
    return np.stack([p[..., 0], -p[..., 2], p[..., 1]], axis=-1)


def quat_w_to_v(q_wxyz) -> np.ndarray:
    """same rotation, expressed in the viewer frame; returns (w, x, y, z)."""
    w, x, y, z = q_wxyz
    return np.array([w, x, z, -y])


def yaw_quat(yaw_rad: float) -> np.ndarray:
    return np.array([np.cos(yaw_rad / 2), 0.0, 0.0, np.sin(yaw_rad / 2)])
