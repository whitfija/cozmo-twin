"""pinhole geometry, pure numpy.

convention: x_camera = R @ X_world + T, camera x right, y down, z forward.
pixels: u = fx * x / z + ox, v = fy * y / z + oy.
"""

import numpy as np


def intrinsic_matrix(fx: float, fy: float, ox: float, oy: float) -> np.ndarray:
    return np.array([[fx, 0, ox], [0, fy, oy], [0, 0, 1]], dtype=float)


def project(points: np.ndarray, K: np.ndarray, R: np.ndarray, T: np.ndarray) -> np.ndarray:
    camera = points @ R.T + T
    pixels = camera @ K.T
    return pixels[:, :2] / pixels[:, 2:]


def rms(predicted: np.ndarray, observed: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.sum((predicted - observed) ** 2, axis=1))))


def nearest_rotation(A: np.ndarray) -> np.ndarray:
    U, _, Vt = np.linalg.svd(A)
    return U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt


def _normalize(points: np.ndarray) -> np.ndarray:
    """similarity transform: centroid to 0, mean distance sqrt(dimension)."""
    dim = points.shape[1]
    center = points.mean(axis=0)
    scale = np.sqrt(dim) / np.linalg.norm(points - center, axis=1).mean()
    S = np.eye(dim + 1) * scale
    S[-1, -1] = 1
    S[:dim, -1] = -scale * center
    return S


def projection_matrix(world: np.ndarray, pixels: np.ndarray) -> np.ndarray:
    """3x4 M from 2N x 12 system, solved by SVD. needs non-coplanar points."""
    S, U = _normalize(pixels), _normalize(world)
    X = np.c_[world, np.ones(len(world))] @ U.T
    x = np.c_[pixels, np.ones(len(pixels))] @ S.T
    zeros = np.zeros_like(X)
    A = np.empty((2 * len(X), 12))
    A[0::2] = np.hstack([X, zeros, -x[:, :1] * X])
    A[1::2] = np.hstack([zeros, X, -x[:, 1:2] * X])
    M = np.linalg.svd(A)[2][-1].reshape(3, 4)
    M = np.linalg.inv(S) @ M @ U
    M /= np.linalg.norm(M[2, :3])
    # the sign that puts the points in front of the camera
    if np.mean(np.c_[world, np.ones(len(world))] @ M[2]) < 0:
        M = -M
    return M


def decompose(M: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """K, R, T from a scaled projection matrix (skew ignored)."""
    q1, q2, q3 = M[:, :3]
    ox, oy = q1 @ q3, q2 @ q3
    fx = np.linalg.norm(np.cross(q1, q3))
    fy = np.linalg.norm(np.cross(q2, q3))
    R = nearest_rotation(np.array([(q1 - ox * q3) / fx, (q2 - oy * q3) / fy, q3]))
    Tz = M[2, 3]
    T = np.array([(M[0, 3] - ox * Tz) / fx, (M[1, 3] - oy * Tz) / fy, Tz])
    return intrinsic_matrix(fx, fy, ox, oy), R, T


def extrinsics(world: np.ndarray, pixels: np.ndarray, K: np.ndarray):
    """R, T with K known: K^-1 M is proportional to [R | T]."""
    Rt = np.linalg.inv(K) @ projection_matrix(world, pixels)
    Rt /= np.linalg.norm(Rt[:, :3], axis=1).mean()
    return nearest_rotation(Rt[:, :3]), Rt[:, 3]
