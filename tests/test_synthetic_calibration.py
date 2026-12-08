import numpy as np

from cozmo_twin.calibration.board import floor_points, wall_points
from cozmo_twin.config import load_board
from cozmo_twin.core import geometry as g


def test_recovers_known_camera():
    board = load_board()
    world = np.vstack([floor_points(board), wall_points(board)])
    K = g.intrinsic_matrix(900, 910, 650, 355)
    # camera in front of and above the L, looking back and down
    center = np.array([40.0, -250.0, 200.0])
    forward = np.array([95.0, 90.0, 40.0]) - center
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    R = np.array([right, np.cross(forward, right), forward])
    T = -R @ center
    pixels = g.project(world, K, R, T)

    K2, R2, T2 = g.decompose(g.projection_matrix(world, pixels))
    np.testing.assert_allclose(K2, K, atol=1e-6)
    np.testing.assert_allclose(R2, R, atol=1e-9)
    np.testing.assert_allclose(T2, T, atol=1e-6)

    noisy = pixels + np.random.default_rng(0).normal(0, 0.2, pixels.shape)
    K3 = g.decompose(g.projection_matrix(world, noisy))[0]
    np.testing.assert_allclose(K3[[0, 1], [0, 1]], [900, 910], rtol=0.03)
    R4, T4 = g.extrinsics(world, noisy, K)
    np.testing.assert_allclose(-R4.T @ T4, center, atol=3)
