"""3D control points of the L platform, in the world frame (mm)."""

import numpy as np

from cozmo_twin.config import Board, Face


def _grid(face: Face) -> np.ndarray:
    """Inner corners as (u, v) from the sheet's lower-left, row by row from the bottom."""
    cols, rows = face.inner_corners
    i, j = np.meshgrid(np.arange(1, cols + 1), np.arange(1, rows + 1))
    u = face.margin_x_mm + i.ravel() * face.square_x_mm
    v = face.margin_y_mm + j.ravel() * face.square_y_mm
    return np.column_stack([u, v])


def floor_points(board: Board) -> np.ndarray:
    uv = _grid(board.floor)
    return np.column_stack([uv, np.zeros(len(uv))])


def wall_points(board: Board) -> np.ndarray:
    uv = _grid(board.wall)
    y = np.full(len(uv), board.wall_plane_y_mm)
    return np.column_stack([uv[:, 0], y, board.wall_bottom_z_mm + uv[:, 1]])
