"""3D control points of the L platform, in the world frame (mm)."""

import numpy as np

from cozmo_twin.config import Board, Face


def _grid(face: Face) -> np.ndarray:
    """Inner corners as (u, v) from the sheet's lower-left, row by row from the bottom."""
    cols, rows = face.inner_corners
    i, j = np.meshgrid(np.arange(1, cols + 1), np.arange(1, rows + 1))
    # centre using the measured size: that is what is actually on the sheet
    u = (face.sheet_width_mm - face.squares_x * face.square_x_mm) / 2 + i.ravel() * face.square_x_mm
    v = (
        face.sheet_height_mm - face.squares_y * face.square_y_mm
    ) / 2 + j.ravel() * face.square_y_mm
    return np.column_stack([u, v])


def floor_points(board: Board) -> np.ndarray:
    uv = _grid(board.floor)
    return np.column_stack([uv, np.zeros(len(uv))])


def wall_points(board: Board) -> np.ndarray:
    u, v = _grid(board.wall).T
    yaw, lean = np.radians([board.wall_yaw_deg, board.wall_lean_deg])
    origin = np.array([board.wall_x_offset_mm, board.wall_plane_y_mm, board.wall_bottom_z_mm])
    along = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    up = np.array([0.0, np.sin(lean), np.cos(lean)])
    return origin + u[:, None] * along + v[:, None] * up
