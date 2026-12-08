import re

import numpy as np
import pytest

from cozmo_twin.calibration.board import floor_points, wall_points
from cozmo_twin.config import ConfigError, load_board, load_robot, load_tracking


def test_shipped_configs_load():
    board = load_board()
    assert board.floor.inner_corners
    assert len(load_robot().markers) >= 4
    assert load_tracking()


def test_control_points():
    board = load_board()
    for face, points in ((board.floor, floor_points(board)), (board.wall, wall_points(board))):
        cols, rows = face.inner_corners
        assert points.shape == (cols * rows, 3)
        np.testing.assert_allclose(
            points[0, 0],
            (face.sheet_width_mm - face.squares_x * face.square_x_mm) / 2
            + face.square_x_mm
            + (board.wall_x_offset_mm if face is board.wall else 0),
            atol=1.0,
        )
    assert not floor_points(board)[:, 2].any()
    np.testing.assert_allclose(wall_points(board)[:, 1], board.wall_plane_y_mm, atol=6)


def test_rejects_symmetric_grid(tmp_path):
    from cozmo_twin.config import DEFAULT_CONFIG_DIR

    text = (DEFAULT_CONFIG_DIR / "board.toml").read_text()
    (tmp_path / "board.toml").write_text(
        re.sub(
            r"squares_x = \d+", "squares_x = 7", re.sub(r"squares_y = \d+", "squares_y = 5", text)
        )
    )
    with pytest.raises(ConfigError, match="odd x even"):
        load_board(tmp_path)
