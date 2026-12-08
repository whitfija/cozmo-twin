import numpy as np
import pytest

from cozmo_twin.config import load_robot
from cozmo_twin.core import geometry as g
from cozmo_twin.tracking.pose import Camera, place, solve


def _scene(yaw_deg):
    """dot positions as the camera would see them with the robot at (95, 60)."""
    robot = load_robot()
    # camera in front of the board, looking back (+Y) and down
    center = np.array([95.0, -260.0, 210.0])
    forward = np.array([95.0, 60.0, 30.0]) - center
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    R = np.array([right, np.cross(forward, right), forward])
    camera = Camera(g.intrinsic_matrix(915, 910, 620, 355), R, -R @ center)

    yaw = np.radians(yaw_deg)
    blobs: dict[str, list] = {}
    for marker in robot.markers:
        outward = np.array([0, np.sign(marker.pos[1]), 0.0 if marker.pos[1] else 1.0])
        world = place(np.array([marker.pos]), 95, 60, yaw)[0]
        if place(outward[None], 0, 0, yaw)[0] @ (center - world) > 0:
            blobs.setdefault(marker.color, []).append(
                g.project(world[None], camera.K, camera.R, camera.T)[0]
            )
    return robot, camera, {k: np.array(v[::-1]) for k, v in blobs.items()}


@pytest.mark.parametrize("yaw_deg", [-140, -40, 40, 140])
def test_recovers_pose_from_visible_dots(yaw_deg):
    robot, camera, blobs = _scene(yaw_deg)
    pose = solve(blobs, robot, camera, 1.0)

    assert pose and not pose.ambiguous
    np.testing.assert_allclose([pose.x, pose.y], [95, 60], atol=0.1)
    assert abs(np.degrees(pose.yaw) - yaw_deg) < 0.1


def test_two_top_dots_alone_are_flagged():
    robot, camera, blobs = _scene(90)  # facing straight away: only the yellow dots show
    assert solve(blobs, robot, camera, 3.0).ambiguous
