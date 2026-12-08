import numpy as np

from cozmo_twin.core import frames as f


def test_axes_map():
    np.testing.assert_allclose(f.w_to_v([1, 0, 0]), [1, 0, 0])
    np.testing.assert_allclose(f.w_to_v([0, 1, 0]), [0, 0, -1])  # toward the wall = away from viewer
    np.testing.assert_allclose(f.w_to_v([0, 0, 1]), [0, 1, 0])  # up is up


def test_round_trip():
    p = np.random.default_rng(0).normal(size=(5, 3))
    np.testing.assert_allclose(f.v_to_w(f.w_to_v(p)), p)


def _rot_from_quat(q):
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def test_yaw_90_turns_front_toward_the_wall():
    q_w = f.yaw_quat(np.pi / 2)
    front_w = _rot_from_quat(q_w) @ [1, 0, 0]
    np.testing.assert_allclose(front_w, [0, 1, 0], atol=1e-12)
    # in the viewer the same rotation must take the viewer's front (+X) to where +Y_W went
    front_v = _rot_from_quat(f.quat_w_to_v(q_w)) @ [1, 0, 0]
    np.testing.assert_allclose(front_v, f.w_to_v(front_w), atol=1e-12)


def test_any_rotation_agrees_in_both_frames():
    q = np.array([0.5, 0.5, -0.5, 0.5])  # unit quaternion
    p = np.array([0.3, -1.2, 2.0])
    in_w = f.w_to_v(_rot_from_quat(q) @ p)
    in_v = _rot_from_quat(f.quat_w_to_v(q)) @ f.w_to_v(p)
    np.testing.assert_allclose(in_v, in_w, atol=1e-12)
