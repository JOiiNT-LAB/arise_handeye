"""A view counts as new only if the flange is turned enough from every capture."""

import numpy as np
from scipy.spatial.transform import Rotation

from hand_eye_calibration_ros2.quality import is_new_view


def _pose(rotvec_deg, xyz=(0.4, 0.0, 0.5)):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_rotvec(np.radians(rotvec_deg)).as_matrix()
    m[:3, 3] = xyz
    return m


def test_new_view_needs_a_turn_from_every_capture():
    captured = [_pose([0, 0, 0]), _pose([30, 0, 0])]
    assert is_new_view(_pose([0, 0, 0]), [], 10.0) == (True, None)
    assert is_new_view(_pose([0, 5, 0]), captured, 10.0) == (False, 0)
    assert is_new_view(_pose([27, 0, 0]), captured, 10.0) == (False, 1)
    assert is_new_view(_pose([0, 12, 0]), captured, 10.0) == (True, 0)
    # moving without turning is not a new view
    assert is_new_view(_pose([0, 0, 0], (0.6, 0.2, 0.3)), captured, 10.0)[0] is False
