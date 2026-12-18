"""Planned poses stay in the safety box, look at the marker and give a solvable set."""

import numpy as np
from scipy.spatial.transform import Rotation

from hand_eye_calibration_ros2 import pose_planner, solver


def _tf(rotation, translation):
    m = np.eye(4)
    m[:3, :3] = rotation.as_matrix()
    m[:3, 3] = translation
    return m


X = _tf(Rotation.from_quat([0.658, -0.284, 0.6375, 0.282]), [0.022, -0.064, 0.037])
# camera above the marker, looking down at it from ~40 cm
CAM0 = _tf(Rotation.from_euler('x', 180, degrees=True), [0.5, 0.0, 0.45])
START = CAM0 @ np.linalg.inv(X)
MARKER = _tf(Rotation.identity(), [0.52, 0.03, 0.05])
LIMITS = pose_planner.Limits(max_offset_m=0.15, max_rotation_deg=50.0, min_z_m=0.10)


def test_calibration_poses_are_safe_look_at_the_marker_and_solve():
    poses = pose_planner.calibration_poses(START, X, MARKER[:3, 3], count=15, limits=LIMITS)
    assert len(poses) == 15
    for flange in poses:
        assert LIMITS.violation(flange, START) is None
        cam = flange @ X
        view = MARKER[:3, 3] - cam[:3, 3]
        assert np.dot(cam[:3, 2], view / np.linalg.norm(view)) > 0.999  # marker centred
    # the marker as each pose would see it: the solver must give X back
    seen = [np.linalg.inv(f @ X) @ MARKER for f in poses]
    estimate, info = solver.solve(poses, seen)
    np.testing.assert_allclose(estimate, X, atol=1e-6)


def test_a_rough_camera_estimate_still_keeps_the_marker_near_the_centre():
    wrong = X @ _tf(Rotation.from_euler('xyz', [2, -2, 1], degrees=True), [0.01, -0.01, 0.01])
    for flange in pose_planner.calibration_poses(START, wrong, MARKER[:3, 3], limits=LIMITS):
        cam = flange @ X  # where the camera really is
        view = MARKER[:3, 3] - cam[:3, 3]
        angle = np.degrees(np.arccos(np.dot(cam[:3, 2], view / np.linalg.norm(view))))
        assert angle < 10.0  # well inside a ~40 deg half field of view


def test_search_poses_keep_the_camera_in_place_and_respect_the_limits():
    poses = pose_planner.search_poses(START, X, tilt_deg=25.0, limits=LIMITS)
    assert len(poses) == 12
    for flange in poses:
        assert LIMITS.violation(flange, START) is None
        np.testing.assert_allclose((flange @ X)[:3, 3], CAM0[:3, 3], atol=1e-9)


def test_poses_outside_a_tight_box_are_shrunk_or_left_out():
    tight = pose_planner.Limits(max_offset_m=0.05, max_rotation_deg=50.0, min_z_m=0.10)
    poses = pose_planner.calibration_poses(START, X, MARKER[:3, 3], limits=tight)
    assert all(tight.violation(f, START) is None for f in poses)


def test_the_workspace_box_keeps_flange_and_camera_inside():
    # a column right behind the start pose: nothing may go to x below the start camera
    box = [CAM0[0, 3] - 0.01, 1.0, -0.5, 0.5, 0.0, 1.0]
    boxed = pose_planner.Limits(0.15, 50.0, 0.10, workspace=box)
    poses = pose_planner.calibration_poses(START, X, MARKER[:3, 3], limits=boxed)
    assert 0 < len(poses) < 15  # the poses towards the column are shrunk or left out
    for flange in poses:
        assert flange[0, 3] >= box[0] and (flange @ X)[0, 3] >= box[0]
    assert 'outside the workspace' in boxed.violation(START, START, CAM0[:3, 3] - [0.05, 0, 0])


def _off_axis_deg(flange, x_true, marker):
    cam = flange @ x_true
    view = marker - cam[:3, 3]
    return np.degrees(np.arccos(np.dot(cam[:3, 2], view / np.linalg.norm(view))))


def test_two_rounds_keep_the_marker_in_view_with_a_wrong_camera_estimate():
    # camera moved since the last calibration: estimate off by 10 deg and 2 cm
    wrong = X @ _tf(Rotation.from_euler('xyz', [6, -8, 3], degrees=True), [0.02, -0.01, 0.01])
    rng = np.random.default_rng(4)
    half_fov = 21.0  # D415 at 640x480, vertical
    # where the old estimate puts the marker, from what the camera really sees at the start
    seen = np.linalg.inv(START @ X) @ MARKER
    guess_marker = (START @ wrong @ seen)[:3, 3]
    small = pose_planner.calibration_poses(START, wrong, guess_marker, count=6, max_tilt_deg=12,
                                           max_roll_deg=18, distance_jitter_m=0.02,
                                           limits=LIMITS)
    assert max(_off_axis_deg(f, X, MARKER[:3, 3]) for f in small) < half_fov - 5
    noisy = [np.linalg.inv(f @ X) @ MARKER @ _tf(
        Rotation.from_rotvec(rng.normal(size=3) * np.deg2rad(0.2)), rng.normal(size=3) * 0.001)
        for f in small]
    rough = solver.solve(small, noisy)[0]
    full = pose_planner.calibration_poses(START, rough, (START @ rough @ seen)[:3, 3],
                                          limits=LIMITS)
    assert max(_off_axis_deg(f, X, MARKER[:3, 3]) for f in full) < half_fov - 5
