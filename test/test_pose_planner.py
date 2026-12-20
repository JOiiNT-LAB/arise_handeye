# Copyright 2026 JOiiNT-LAB
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Planned poses stay in the safety box, look at the marker and give a solvable set."""

import numpy as np
from scipy.spatial.transform import Rotation

from arise_handeye import pose_planner, solver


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


def test_rounds_after_a_search_aim_from_the_look_and_keep_the_box_on_the_start():
    look = pose_planner.search_poses(START, X, tilt_deg=20.0, limits=LIMITS)[0]
    poses = pose_planner.calibration_poses(look, X, MARKER[:3, 3], count=6, limits=LIMITS,
                                           anchor_flange=START)
    assert poses
    for flange in poses:
        assert LIMITS.violation(flange, START) is None
        assert _off_axis_deg(flange, X, MARKER[:3, 3]) < 0.1


def test_wiggle_poses_keep_the_marker_in_view_with_a_very_wrong_estimate_and_solve():
    very_wrong = X @ _tf(Rotation.from_euler('xyz', [40, -30, 60], degrees=True), [0.05, 0, 0])
    poses = pose_planner.wiggle_poses(START, very_wrong, count=6, angle_deg=10.0, limits=LIMITS)
    assert len(poses) == 6
    for flange in poses:
        assert LIMITS.violation(flange, START) is None
        assert _off_axis_deg(flange, X, MARKER[:3, 3]) < 21.0 - 5  # D415 vertical half FOV
    seen = [np.linalg.inv(f @ X) @ MARKER for f in poses]
    np.testing.assert_allclose(solver.solve(poses, seen)[0], X, atol=1e-6)


K = np.array([[615.0, 0, 320], [0, 615.0, 240], [0, 0, 1]])  # D435 colour, 640x480
VIEW = (K, 640, 480, 40, [])
CORNERS = (MARKER @ np.c_[pose_planner.marker_corners(0.15), np.ones(4)].T).T[:, :3]


def test_round_one_turns_keep_a_big_marker_in_the_image_with_a_very_wrong_estimate():
    very_wrong = X @ _tf(Rotation.from_euler('xyz', [40, -30, 60], degrees=True), [0.05, 0, 0])
    corners_cam = (np.linalg.inv(START @ X) @ np.c_[CORNERS, np.ones(4)].T).T[:, :3]
    lever = np.linalg.norm(X[:3, 3]) + 0.05
    turn = pose_planner.safe_turn_deg(corners_cam, VIEW, lever)
    assert 2.0 < turn < 10.0  # 15 cm marker from 40 cm: little room
    poses = pose_planner.wiggle_poses(START, very_wrong, count=6, angle_deg=turn, limits=LIMITS)
    assert len(poses) == 6
    for flange in poses:
        assert pose_planner.in_image(flange @ X, CORNERS, VIEW)  # the real camera
    # a marker filling the image leaves no room
    assert pose_planner.safe_turn_deg(corners_cam * [1, 1, 0.4], VIEW, lever) == 0.0


def test_aimed_poses_keep_the_whole_marker_in_the_image():
    poses = pose_planner.calibration_poses(START, X, MARKER[:3, 3], limits=LIMITS,
                                           corners_base=CORNERS, view=VIEW)
    assert len(poses) >= 6
    assert all(pose_planner.in_image(f @ X, CORNERS, VIEW) for f in poses)


def test_excluded_boxes_count_as_image_border():
    corners_cam = (np.linalg.inv(START @ X) @ np.c_[CORNERS, np.ones(4)].T).T[:, :3]
    u, v = pose_planner._pixels(corners_cam, K)
    free = pose_planner.safe_turn_deg(corners_cam, VIEW, 0.1)
    # a gripper finger just left of the marker: less room, and none once it touches
    near = (K, 640, 480, 40, [[0, 0, np.min(u) - 50, 480]])
    assert 0 < pose_planner.safe_turn_deg(corners_cam, near, 0.1) < free
    touching = (K, 640, 480, 40, [[0, 0, np.min(u) + 1, 480]])
    assert pose_planner.safe_turn_deg(corners_cam, touching, 0.1) == 0.0
    assert not pose_planner.in_image(START @ X, CORNERS, touching)


def test_three_rounds_from_a_very_wrong_estimate_keep_the_marker_in_the_image():
    # marker ~60 cm below the camera, 100 mm / 40 deg box, camera estimate off by tens of
    # degrees. shortcut: no gripper in the image; with a finger box next to the marker the
    # round-1 estimate (3 deg turns) is too rough and round 3 can put it behind the finger.
    start = _tf(Rotation.from_euler('x', 180, degrees=True), [0.52, 0.03, 0.65]) @ np.linalg.inv(X)
    limits = pose_planner.Limits(0.10, 40.0, 0.10)  # with 0.06 round 3 keeps 1 pose of 15
    corners_cam = (np.linalg.inv(start @ X) @ np.c_[CORNERS, np.ones(4)].T).T[:, :3]
    view = (K, 640, 480, 20, [])
    x_est = X @ _tf(Rotation.from_euler('xyz', [40, -30, 60], degrees=True), [0.05, 0, 0])
    rng = np.random.default_rng(1)
    robots, seen = [], []

    def capture(poses):
        assert len(poses) >= 4
        for f in poses:
            assert pose_planner.in_image(f @ X, CORNERS, view)  # the real camera
            robots.append(f)
            seen.append(np.linalg.inv(f @ X) @ MARKER @ _tf(
                Rotation.from_rotvec(rng.normal(size=3) * np.deg2rad(0.2)),
                rng.normal(size=3) * 0.001))
        return solver.solve(robots, seen)[0]

    turn = pose_planner.safe_turn_deg(corners_cam, view, np.linalg.norm(x_est[:3, 3]) + 0.05)
    x_est = capture(pose_planner.wiggle_poses(start, x_est, 6, min(turn, 10), limits=limits))
    corners = np.c_[pose_planner.marker_corners(0.15), np.ones(4)].T
    for scale, count in ((0.4, 6), (1.0, 15)):
        marker = start @ x_est @ (np.linalg.inv(start @ X) @ MARKER)  # where it seems to be
        x_est = capture(pose_planner.calibration_poses(
            start, x_est, marker[:3, 3], count, 25 * scale, 30 * scale, 0.05 * scale,
            limits=limits, corners_base=(marker @ corners).T[:, :3], view=view))
    assert np.linalg.norm(x_est[:3, 3] - X[:3, 3]) < 0.005
