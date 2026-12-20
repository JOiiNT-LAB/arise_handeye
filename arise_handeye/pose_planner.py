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
"""
Where to move the arm for an automatic calibration (no ROS needed).

All poses are 4x4 matrices in the robot base frame. `x_guess` is the current estimate of
end effector -> camera optical frame (z axis = viewing direction); it only needs to be
roughly right (a few cm / degrees), it is what makes the camera look at the marker.
"""

import numpy as np
from scipy.spatial.transform import Rotation

GOLDEN_ANGLE = np.pi * (3.0 - np.sqrt(5.0))


class Limits:
    """
    Where planned poses may go.

    Near the start pose and, if `workspace` is given ([x_min, x_max, y_min, y_max, z_min,
    z_max] in the base frame), with the flange and the camera inside that box: it keeps them
    away from fixed obstacles such as frame columns.
    """

    def __init__(self, max_offset_m=0.15, max_rotation_deg=50.0, min_z_m=0.10, workspace=None):
        self.max_offset_m = max_offset_m
        self.max_rotation_deg = max_rotation_deg
        self.min_z_m = min_z_m
        self.workspace = None if workspace is None else np.asarray(workspace, float).reshape(3, 2)

    def violation(self, flange, start, camera=None):
        """Why `flange` (with the camera at position `camera`) is not allowed, or None."""
        if self.workspace is not None:
            for name, point in (('flange', flange[:3, 3]), ('camera', camera)):
                if point is not None and not np.all((self.workspace[:, 0] <= point)
                                                    & (point <= self.workspace[:, 1])):
                    return f'{name} at {np.round(point, 3).tolist()} outside the workspace box'

        offset = np.linalg.norm(flange[:3, 3] - start[:3, 3])
        if offset > self.max_offset_m:
            return (f'{offset * 1000:.0f} mm from the start pose '
                    f'(max {self.max_offset_m * 1000:.0f})')
        turn = np.degrees((Rotation.from_matrix(start[:3, :3]).inv()
                           * Rotation.from_matrix(flange[:3, :3])).magnitude())
        if turn > self.max_rotation_deg:
            return f'{turn:.0f} deg from the start pose (max {self.max_rotation_deg:.0f})'
        if flange[2, 3] < self.min_z_m:
            return f'z {flange[2, 3]:.3f} m below the minimum {self.min_z_m:.3f}'
        return None


def _rot(axis, angle):
    return Rotation.from_rotvec(np.asarray(axis) * angle).as_matrix()


def _align(a, b):
    """Smallest rotation turning unit vector a onto unit vector b."""
    axis = np.cross(a, b)
    s, c = np.linalg.norm(axis), float(np.dot(a, b))
    if s < 1e-9:
        return np.eye(3)  # shortcut: a == -b never happens here (marker behind the camera)
    return _rot(axis / s, np.arctan2(s, c))


def marker_corners(size_m):
    """Return the 4 corners of a square marker of side `size_m`, in its own frame (z = 0)."""
    h = size_m / 2.0
    return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])


def _pixels(points_cam, K):
    return (K[0, 0] * points_cam[:, 0] / points_cam[:, 2] + K[0, 2],
            K[1, 1] * points_cam[:, 1] / points_cam[:, 2] + K[1, 2])


def _room_px(u, v, view):
    """Clearance in px of the marker corners from the image border and the excluded boxes."""
    K, width, height, margin, exclude = view
    room = min(np.min(u), width - np.max(u), np.min(v), height - np.max(v)) - margin
    for u0, v0, u1, v1 in exclude:  # e.g. the gripper fingers, always at the same pixels
        gap_u = max(u0 - np.max(u), np.min(u) - u1, 0.0)
        gap_v = max(v0 - np.max(v), np.min(v) - v1, 0.0)
        room = min(room, np.hypot(gap_u, gap_v) - margin)
    return float(room)


def in_image(camera, corners_base, view):
    """
    Whether all marker corners (base frame) are clear in the image of `camera`.

    `view` = (K 3x3, width, height, margin_px, exclude): every corner `margin_px` inside
    the image and the marker's bounding box `margin_px` away from each excluded box
    (u_min, v_min, u_max, v_max) in px.
    """
    p = (corners_base - camera[:3, 3]) @ camera[:3, :3]  # base -> camera frame
    if np.any(p[:, 2] <= 0.05):
        return False
    return _room_px(*_pixels(p, view[0]), view) > 0


def safe_turn_deg(corners_cam, view, lever_m):
    """
    Largest turn of the flange, about any axis, that keeps the marker clear in the image.

    Needs no camera estimate: from the corners as the camera sees them now and an upper
    bound `lever_m` of the flange -> camera distance (the camera also shifts by about
    lever * angle). Small-angle bound: a pixel at radius r from the centre moves by at
    most f (1 + (r / f)^2) per radian. 0 if the marker is already at the margin.
    """
    K = view[0]
    u, v = _pixels(corners_cam, K)
    room = _room_px(u, v, view)
    if room <= 0:
        return 0.0
    f = max(K[0, 0], K[1, 1])
    r = float(np.max(np.hypot(u - K[0, 2], v - K[1, 2])))
    angle = room / (f * (1.0 + (r / f) ** 2))
    return float(np.degrees(angle / (1.0 + lever_m / float(np.min(corners_cam[:, 2])))))


def _flange(cam_rotation, cam_position, x_guess):
    cam = np.eye(4)
    cam[:3, :3], cam[:3, 3] = cam_rotation, cam_position
    return cam @ np.linalg.inv(x_guess)


def search_poses(start_flange, x_guess, tilt_deg=25.0, limits=None):
    """
    Look around from the start pose to find the marker.

    The camera stays where it is and tilts on two rings (half and full `tilt_deg`, 4 + 8
    directions). Poses outside `limits` are left out.
    """
    limits = limits or Limits()
    cam = start_flange @ x_guess
    x_axis, y_axis = cam[:3, 0], cam[:3, 1]
    poses = []
    for tilt, count in ((tilt_deg / 2.0, 4), (tilt_deg, 8)):
        for k in range(count):
            az = 2.0 * np.pi * k / count
            axis = np.cos(az) * x_axis + np.sin(az) * y_axis
            flange = _flange(_rot(axis, np.radians(tilt)) @ cam[:3, :3], cam[:3, 3], x_guess)
            if limits.violation(flange, start_flange, cam[:3, 3]) is None:
                poses.append(flange)
    return poses


def wiggle_poses(start_flange, x_guess, count=6, angle_deg=10.0, limits=None,
                 anchor_flange=None):
    """
    Small turns of the flange in place, for a first round that needs no camera estimate.

    It turns about its own x, y, z axes (+ and -, half the angle after the first six).
    They do not use `x_guess` to aim (only to keep the camera in the workspace
    box), so a marker near the image centre at the start stays in view even when the camera
    estimate is wrong. Poses outside `limits` (measured from `anchor_flange`, default
    `start_flange`) are left out.
    """
    limits = limits or Limits()
    anchor = start_flange if anchor_flange is None else anchor_flange
    axes = np.vstack([np.eye(3), -np.eye(3)])[[0, 3, 1, 4, 2, 5]]
    poses = []
    for k in range(count):
        turn = np.eye(4)
        turn[:3, :3] = _rot(axes[k % 6], np.radians(angle_deg if k < 6 else angle_deg / 2.0))
        flange = start_flange @ turn
        if limits.violation(flange, anchor, (flange @ x_guess)[:3, 3]) is None:
            poses.append(flange)
    return poses


def calibration_poses(start_flange, x_guess, marker_position, count=15, max_tilt_deg=30.0,
                      max_roll_deg=45.0, distance_jitter_m=0.05, min_distance_m=0.25,
                      limits=None, anchor_flange=None, corners_base=None, view=None):
    """
    Camera poses on a spherical cap around the marker, all looking at it.

    The viewing direction is tilted away from the current one by up to `max_tilt_deg`
    (directions spread by the golden angle), the camera is rolled about its axis by up to
    `max_roll_deg` and the distance varied by `distance_jitter_m`: rotations about three
    axes, which the solver needs. A pose outside `limits` has its tilt reduced until it
    fits; if it never does it is left out. `limits` are measured from `anchor_flange`
    (default: `start_flange`). With `corners_base` (marker corners in the base frame) and
    `view` (see in_image), a pose must also keep the whole marker in the image. Returns
    flange poses.
    """
    limits = limits or Limits()
    anchor = start_flange if anchor_flange is None else anchor_flange
    marker_position = np.asarray(marker_position, dtype=float)
    cam0 = start_flange @ x_guess
    view0 = marker_position - cam0[:3, 3]
    d0 = float(np.linalg.norm(view0))
    view0 /= d0
    # aim the camera straight at the marker first, keeping its roll
    aimed = _align(cam0[:3, 2], view0) @ cam0[:3, :3]
    u1, u2 = aimed[:3, 0], aimed[:3, 1]

    rolls = (1.0, -1.0, 0.5, -0.5, 0.0)
    jitters = (0.0, 1.0, -1.0)
    poses = []
    for k in range(count):
        az = k * GOLDEN_ANGLE
        axis = np.cos(az) * u1 + np.sin(az) * u2
        tilt = np.radians(max_tilt_deg if k % 2 == 0 else max_tilt_deg / 2.0)
        roll = np.radians(max_roll_deg) * rolls[k % len(rolls)]
        distance = max(min_distance_m, d0 + distance_jitter_m * jitters[k % len(jitters)])
        while tilt >= np.radians(5.0):
            tilted = _rot(axis, tilt)
            direction = tilted @ view0
            rotation = _rot(direction, roll) @ tilted @ aimed
            camera = marker_position - distance * direction
            flange = _flange(rotation, camera, x_guess)
            cam = np.eye(4)
            cam[:3, :3], cam[:3, 3] = rotation, camera
            if limits.violation(flange, anchor, camera) is None and (
                    view is None or in_image(cam, corners_base, view)):
                poses.append(flange)
                break
            tilt *= 0.75
    return poses
