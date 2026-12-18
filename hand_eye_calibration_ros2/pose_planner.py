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


def calibration_poses(start_flange, x_guess, marker_position, count=15, max_tilt_deg=30.0,
                      max_roll_deg=45.0, distance_jitter_m=0.05, min_distance_m=0.25,
                      limits=None):
    """
    Camera poses on a spherical cap around the marker, all looking at it.

    The viewing direction is tilted away from the current one by up to `max_tilt_deg`
    (directions spread by the golden angle), the camera is rolled about its axis by up to
    `max_roll_deg` and the distance varied by `distance_jitter_m`: rotations about three
    axes, which the solver needs. A pose outside `limits` has its tilt reduced until it
    fits; if it never does it is left out. Returns flange poses.
    """
    limits = limits or Limits()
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
            view = tilted @ view0
            rotation = _rot(view, roll) @ tilted @ aimed
            camera = marker_position - distance * view
            flange = _flange(rotation, camera, x_guess)
            if limits.violation(flange, start_flange, camera) is None:
                poses.append(flange)
                break
            tilt *= 0.75
    return poses
