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
Hand-eye solver for an eye-in-hand camera (no ROS needed).

Frames: G = base -> end effector (from the robot), M = camera -> marker (from the ArUco
detector), X = end effector -> camera (the unknown). The marker is fixed, so for every
capture i the marker in the base frame G_i @ X @ M_i is the same.

- `tsai_lenz(G, M)`: closed-form AX = XB solution, needs no initial guess.
- `refine(G, M, X0)`: least squares on "the marker does not move", started from X0. Under
  detection noise it is more accurate than Tsai-Lenz, which weighs every pair equally.
- `marker_spread(G, X, M)`: how much the marker moves in the base frame with X: the
  quality measure (same criterion as arise_arm_controller's evaluate_hand_eye).
"""

import math

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

MIN_POSES = 3

# Smallest/largest singular value of the translation system. Rotations all about (nearly)
# one axis leave the translation along it unobservable: lstsq still answers, ~11 cm off in a
# synthetic test, and it was logged as a success. Varied poses give 0.5 and more.
MIN_ROTATION_SPREAD = 0.2


class CalibrationError(ValueError):
    """The captures cannot give a trustworthy calibration; the message says what to do."""


def skew(v):
    """Return the skew-symmetric matrix of a 3-vector: its product is the cross product."""
    v = np.asarray(v, dtype=float)
    if v.size != 3:
        raise ValueError('skew() needs a 3-element vector')
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


def modified_rodrigues_vector(R):
    """
    2*sin(theta/2)*axis, the vector the Tsai-Lenz rotation equation is written in.

    Not scipy's rotation vector theta*axis: the two agree for small angles and drift apart
    for large ones (at 180 deg it is 2 instead of pi), which would bias the translation
    exactly when the wide rotations that make the problem well conditioned are used.
    """
    rotvec = Rotation.from_matrix(R).as_rotvec()
    theta = np.linalg.norm(rotvec)
    if theta < 1e-8:
        return rotvec
    return 2.0 * np.sin(theta / 2.0) * rotvec / theta


def _pairs(robot_poses, marker_poses):
    n = len(robot_poses)
    for i in range(n):
        for j in range(i + 1, n):
            # A_ij = inv(G_i) @ G_j pairs with B_ij = M_i @ inv(M_j) (not inv(M_i) @ M_j)
            yield (np.linalg.inv(robot_poses[i]) @ robot_poses[j],
                   marker_poses[i] @ np.linalg.inv(marker_poses[j]))


def tsai_lenz(robot_poses, marker_poses):
    """
    Closed-form X (end effector -> camera) from G (base -> ee) and M (camera -> marker).

    Raises CalibrationError with fewer than MIN_POSES captures or when the rotations are
    almost all about one axis (the offset along it cannot be measured).
    """
    if len(robot_poses) != len(marker_poses):
        raise ValueError('robot_poses and marker_poses must have the same length')
    if len(robot_poses) < MIN_POSES:
        raise CalibrationError(
            f'{len(robot_poses)} captures, at least {MIN_POSES} are needed')

    pairs = list(_pairs(robot_poses, marker_poses))

    # Rotation. From quaternions, R_a @ R_x = R_x @ R_b gives
    # skew(Pa + Pb) @ Px = 2*cos(theta_x/2) * (Pb - Pa) with Px = 2*sin(theta_x/2)*axis;
    # dividing by cos(theta_x/2) the unknown becomes Px' = 2*tan(theta_x/2)*axis and the
    # equation is linear: skew(Pa + Pb) @ Px' = 2 * (Pb - Pa).
    rows, rhs = [], []
    for a, b in pairs:
        pa = modified_rodrigues_vector(a[:3, :3])
        pb = modified_rodrigues_vector(b[:3, :3])
        rows.append(skew(pa + pb))
        rhs.append(2.0 * (pb - pa))
    px_prime, *_ = np.linalg.lstsq(np.vstack(rows), np.concatenate(rhs), rcond=None)
    norm = np.linalg.norm(px_prime)
    if norm < 1e-8:
        rotvec = px_prime
    else:  # |Px'| = 2*tan(theta/2)  ->  theta = 2*arctan(|Px'|/2)
        rotvec = (2.0 * np.arctan(norm / 2.0) / norm) * px_prime
    r_x = Rotation.from_rotvec(rotvec).as_matrix()

    # Translation: (R_a - I) @ t_x = R_x @ t_b - t_a
    rows, rhs = [], []
    for a, b in pairs:
        rows.append(a[:3, :3] - np.eye(3))
        rhs.append(r_x @ b[:3, 3] - a[:3, 3])
    a_trans = np.vstack(rows)
    s = np.linalg.svd(a_trans, compute_uv=False)
    if s[-1] < MIN_ROTATION_SPREAD * s[0]:
        raise CalibrationError(
            f'poses too similar: the rotations are almost all about one axis (index '
            f'{s[-1] / s[0]:.2f} < {MIN_ROTATION_SPREAD}). Add poses rotated about other axes '
            f'too (tilt the wrist, do not only turn the last joint).')
    t_x, *_ = np.linalg.lstsq(a_trans, np.concatenate(rhs), rcond=None)

    x = np.eye(4)
    x[:3, :3] = r_x
    x[:3, 3] = t_x
    return x


def marker_in_base(robot_poses, x, marker_poses):
    """Marker pose (n x 4 x 4) in the base frame for the calibration X."""
    return np.einsum('nij,jk,nkl->nil', np.asarray(robot_poses), x, np.asarray(marker_poses))


def marker_spread(robot_poses, x, marker_poses):
    """
    How much the (fixed) marker moves in the base frame with X.

    Returns (max-min per axis in mm as a 3-array, RMS distance from the mean in mm,
    distance of each capture from the median position in mm).
    """
    points = marker_in_base(robot_poses, x, marker_poses)[:, :3, 3]
    spread = (points.max(axis=0) - points.min(axis=0)) * 1000.0
    rms = math.sqrt(((points - points.mean(axis=0)) ** 2).sum(axis=1).mean()) * 1000.0
    per_capture = np.linalg.norm(points - np.median(points, axis=0), axis=1) * 1000.0
    return spread, rms, per_capture


def _params_to_x(p):
    x = np.eye(4)
    x[:3, :3] = Rotation.from_rotvec(p[:3]).as_matrix()
    x[:3, 3] = p[3:]
    return x


def _residual(p, g, m):
    points = marker_in_base(g, _params_to_x(p), m)[:, :3, 3]
    return (points - points.mean(axis=0)).ravel()


def refine(robot_poses, marker_poses, x0):
    """X that keeps the marker most still, by robust least squares started from x0."""
    g, m = np.asarray(robot_poses), np.asarray(marker_poses)
    p0 = np.concatenate([Rotation.from_matrix(x0[:3, :3]).as_rotvec(), x0[:3, 3]])
    result = least_squares(_residual, p0, args=(g, m), loss='soft_l1', f_scale=0.005,
                           max_nfev=20000)
    return _params_to_x(result.x)


def outliers(per_capture_mm, min_mm=3.0, factor=3.0, max_fraction=0.2):
    """
    Find the captures far from the others (marker distance from the median position).

    A capture is an outlier when it is above both `min_mm` and `factor` times the median
    distance; at most `max_fraction` of the captures, the worst first, are dropped.
    """
    d = np.asarray(per_capture_mm, dtype=float)
    limit = max(min_mm, factor * float(np.median(d)))
    worst_first = [int(i) for i in np.argsort(-d) if d[i] > limit]
    return sorted(worst_first[:int(max_fraction * len(d))])


def solve(robot_poses, marker_poses, drop_outliers=True):
    """
    Full solution: Tsai-Lenz, then refine, then (optionally) drop outliers and solve again.

    Returns (X, info) where info has 'spread_mm', 'rms_mm', 'per_capture_mm' (for the
    captures kept) and 'dropped' (indices into the input lists).
    """
    g, m = list(robot_poses), list(marker_poses)
    x = refine(g, m, tsai_lenz(g, m))
    dropped = []
    if drop_outliers:
        dropped = outliers(marker_spread(g, x, m)[2])
        if dropped and len(g) - len(dropped) >= MIN_POSES:
            keep = [i for i in range(len(g)) if i not in dropped]
            g, m = [g[i] for i in keep], [m[i] for i in keep]
            x = refine(g, m, tsai_lenz(g, m))
        else:
            dropped = []
    spread, rms, per_capture = marker_spread(g, x, m)
    return x, {'spread_mm': spread, 'rms_mm': rms, 'per_capture_mm': per_capture,
               'dropped': dropped}
