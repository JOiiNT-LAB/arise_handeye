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


"""Hand-eye solver on synthetic captures: a known camera mount must come back out."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from arise_handeye.hand_eye_calibration_node import hand_eye_calibration


def _tf(rotation, translation):
    m = np.eye(4)
    m[:3, :3] = rotation.as_matrix()
    m[:3, 3] = translation
    return m


X = _tf(Rotation.from_quat([0.658, -0.284, 0.6375, 0.282]), [0.022, -0.064, 0.037])  # ee -> cam
BASE_MARKER = _tf(Rotation.from_euler('x', 180, degrees=True), [0.5, 0.1, 0.0])
DOWN = Rotation.from_euler('x', 180, degrees=True)


def _captures(flange_rotations, rng, noise=False):
    """Robot poses G (base -> ee) and the marker poses M (cam -> marker) they would see."""
    robot = [_tf(r, [0.4, 0.0, 0.4] + rng.normal(size=3) * 0.05) for r in flange_rotations]
    marker = [np.linalg.inv(X) @ np.linalg.inv(g) @ BASE_MARKER for g in robot]
    if noise:  # 1 mm / 0.2 deg on the marker detection
        marker = [m @ _tf(Rotation.from_rotvec(rng.normal(size=3) * np.deg2rad(0.2)),
                          rng.normal(size=3) * 0.001) for m in marker]
    return robot, marker


def _varied(rng, n=8):
    return [Rotation.from_rotvec(rng.normal(size=3) * 0.4) * DOWN for _ in range(n)]


def test_recovers_the_mount_exactly_without_noise():
    rng = np.random.default_rng(0)
    estimate = hand_eye_calibration(*_captures(_varied(rng), rng))
    np.testing.assert_allclose(estimate, X, atol=1e-9)


def test_stays_within_a_few_millimetres_with_detection_noise():
    rng = np.random.default_rng(1)
    estimate = hand_eye_calibration(*_captures(_varied(rng, 12), rng, noise=True))
    assert np.linalg.norm(estimate[:3, 3] - X[:3, 3]) < 0.005
    angle = (Rotation.from_matrix(estimate[:3, :3]) * Rotation.from_matrix(X[:3, :3]).inv())
    assert np.rad2deg(angle.magnitude()) < 1.0  # Tsai-Lenz under noise: ~0.5 deg here


def test_rotations_about_one_axis_only_are_refused():
    # turning only J7: the translation along that axis cannot be measured (was ~11 cm off)
    rng = np.random.default_rng(2)
    wrist_only = [DOWN * Rotation.from_euler('z', a, degrees=True)
                  for a in (-40, -15, 0, 20, 45, 70)]
    with pytest.raises(ValueError, match='stesso asse'):
        hand_eye_calibration(*_captures(wrist_only, rng))
