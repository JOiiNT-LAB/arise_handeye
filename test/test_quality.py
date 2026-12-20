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
"""A view counts as new only if the flange is turned enough from every capture."""

import numpy as np
from scipy.spatial.transform import Rotation

from arise_handeye.quality import is_new_view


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
