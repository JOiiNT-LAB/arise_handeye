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
Capture guard: refuse to pair arm and marker poses while that would be unreliable.

The two are paired by latest message, not by timestamp. With the arm at rest that is
fine; while it moves or settles, the marker detection is a few hundred ms old (image
pipeline latency) and the pair is off by centimetres. A few such captures ruin the whole
calibration without any visible error, so a capture is refused unless the arm has been
still for a while and the marker detection is fresh.
"""

import time
from collections import deque

import numpy as np


class CaptureGuard:
    def __init__(self, still_window_s=1.0, still_tolerance_m=0.0015,
                 still_tolerance_deg=0.3, marker_max_age_s=0.5, clock=time.monotonic):
        self.still_window_s = still_window_s
        self.still_tolerance_m = still_tolerance_m
        # Turning the last joint alone barely moves the flange but turns the view a lot:
        # ~0.3 deg shifts a marker 30 cm away by about the same 1.5 mm.
        self.still_tolerance_deg = still_tolerance_deg
        self.marker_max_age_s = marker_max_age_s
        self._clock = clock
        self._arm = deque(maxlen=400)
        self._marker_time = None

    def add_arm_pose(self, position, quaternion_xyzw):
        self._arm.append((self._clock(), np.asarray(position, dtype=float),
                          np.asarray(quaternion_xyzw, dtype=float)))

    def add_marker(self):
        self._marker_time = self._clock()

    def marker_age(self):
        return float('inf') if self._marker_time is None else self._clock() - self._marker_time

    def marker_fresh(self):
        return self.marker_age() <= self.marker_max_age_s

    def blocked_reason(self):
        """Why a capture now would not be reliable, or None if it is fine."""
        age = self.marker_age()
        if age > self.marker_max_age_s:
            when = 'never seen' if age == float('inf') else f'last seen {age:.1f} s ago'
            return (f'marker not visible ({when}, max {self.marker_max_age_s:.1f} s): '
                    f'bring it into the camera view')
        return self.arm_moving_reason()

    def arm_moving_reason(self):
        """Why the arm cannot be called still now, or None if it is."""
        now = self._clock()
        recent = [(p, q) for (t, p, q) in self._arm if now - t <= self.still_window_s]
        if len(recent) < 5:
            return (f'too few arm poses in the last {self.still_window_s:.1f} s: is '
                    f'the end-effector pose topic published? Wait a moment and retry')
        moved = max(float(np.linalg.norm(a - b)) for a, _ in recent for b, _ in recent)
        if moved > self.still_tolerance_m:
            return (f'arm still moving ({moved * 1000:.1f} mm in the last '
                    f'{self.still_window_s:.1f} s, tolerance '
                    f'{self.still_tolerance_m * 1000:.1f} mm): stop it and retry')
        # angle between two unit quaternions: 2 * acos(|q1 . q2|)
        dots = [abs(float(np.dot(a, b))) for _, a in recent for _, b in recent]
        turned = float(np.degrees(2.0 * np.arccos(min(1.0, min(dots)))))
        if turned > self.still_tolerance_deg:
            return (f'arm still turning ({turned:.2f} deg in the last '
                    f'{self.still_window_s:.1f} s, tolerance '
                    f'{self.still_tolerance_deg:.1f} deg): stop it and retry')
        return None


def is_new_view(flange, captured, min_deg):
    """
    Whether `flange` (4x4) is turned at least `min_deg` from every pose in `captured`.

    Returns (new, index of the nearest capture or None). Views that differ only by a
    translation add little: the solver needs rotations about different axes.
    """
    if not captured:
        return True, None
    angles = [np.degrees(np.arccos(np.clip((np.trace(c[:3, :3].T @ flange[:3, :3]) - 1) / 2,
                                           -1.0, 1.0))) for c in captured]
    nearest = int(np.argmin(angles))
    return bool(angles[nearest] >= min_deg), nearest
