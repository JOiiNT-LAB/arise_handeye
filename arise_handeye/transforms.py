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
"""4x4 matrices <-> ROS messages, and small rotation helpers."""

import numpy as np
from geometry_msgs.msg import Pose, TransformStamped
from scipy.spatial.transform import Rotation


def matrix(translation, quaternion_xyzw):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat(quaternion_xyzw).as_matrix()
    m[:3, 3] = translation
    return m


def pose_to_matrix(pose):
    """geometry_msgs/Pose -> 4x4."""
    p, q = pose.position, pose.orientation
    return matrix([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def transform_to_matrix(transform):
    """geometry_msgs/Transform -> 4x4."""
    t, q = transform.translation, transform.rotation
    return matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])


def matrix_to_pose(m):
    """4x4 -> geometry_msgs/Pose."""
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in m[:3, 3])
    q = Rotation.from_matrix(m[:3, :3]).as_quat()
    (pose.orientation.x, pose.orientation.y,
     pose.orientation.z, pose.orientation.w) = (float(v) for v in q)
    return pose


def matrix_to_transform_stamped(m, stamp, frame_id, child_frame_id):
    """4x4 -> geometry_msgs/TransformStamped."""
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = frame_id
    t.child_frame_id = child_frame_id
    pose = matrix_to_pose(m)
    t.transform.translation.x = pose.position.x
    t.transform.translation.y = pose.position.y
    t.transform.translation.z = pose.position.z
    t.transform.rotation = pose.orientation
    return t


def rotation_angle_deg(a, b):
    """Angle between the rotation parts of two 4x4 (or 3x3) matrices, in degrees."""
    r = Rotation.from_matrix(np.asarray(a)[:3, :3]).inv() * Rotation.from_matrix(
        np.asarray(b)[:3, :3])
    return float(np.degrees(r.magnitude()))


def average_poses(matrices):
    """Mean of several close poses: mean translation, chordal mean of the rotations."""
    ms = np.asarray(matrices)
    out = np.eye(4)
    out[:3, 3] = ms[:, :3, 3].mean(axis=0)
    out[:3, :3] = Rotation.from_matrix(ms[:, :3, :3]).mean().as_matrix()
    return out
