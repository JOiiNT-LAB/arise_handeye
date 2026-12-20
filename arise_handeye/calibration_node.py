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
Manual hand-eye calibration: you move the arm, the node captures and solves.

Move the arm by hand (teach mode) and hold it still: with the marker in view and the view
turned at least min_view_change_deg from every capture so far, it is captured by itself.
From target_poses captures on, every capture solves and saves again. The status is written
on the camera image (/hand_eye/view, shown in RViz).

Services (std_srvs/Trigger, optional, the response says what happened):
  /calibration_take_pose  capture now, even a view close to an earlier one
  /calibrate              solve with every capture so far and save the result
  /calibration_reset      drop every capture and start again

For the automatic version (the arm moves by itself) see auto_calibrator.py.
"""

import os
import textwrap
from datetime import datetime

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from tf2_ros import ConnectivityException, ExtrapolationException, LookupException
from tf2_ros.buffer import Buffer
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros.transform_listener import TransformListener

from arise_handeye import solver
from arise_handeye.quality import CaptureGuard, is_new_view
from arise_handeye.transforms import (
    matrix_to_pose, matrix_to_transform_stamped, pose_to_matrix, transform_to_matrix)

RESULT_FILE = 'hand_eye_calibration_ws_results.yaml'
# shared by both nodes, shown by rviz/auto_calibration.rviz
VIEW_TOPIC = '/hand_eye/view'
CAPTURED_TOPIC = '/hand_eye/captured_poses'
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def draw_status(msg, text, warn):
    """Return the camera image `msg` with `text` written on top, or None if not RGB/BGR."""
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(msg.encoding)
    if channels is None:
        return None
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    image = rows[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    image = np.ascontiguousarray(image[:, :, :3])
    green, red = (60, 230, 60), (255, 80, 80)  # RGB
    color = red if warn else green if text.startswith('PASS') else (255, 255, 255)
    if msg.encoding.startswith('bgr'):
        color = color[::-1]
    lines = textwrap.wrap(text, max(20, msg.width // 10))[:5]
    cv2.rectangle(image, (0, 0), (msg.width, 12 + 22 * len(lines)), (0, 0, 0), -1)
    for i, line in enumerate(lines):
        cv2.putText(image, line, (8, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1,
                    cv2.LINE_AA)
    return Image(header=msg.header, height=msg.height, width=msg.width,
                 encoding=msg.encoding[:3] + '8', step=msg.width * 3, data=image.tobytes())


def publish_poses(node, publisher, frame_id, poses):
    msg = PoseArray()
    msg.header.frame_id = frame_id
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.poses = [matrix_to_pose(f) for f in poses]
    publisher.publish(msg)


def declare_common_parameters(node):
    """Parameters shared by the manual and the automatic node."""
    node.declare_parameter('robot_pose_topic', '/fk_pose')
    node.declare_parameter('marker_pose_topic', '/aruco_single/pose')
    node.declare_parameter('ee_frame_id', 'tool0')
    # Root of the camera driver's own TF tree: the result is published against it (see
    # README, "Why camera_root_frame matters").
    node.declare_parameter('camera_root_frame', 'camera_link')
    node.declare_parameter('results_dir', '~/ros2_ws/calibration_results')
    node.declare_parameter('still_window_s', 1.0)
    node.declare_parameter('still_tolerance_m', 0.0015)
    node.declare_parameter('still_tolerance_deg', 0.3)
    node.declare_parameter('marker_max_age_s', 0.5)
    # PASS if the marker, seen from every capture, moves at most this on each axis
    node.declare_parameter('max_spread_mm', 5.0)
    # aruco_single's debug image: republished on /hand_eye/view with the status on it
    node.declare_parameter('camera_view_topic', '/aruco_single/result')
    p = node.get_parameter
    return CaptureGuard(p('still_window_s').value, p('still_tolerance_m').value,
                        p('still_tolerance_deg').value, p('marker_max_age_s').value)


def to_camera_root(node, x_ee_optical, optical_frame, tf_buffer):
    """
    Express X (end effector -> optical frame) against camera_root_frame.

    The optical frame already has a parent from the camera driver (camera_link -> ... ->
    optical): publishing the result straight onto it would give it a second parent and split
    the TF tree. Returns (matrix, child_frame); falls back to the optical frame with a warning
    when the camera's own TF is not available.
    """
    root = node.get_parameter('camera_root_frame').value
    if optical_frame == root:
        return x_ee_optical, optical_frame
    try:
        tf = tf_buffer.lookup_transform(root, optical_frame, Time())
    except (LookupException, ConnectivityException, ExtrapolationException) as e:
        node.get_logger().warn(
            f"No TF '{root}' -> '{optical_frame}' ({e}): the result is given against "
            f"'{optical_frame}'. Start the camera driver and solve again, or that frame "
            f'will have two parents once installed.')
        return x_ee_optical, optical_frame
    return x_ee_optical @ np.linalg.inv(transform_to_matrix(tf.transform)), root


def save_result(node, transform_stamped, name=RESULT_FILE, extra=None):
    """Write the calibration YAML (format read by install_hand_eye). Returns the path."""
    t, q = transform_stamped.transform.translation, transform_stamped.transform.rotation
    data = {
        'parent_frame_id': transform_stamped.header.frame_id,
        'child_frame_id': transform_stamped.child_frame_id,
        'translation': {'x': float(t.x), 'y': float(t.y), 'z': float(t.z)},
        'rotation': {'x': float(q.x), 'y': float(q.y), 'z': float(q.z), 'w': float(q.w)},
    }
    data.update(extra or {})
    folder = os.path.expanduser(node.get_parameter('results_dir').value)
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, name)
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
    return path


def quality_text(info):
    sx, sy, sz = info['spread_mm']
    return (f"marker spread x/y/z {sx:.1f}/{sy:.1f}/{sz:.1f} mm, RMS {info['rms_mm']:.1f} mm"
            + (f", {len(info['dropped'])} outlier captures dropped" if info['dropped'] else ''))


class HandEyeCalibratorNode(Node):
    def __init__(self):
        super().__init__('hand_eye_calibrator')
        self.guard = declare_common_parameters(self)
        # Off by default: a stack that already publishes the installed calibration would have
        # it silently replaced by this unreviewed result in every running node.
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('require_still', True)
        self.declare_parameter('auto_capture', True)
        self.declare_parameter('min_view_change_deg', 10.0)
        self.declare_parameter('target_poses', 15)

        self.robot_poses, self.marker_poses = [], []
        self.latest_robot = self.latest_marker = None
        self._status = ('', False)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = StaticTransformBroadcaster(self)

        p = self.get_parameter
        self.create_subscription(PoseStamped, p('robot_pose_topic').value, self._on_robot, 10)
        self.create_subscription(PoseStamped, p('marker_pose_topic').value, self._on_marker, 10)
        self.create_subscription(Image, p('camera_view_topic').value, self._on_view, 1)
        self.view_pub = self.create_publisher(Image, VIEW_TOPIC, 1)
        self.captured_pub = self.create_publisher(PoseArray, CAPTURED_TOPIC, LATCHED)
        self.create_service(Trigger, '/calibration_take_pose', self._take_pose)
        self.create_service(Trigger, '/calibrate', self._calibrate)
        self.create_service(Trigger, '/calibration_reset', self._reset)
        if p('auto_capture').value:
            self.create_timer(0.2, self._tick)
            self._say('Manual calibration: move the arm so the camera sees the marker, then hold '
                      'it still. Watch the camera view in RViz.')
        else:
            self._say('Manual calibration ready: /calibration_take_pose, /calibrate, '
                      '/calibration_reset (std_srvs/Trigger)')

    def _on_robot(self, msg):
        self.latest_robot = msg
        o = msg.pose.orientation
        self.guard.add_arm_pose([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z],
                                [o.x, o.y, o.z, o.w])

    def _on_marker(self, msg):
        self.latest_marker = msg
        self.guard.add_marker()

    def _on_view(self, msg):
        out = draw_status(msg, *self._status) if self.view_pub.get_subscription_count() else None
        if out is not None:
            self.view_pub.publish(out)

    def _say(self, text, warn=False):
        """Log `text` if it changed and show it on the camera view (file paths: log only)."""
        if (text.split(' Saved to')[0], warn) == self._status:
            return
        # rclpy refuses two severities from one call site, hence two calls
        if warn:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)
        self._status = (text.split(' Saved to')[0], warn)

    def _tick(self):
        """Capture by itself when the arm is still on a new view; solve from target_poses."""
        if self.latest_robot is None:
            return self._say('no arm pose yet on '
                             f"{self.get_parameter('robot_pose_topic').value}", warn=True)
        n, target = len(self.robot_poses), self.get_parameter('target_poses').value
        if not self.guard.marker_fresh():
            return self._say(f'{n}/{target}: marker not visible, point the camera at it')
        if self.guard.arm_moving_reason():
            return self._say(f'{n}/{target}: marker seen, hold still...')
        new, nearest = is_new_view(pose_to_matrix(self.latest_robot.pose), self.robot_poses,
                                   self.get_parameter('min_view_change_deg').value)
        if not new:
            if n >= target and self._status[0].startswith(('PASS', 'FAIL')):
                return  # keep the result on screen until the arm moves to a new view
            return self._say(f'{n}/{target}: same view as capture {nearest + 1}: tilt 20-40 deg '
                             f'around another axis')
        ok, text = self._capture()
        if not ok:
            return self._say(text, warn=True)
        n = len(self.robot_poses)
        if n < target:
            return self._say(f'capture {n}/{target} taken: move to a new view and hold still')
        ok, text = self._solve()
        self._say(text, warn=not ok)

    def _answer(self, response, ok, message):
        self._say(message, warn=not ok)
        response.success, response.message = ok, message
        return response

    def _capture(self):
        if self.latest_robot is None or self.latest_marker is None:
            return False, ('No arm pose or no marker pose received yet: check that the arm '
                           'controller and the ArUco detector are running')
        blocked = self.guard.blocked_reason() if self.get_parameter('require_still').value \
            else None
        if blocked:
            return False, (f'Capture refused: {blocked} '
                           f'(valid captures so far: {len(self.robot_poses)})')
        self.robot_poses.append(pose_to_matrix(self.latest_robot.pose))
        self.marker_poses.append(pose_to_matrix(self.latest_marker.pose))
        publish_poses(self, self.captured_pub, self.latest_robot.header.frame_id,
                      self.robot_poses)
        n = len(self.robot_poses)
        return True, (f'Capture {n} taken' + ('' if n >= solver.MIN_POSES else
                      f' ({solver.MIN_POSES - n} more needed before /calibrate)'))

    def _take_pose(self, request, response):
        return self._answer(response, *self._capture())

    def _reset(self, request, response):
        n = len(self.robot_poses)
        self.robot_poses, self.marker_poses = [], []
        publish_poses(self, self.captured_pub, '', [])
        return self._answer(response, True, f'{n} captures dropped')

    def _solve(self):
        """Solve with every capture, save; returns (passed, text)."""
        try:
            x, info = solver.solve(self.robot_poses, self.marker_poses)
        except solver.CalibrationError as e:
            return False, f'Calibration refused: {e}'
        matrix, child = to_camera_root(self, x, self.latest_marker.header.frame_id,
                                       self.tf_buffer)
        ts = matrix_to_transform_stamped(matrix, self.get_clock().now().to_msg(),
                                         self.get_parameter('ee_frame_id').value, child)
        limit = self.get_parameter('max_spread_mm').value
        passed = bool(max(info['spread_mm']) <= limit)
        # every solve: a report with the raw captures, to find out why a FAIL fails
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        path = save_result(self, ts, f'manual_{stamp}.yaml', {'report': {
            'passed': passed, 'max_spread_mm': float(limit),
            'spread_mm': [round(float(v), 2) for v in info['spread_mm']],
            'rms_mm': round(float(info['rms_mm']), 2),
            'per_capture_mm': [round(float(v), 2) for v in info['per_capture_mm']],
            'dropped_outliers': info['dropped'],
            'robot_poses': [m.round(6).tolist() for m in self.robot_poses],
            'marker_poses': [m.round(6).tolist() for m in self.marker_poses]}})
        published = ''
        if passed:  # a FAIL never replaces the result file
            path = save_result(self, ts)
            if self.get_parameter('publish_tf').value:
                self.tf_broadcaster.sendTransform(ts)
                published = ', published on /tf_static'
        self.get_logger().info(f'end effector -> camera optical frame:\n{x}')
        return passed, (f"{'PASS' if passed else 'FAIL'} with {len(self.robot_poses)} "
                        f'captures: {quality_text(info)}. Add views to improve it.'
                        f' Saved to {path}{published}')

    def _calibrate(self, request, response):
        return self._answer(response, *self._solve())


def main(args=None):
    rclpy.init(args=args)
    node = HandEyeCalibratorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
