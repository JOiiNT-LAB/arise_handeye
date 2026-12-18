"""
Manual hand-eye calibration: you move the arm, the node captures and solves.

Services (std_srvs/Trigger, the response says what happened):
  /calibration_take_pose  capture the current arm pose + marker pose
  /calibrate              solve with every capture so far and save the result
  /calibration_reset      drop every capture and start again

For the automatic version (the arm moves by itself) see auto_calibrator.py.
"""

import os

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import ConnectivityException, ExtrapolationException, LookupException
from tf2_ros.buffer import Buffer
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros.transform_listener import TransformListener

from hand_eye_calibration_ros2 import solver
from hand_eye_calibration_ros2.quality import CaptureGuard
from hand_eye_calibration_ros2.transforms import (
    matrix_to_transform_stamped, pose_to_matrix, transform_to_matrix)

RESULT_FILE = 'hand_eye_calibration_ws_results.yaml'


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

        self.robot_poses, self.marker_poses = [], []
        self.latest_robot = self.latest_marker = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = StaticTransformBroadcaster(self)

        p = self.get_parameter
        self.create_subscription(PoseStamped, p('robot_pose_topic').value, self._on_robot, 10)
        self.create_subscription(PoseStamped, p('marker_pose_topic').value, self._on_marker, 10)
        self.create_service(Trigger, '/calibration_take_pose', self._take_pose)
        self.create_service(Trigger, '/calibrate', self._calibrate)
        self.create_service(Trigger, '/calibration_reset', self._reset)
        self.get_logger().info(
            'Manual hand-eye calibration ready: /calibration_take_pose, /calibrate, '
            '/calibration_reset (std_srvs/Trigger)')

    def _on_robot(self, msg):
        self.latest_robot = msg
        o = msg.pose.orientation
        self.guard.add_arm_pose([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z],
                                [o.x, o.y, o.z, o.w])

    def _on_marker(self, msg):
        self.latest_marker = msg
        self.guard.add_marker()

    def _answer(self, response, ok, message):
        # rclpy refuses two severities from one call site, hence two calls
        if ok:
            self.get_logger().info(message)
        else:
            self.get_logger().warn(message)
        response.success, response.message = ok, message
        return response

    def _take_pose(self, request, response):
        if self.latest_robot is None or self.latest_marker is None:
            return self._answer(response, False,
                                'No arm pose or no marker pose received yet: check that the '
                                'arm controller and the ArUco detector are running')
        blocked = self.guard.blocked_reason() if self.get_parameter('require_still').value \
            else None
        if blocked:
            return self._answer(response, False, f'Capture refused: {blocked} '
                                f'(valid captures so far: {len(self.robot_poses)})')
        self.robot_poses.append(pose_to_matrix(self.latest_robot.pose))
        self.marker_poses.append(pose_to_matrix(self.latest_marker.pose))
        n = len(self.robot_poses)
        return self._answer(response, True, f'Capture {n} taken'
                            + ('' if n >= solver.MIN_POSES else
                               f' ({solver.MIN_POSES - n} more needed before /calibrate)'))

    def _reset(self, request, response):
        n = len(self.robot_poses)
        self.robot_poses, self.marker_poses = [], []
        return self._answer(response, True, f'{n} captures dropped')

    def _calibrate(self, request, response):
        try:
            x, info = solver.solve(self.robot_poses, self.marker_poses)
        except solver.CalibrationError as e:
            return self._answer(response, False, f'Calibration refused: {e}')
        matrix, child = to_camera_root(self, x, self.latest_marker.header.frame_id,
                                       self.tf_buffer)
        ts = matrix_to_transform_stamped(matrix, self.get_clock().now().to_msg(),
                                         self.get_parameter('ee_frame_id').value, child)
        path = save_result(self, ts)
        published = ''
        if self.get_parameter('publish_tf').value:
            self.tf_broadcaster.sendTransform(ts)
            published = ', published on /tf_static'
        self.get_logger().info(f'end effector -> camera optical frame:\n{x}')
        return self._answer(response, True,
                            f'Calibrated with {len(self.robot_poses)} captures: '
                            f'{quality_text(info)}. Saved to {path}{published}. Captures are '
                            f'kept: add more and call /calibrate again, or /calibration_reset')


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
