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
Automatic hand-eye calibration: the arm finds the ArUco marker and calibrates by itself.

Start from a safe pose near the marker and call /auto_calibrate (std_srvs/Trigger), or
launch with start_on_launch:=true. The node:
  1. looks around (tilting the camera in place) if the marker is not in view;
  2. round 1: small turns of the flange in place (no camera estimate needed, so start
     with the marker near the image centre); round 2: camera poses on a cap around the
     marker aimed with the round 1 result. All inside a safety box around the start pose
     (max_offset_m, max_rotation_deg, min_z_m);
  3. moves to each one, waits for the arm to be still, averages a few detections, captures;
  4. goes back to the start pose, solves, saves the result and says if it passes
     (marker spread <= max_spread_mm). It never installs and never publishes TF.
/auto_calibrate_stop stops it between poses and cancels the current motion. With
dry_run:=true nothing moves: the planned flange poses are published on ~/planned_poses.

Talks to the arm only through ROS interfaces: PoseStamped on target_pose_topic, Bool on
ik_result_topic when the motion is done (arise_arm_controller's ik_trajectory_node).
"""

import threading
import time
from datetime import datetime

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy._rclpy_pybind11 import RCLError
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from arise_handeye import pose_planner, solver
from arise_handeye.calibration_node import (
    CAPTURED_TOPIC, VIEW_TOPIC, declare_common_parameters, draw_status, publish_poses,
    quality_text, save_result, to_camera_root)
from arise_handeye.transforms import (
    average_poses, matrix, matrix_to_pose, matrix_to_transform_stamped, pose_to_matrix,
    transform_to_matrix)


class Stopped(Exception):
    pass


class AutoCalibrator(Node):
    def __init__(self):
        super().__init__('hand_eye_auto_calibrator')
        self.guard = declare_common_parameters(self)
        params = {
            'robot': '',                       # profile name, only for the install hint
            'camera_optical_frame': 'camera_color_optical_frame',
            # ee -> optical frame [x y z qx qy qz qw], used when TF has no camera yet
            'initial_guess': [0.0],
            'target_pose_topic': '/target_cartesian_pose',
            'ik_result_topic': '/ik_action_result',
            'ik_reason_topic': '/ik_action_result_reason',
            'ik_cancel_topic': '/ik_cancel',
            # intrinsics + marker side: every pose keeps the whole marker image_margin_px inside
            'camera_info_topic': '/camera/camera/color/camera_info',
            'marker_size': 0.15,
            'image_margin_px': 40,
            # boxes the marker must stay out of, e.g. the gripper fingers: flat list of
            # [u_min v_min u_max v_max] in px, 4 numbers per box; anything else: none
            'image_exclude': [0],
            'num_poses': 15,
            'max_tilt_deg': 30.0,
            'max_roll_deg': 45.0,
            'distance_jitter_m': 0.05,
            'search_tilt_deg': 25.0,
            'max_offset_m': 0.15,
            'max_rotation_deg': 50.0,
            'min_z_m': 0.10,
            # [x_min x_max y_min y_max z_min z_max] in the base frame for flange and camera;
            # anything else than 6 numbers: no box
            'workspace': [0.0],
            'samples_per_pose': 5,
            'move_timeout_s': 30.0,
            'settle_timeout_s': 8.0,
            'dry_run': False,
            'start_on_launch': False,
        }
        for name, default in params.items():
            self.declare_parameter(name, default)

        self.latest_robot = self.latest_marker = self.camera_info = None
        self._marker_count = 0
        self._ik_done = threading.Event()
        self._ik_ok, self._ik_reason = False, ''
        self._stop = threading.Event()
        self._worker = None
        self._last_status = ('', False)

        cb = ReentrantCallbackGroup()
        p = self.get_parameter
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseStamped, p('robot_pose_topic').value, self._on_robot, 10,
                                 callback_group=cb)
        self.create_subscription(PoseStamped, p('marker_pose_topic').value, self._on_marker, 10,
                                 callback_group=cb)
        self.create_subscription(CameraInfo, p('camera_info_topic').value,
                                 lambda m: setattr(self, 'camera_info', m), 1, callback_group=cb)
        self.create_subscription(Bool, p('ik_result_topic').value, self._on_ik, 10,
                                 callback_group=cb)
        self.create_subscription(String, p('ik_reason_topic').value, self._on_reason, 10,
                                 callback_group=cb)
        self.target_pub = self.create_publisher(PoseStamped, p('target_pose_topic').value, 10)
        self.cancel_pub = self.create_publisher(Empty, p('ik_cancel_topic').value, 10)
        self.status_pub = self.create_publisher(String, '~/status', latched)
        self.plan_pub = self.create_publisher(PoseArray, '~/planned_poses', latched)
        # for the RViz view (rviz/auto_calibration.rviz): poses done so far, camera + status
        self.captured_pub = self.create_publisher(PoseArray, CAPTURED_TOPIC, latched)
        self.view_pub = self.create_publisher(Image, VIEW_TOPIC, 1)
        self.create_subscription(Image, p('camera_view_topic').value, self._on_view, 1,
                                 callback_group=cb)
        self.create_service(Trigger, '/auto_calibrate', self._start, callback_group=cb)
        self.create_service(Trigger, '/auto_calibrate_stop', self._stop_srv, callback_group=cb)

        self._say('ready: call /auto_calibrate with the arm at a safe pose near the marker')
        if p('start_on_launch').value:
            self._launch_timer = self.create_timer(1.0, self._start_once, callback_group=cb)

    # --- inputs -------------------------------------------------------------------------
    def _on_robot(self, msg):
        self.latest_robot = msg
        o = msg.pose.orientation
        self.guard.add_arm_pose([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z],
                                [o.x, o.y, o.z, o.w])

    def _on_marker(self, msg):
        self.latest_marker = msg
        self._marker_count += 1
        self.guard.add_marker()

    def _on_reason(self, msg):
        self._ik_reason = msg.data

    def _on_ik(self, msg):
        self._ik_ok = msg.data
        self._ik_done.set()

    # --- services -----------------------------------------------------------------------
    def _start_once(self):
        if self.latest_robot is None or self.guard.arm_moving_reason():
            return  # wait until the arm pose stream is up and the arm is still
        self._launch_timer.cancel()
        self._start(Trigger.Request(), Trigger.Response())

    def _start(self, request, response):
        if self._worker and self._worker.is_alive():
            response.success, response.message = False, 'already running'
            return response
        self._stop.clear()
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()
        response.success = True
        response.message = ('started: follow it with '
                            'ros2 topic echo /hand_eye_auto_calibrator/status')
        return response

    def _stop_srv(self, request, response):
        running = bool(self._worker and self._worker.is_alive())
        self._stop.set()
        self.cancel_pub.publish(Empty())
        response.success, response.message = running, 'stopping' if running else 'not running'
        return response

    # --- helpers ------------------------------------------------------------------------
    def _say(self, text, warn=False):
        # rclpy refuses two severities from one call site, hence two calls
        if warn:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)
        self.status_pub.publish(String(data=text))
        self._last_status = (text.split('. Saved')[0], warn)  # file paths: terminal only

    def _on_view(self, msg):
        """Write the latest status on the camera image and republish it."""
        out = draw_status(msg, *self._last_status) \
            if self.view_pub.get_subscription_count() else None
        if out is not None:
            self.view_pub.publish(out)

    def _check_stop(self):
        if self._stop.is_set():
            raise Stopped()

    def _flange(self):
        return pose_to_matrix(self.latest_robot.pose)

    def _move(self, flange):
        """Send one flange pose and wait until the arm is still there. Returns error or None."""
        self._check_stop()
        msg = PoseStamped()
        msg.header.frame_id = self.latest_robot.header.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose = matrix_to_pose(flange)
        self._ik_done.clear()
        self._ik_reason = ''
        self.target_pub.publish(msg)
        if not self._ik_done.wait(self.get_parameter('move_timeout_s').value):
            self.cancel_pub.publish(Empty())
            # stop the whole run: a goal accepted late could still start after the next one
            self._stop.set()
            raise RuntimeError('no result from the arm controller in time: is teach mode off '
                               '(the trajectory controller is inactive while it is on)?')
        self._check_stop()
        if not self._ik_ok:
            return self._ik_reason or 'motion failed'
        return self._wait_still()

    def _wait_still(self):
        """None once the arm is still, else why not (the marker is checked by the caller)."""
        deadline = time.monotonic() + self.get_parameter('settle_timeout_s').value
        while time.monotonic() < deadline:
            self._check_stop()
            if self.guard.arm_moving_reason() is None:
                return None
            time.sleep(0.1)
        return f'arm not settled: {self.guard.arm_moving_reason()}'

    def _marker_seen(self, wait_s=1.5):
        start = self._marker_count
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            if self._marker_count - start >= 3:
                return True
            time.sleep(0.05)
        return False

    def _average_marker(self):
        """Average samples_per_pose fresh detections, or None if the marker is lost."""
        n = self.get_parameter('samples_per_pose').value
        samples, last = [], self._marker_count
        deadline = time.monotonic() + 2.0 + n * 0.5
        while len(samples) < n and time.monotonic() < deadline:
            if self._marker_count != last:
                last = self._marker_count
                samples.append(pose_to_matrix(self.latest_marker.pose))
            time.sleep(0.02)
        return average_poses(samples) if len(samples) == n else None

    def _x_guess(self, optical_frame):
        ee = self.get_parameter('ee_frame_id').value
        try:
            # timeout: right after start-up the buffer may not hold the static TFs yet
            tf = self.tf_buffer.lookup_transform(ee, optical_frame, Time(),
                                                 timeout=Duration(seconds=3.0))
            return transform_to_matrix(tf.transform), 'TF'
        except Exception:  # noqa: BLE001 - any TF failure means "use the parameter"
            guess = list(self.get_parameter('initial_guess').value)
            if len(guess) == 7:
                return matrix(guess[:3], guess[3:]), 'initial_guess'
        raise RuntimeError(
            f"no estimate of '{ee}' -> '{optical_frame}': publish the installed calibration "
            f'(start the robot stack with the camera) or set initial_guess [x y z qx qy qz qw]')

    def _publish_poses(self, poses, publisher=None):
        publish_poses(self, publisher or self.plan_pub, self.latest_robot.header.frame_id, poses)

    # --- the calibration ----------------------------------------------------------------
    def _run(self):
        start = None
        try:
            start = self._prepare()
            self._publish_poses([], self.captured_pub)
            result = self._calibrate(start)
            self._say(result, warn=result.startswith('FAIL'))
        except Stopped:
            self._say('stopped on request', warn=True)
        except RuntimeError as e:
            self._say(f'FAIL: {e}', warn=True)
        finally:
            if start is not None and not self._stop.is_set() and \
                    not self.get_parameter('dry_run').value:
                error = self._move(start)
                self._say('back at the start pose' if error is None
                          else f'could not go back to the start pose: {error}', warn=bool(error))

    def _prepare(self):
        p = self.get_parameter
        if self.latest_robot is None:
            raise RuntimeError(f"no arm pose on {p('robot_pose_topic').value}: is the arm "
                               f'controller running?')
        if not p('dry_run').value and self.target_pub.get_subscription_count() == 0:
            raise RuntimeError(f"nobody listens on {p('target_pose_topic').value}: start the "
                               f'arm controller (ik_trajectory_node) first')
        moving = self.guard.arm_moving_reason()
        if moving:
            raise RuntimeError(moving)
        return self._flange()

    def _calibrate(self, start):
        p = self.get_parameter
        box = list(p('workspace').value)
        limits = pose_planner.Limits(p('max_offset_m').value, p('max_rotation_deg').value,
                                     p('min_z_m').value, box if len(box) == 6 else None)
        optical = (self.latest_marker.header.frame_id if self.latest_marker
                   else p('camera_optical_frame').value)
        x_guess, source = self._x_guess(optical)
        outside = limits.violation(start, start, (start @ x_guess)[:3, 3])
        if outside:
            raise RuntimeError(f'the start pose is not allowed ({outside}): move the arm '
                               f'inside the workspace box and retry')
        self._say(f'camera estimate from {source}; safety box: {limits.max_offset_m * 1000:.0f} '
                  f'mm, {limits.max_rotation_deg:.0f} deg around the start pose')

        # 1. find the marker; the rounds are planned around where it is seen, the safety box
        # stays around the start pose
        centre = start
        if not self._marker_seen():
            looks = pose_planner.search_poses(start, x_guess, p('search_tilt_deg').value, limits)
            if p('dry_run').value:
                self._publish_poses(looks)
                return (f'DRY RUN: marker not in view, {len(looks)} search poses on '
                        f'~/planned_poses')
            self._say(f'marker not in view: looking around ({len(looks)} directions)')
            for i, look in enumerate(looks, 1):
                error = self._move(look)
                if error is None and self._marker_seen():
                    self._say(f'marker found at look {i}')
                    centre = look
                    break
            else:
                raise RuntimeError('marker not found: check marker_id/marker_size and that it '
                                   'is within ~1 m in front of the camera, then retry')

        # 2-3. three rounds, each aimed with the solution of all captures so far: small turns
        # of the flange in place (need no camera estimate, keep the marker in view), then
        # small tilts around the marker, then full-size ones.
        deadline = time.monotonic() + 5.0  # right after start-up none may have arrived yet
        while self.camera_info is None and time.monotonic() < deadline:
            time.sleep(0.05)
        info = self.camera_info
        if info is None:
            raise RuntimeError(f"no camera intrinsics on {p('camera_info_topic').value}")
        exclude = list(p('image_exclude').value)
        exclude = np.reshape(exclude, (-1, 4)) if exclude and len(exclude) % 4 == 0 else []
        view = (np.array(info.k).reshape(3, 3), info.width, info.height,
                p('image_margin_px').value, exclude)
        robot_poses, marker_poses, skipped = [], [], []
        x_est, n = x_guess, p('num_poses').value
        rounds = ((0.4, 6), (0.4, max(6, n // 3)), (1.0, n))
        for rnd, (scale, count) in enumerate(rounds, 1):
            if rnd > 1:
                error = self._move(centre)
                if error:
                    raise RuntimeError(f'could not go back to the round centre: {error}')
            seen = self._average_marker()
            if seen is None:
                raise RuntimeError('marker not visible from the round centre')
            marker_base = self._flange() @ x_est @ seen
            corners = np.c_[pose_planner.marker_corners(p('marker_size').value), np.ones(4)]
            if rnd == 1:  # no aiming: works with a wrong camera estimate
                # shortcut: flange -> camera assumed < 5 cm more than the estimate says
                turn = pose_planner.safe_turn_deg((seen @ corners.T).T[:, :3], view,
                                                  np.linalg.norm(x_est[:3, 3]) + 0.05)
                if turn < 2.0:
                    raise RuntimeError(f'the marker fills the image or is near its border or '
                                       f'image_exclude (room for {turn:.1f} deg): centre it in '
                                       f'the free part, or move back so it looks smaller')
                self._say(f'round 1: turns of {min(turn, scale * p("max_tilt_deg").value):.0f}'
                          f' deg keep the marker in the image')
                poses = pose_planner.wiggle_poses(
                    centre, x_est, count, min(turn, scale * p('max_tilt_deg').value),
                    limits=limits, anchor_flange=start)
            else:
                poses = pose_planner.calibration_poses(
                    centre, x_est, marker_base[:3, 3], count, scale * p('max_tilt_deg').value,
                    scale * p('max_roll_deg').value, scale * p('distance_jitter_m').value,
                    limits=limits, anchor_flange=start,
                    corners_base=(marker_base @ corners.T).T[:, :3], view=view)
            self._publish_poses(poses)
            if p('dry_run').value:
                return (f'DRY RUN: {len(poses)} poses of the first (small) round on '
                        f'~/planned_poses; the next rounds are planned from their result')
            if len(poses) < solver.MIN_POSES:
                raise RuntimeError(f'only {len(poses)} poses fit the safety box with the whole '
                                   f'marker in the image: start closer to the marker (but with '
                                   f'room around it in the image) or raise max_offset_m')
            for i, target in enumerate(poses, 1):
                tag = f'round {rnd}, pose {i}/{len(poses)}'
                error = self._move(target)
                marker = None if error else self._average_marker()
                if error or marker is None:
                    skipped.append(f'{tag}: {error or "marker lost"}')
                    self._say(f'{tag} skipped: {error or "marker lost"}', warn=True)
                    continue
                robot_poses.append(self._flange())
                self._publish_poses(robot_poses, self.captured_pub)
                marker_poses.append(marker)
                off = np.degrees(np.arctan2(np.linalg.norm(marker[:2, 3]), marker[2, 3]))
                self._say(f'{tag} captured ({len(robot_poses)} so far), marker {off:.0f} deg '
                          f'from the image centre')
            if rnd < len(rounds):
                try:
                    x_est = solver.solve(robot_poses, marker_poses)[0]
                    self._say(f'round {rnd} solved: aiming round {rnd + 1} with it')
                except solver.CalibrationError as e:
                    self._say(f'round {rnd} not solvable ({e}): round {rnd + 1} aims with the '
                              f'previous estimate', warn=True)

        # 4. solve, save, judge
        try:
            x, info = solver.solve(robot_poses, marker_poses)
        except solver.CalibrationError as e:
            raise RuntimeError(f'{e} ({len(skipped)} poses skipped: {"; ".join(skipped)})')
        mat, child = to_camera_root(self, x, optical, self.tf_buffer)
        ts = matrix_to_transform_stamped(mat, self.get_clock().now().to_msg(),
                                         p('ee_frame_id').value, child)
        path = save_result(self, ts)
        limit = p('max_spread_mm').value
        passed = bool(max(info['spread_mm']) <= limit)
        robot = p('robot').value or '<robot>'
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        report = save_result(self, ts, f'auto_{robot}_{stamp}.yaml', {'report': {
            'passed': passed, 'max_spread_mm': float(limit),
            'spread_mm': [round(float(v), 2) for v in info['spread_mm']],
            'rms_mm': round(float(info['rms_mm']), 2),
            'captures': len(robot_poses), 'dropped_outliers': info['dropped'],
            'skipped': skipped, 'camera_estimate_from': source,
        }})
        verdict = 'PASS' if passed else 'FAIL'
        hint = (f'install with: ros2 run arise_arm_controller install_hand_eye --robot {robot} '
                f'--dry-run, then without --dry-run' if passed else
                'not good enough to install: check the marker is flat and fixed, then retry')
        return (f'{verdict}: {quality_text(info)} (limit {limit:.0f} mm, measured on the '
                f'calibration captures themselves), {len(robot_poses)} captures, '
                f'{len(skipped)} skipped. Saved {path}, report {report}. {hint}')


def main(args=None):
    rclpy.init(args=args)
    node = AutoCalibrator()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass  # Ctrl-C / SIGTERM: the arm stops at the end of its current motion
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
