# hand_eye_calibration_ros2 (Python module)

## Overview
Python module holding the Hand-Eye (AX=XB, Tsai-Lenz style) solver and the ROS 2 node that wraps it. The node collects pairs of (end-effector pose, ArUco marker pose), solves for the fixed end-effector -> camera transform, and saves it to YAML (optionally also publishing it on `/tf_static`).

## Interface
- Console entry point `hand_eye_calibration_node` -> `main` [hand_eye_calibration_node.py:main] (declared in `../setup.py`).
- Node `HandEyeCalibratorNode`, ROS node name `hand_eye_calibrator_python` [hand_eye_calibration_node.py:HandEyeCalibratorNode].
- Subscriptions (both `geometry_msgs/PoseStamped`, depth 10):
  - `robot_pose_topic` parameter, default `/fk_pose` [hand_eye_calibration_node.py:HandEyeCalibratorNode.__init__].
  - `/aruco_single/pose` (hard-coded) [hand_eye_calibration_node.py:HandEyeCalibratorNode.__init__].
- Services (`std_srvs/srv/Empty`): `/calibration_take_pose` [hand_eye_calibration_node.py:take_pose_callback], `/calibrate` [hand_eye_calibration_node.py:calibrate_callback].
- Parameters [hand_eye_calibration_node.py:HandEyeCalibratorNode.__init__]: `camera_root_frame` (`camera_link`), `publish_tf` (`False`), `robot_pose_topic` (`/fk_pose`), `ee_frame_id` (`tool0`), `require_still` (`True`), `still_window_s` (`1.0`), `still_tolerance_m` (`0.0015`), `still_tolerance_deg` (`0.3`), `marker_max_age_s` (`0.5`).
- Module functions:
  - `hand_eye_calibration(robot_poses, marker_poses)` -> 4x4 `T_ee^camera` (or `None` if fewer than 3 poses) [hand_eye_calibration_node.py:hand_eye_calibration].
  - `modified_rodrigues_vector(R)`, `skew(v)` [hand_eye_calibration_node.py:modified_rodrigues_vector, skew].
  - `pose_to_matrix`, `transform_to_matrix`, `matrix_to_transform_stamped` [hand_eye_calibration_node.py].
  - `save_calibration_to_yaml(transform_stamped, node)` [hand_eye_calibration_node.py:save_calibration_to_yaml].
- Constant `MIN_ROTATION_SPREAD = 0.2` [hand_eye_calibration_node.py:MIN_ROTATION_SPREAD].

## Invariants
- At least 3 poses are required: `/calibrate` logs an error and returns if fewer are captured [hand_eye_calibration_node.py:calibrate_callback]; the solver returns `None` for `M < 3` [hand_eye_calibration_node.py:hand_eye_calibration].
- `robot_poses` are `T_base^ee`, `marker_poses` are `T_camera^marker`; the pairing uses `A_ij = inv(G_i) @ G_j` and `B_ij = M_i @ inv(M_j)` [hand_eye_calibration_node.py:hand_eye_calibration].
- The rotation step uses the modified Rodrigues vector `2*sin(theta/2)*axis`, not the raw rotation vector [hand_eye_calibration_node.py:modified_rodrigues_vector].
- The solver raises `ValueError` when the smallest/largest singular value ratio of the translation system is below `MIN_ROTATION_SPREAD`; `calibrate_callback` catches it and logs `Calibrazione rifiutata` without saving or publishing [hand_eye_calibration_node.py:hand_eye_calibration, calibrate_callback].
- Captured poses are never cleared by `/calibrate`; they accumulate for the node's lifetime [hand_eye_calibration_node.py:HandEyeCalibratorNode.robot_poses_mat, calibrate_callback].
- Capture requires both topics to have published at least once [hand_eye_calibration_node.py:take_pose_callback]. With `require_still=True` it is also refused when the marker is older than `marker_max_age_s`, fewer than 5 arm poses were received within `still_window_s`, or arm translation / rotation within the window exceeds `still_tolerance_m` / `still_tolerance_deg` [hand_eye_calibration_node.py:_capture_blocked_reason].
- Robot and marker poses are paired by latest-message, not by timestamp [hand_eye_calibration_node.py:take_pose_callback].
- The result is expressed against `ee_frame_id`. If the marker frame differs from `camera_root_frame`, the result is corrected by the TF lookup `camera_root_frame -> marker frame` and the child frame becomes `camera_root_frame`; if the lookup fails it falls back to the marker frame with a warning [hand_eye_calibration_node.py:calibrate_callback].
- `/tf_static` is published only when `publish_tf` is true [hand_eye_calibration_node.py:calibrate_callback].
- The package name used to find the share directory is hard-coded as `hand_eye_calibration_ros2` [hand_eye_calibration_node.py:save_calibration_to_yaml].
- Log messages are mostly Italian, with the "still turning" capture message in English [hand_eye_calibration_node.py].

## Side Effects
- Writes YAML (`parent_frame_id`, `child_frame_id`, `translation`, `rotation`) to `<package share>/config/hand_eye_calibration_pkg_share.yaml` (creates `config/`) [hand_eye_calibration_node.py:save_calibration_to_yaml].
- Writes the same YAML to `~/ros2_ws/calibration_results/hand_eye_calibration_ws_results.yaml` (creates the directory; workspace path hard-coded as `~/ros2_ws`) [hand_eye_calibration_node.py:save_calibration_to_yaml]. Write failures are logged as errors, not raised.
- Publishes a static TF on `/tf_static` via `StaticTransformBroadcaster` when `publish_tf` is true [hand_eye_calibration_node.py:calibrate_callback].
- Listens to `/tf` / `/tf_static` through a `TransformListener` for the camera-root lookup [hand_eye_calibration_node.py:HandEyeCalibratorNode.__init__].
- Holds in-memory state for the node lifetime: captured pose lists and an end-effector history `deque(maxlen=200)` [hand_eye_calibration_node.py:HandEyeCalibratorNode.__init__].
- `hand_eye_calibration` prints `Servono almeno 3 pose` to stdout when given fewer than 3 poses [hand_eye_calibration_node.py:hand_eye_calibration].

## Verification
- Run: `pytest ../test/test_hand_eye_solver.py` (from the package root; not run here).
