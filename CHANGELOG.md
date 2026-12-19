# Changelog

## Unreleased (arise-v2)

- Repository renamed `handeye_ros2` → `arise_handeye` (the old URL redirects), package renamed
  `hand_eye_calibration_ros2` → `arise_handeye`. Node, service and topic names are unchanged
  (`hand_eye_calibration_node`, `/calibration_take_pose`, `/calibrate`).
- Licensed Apache-2.0 (LICENSE, CONTRIBUTING.md, headers in the Python sources), like the other ARISE modules.

## v1.0.0 (2026-12-19)

The package as it is in ARISE v1 (`main`, tag `v1.0.0`), still named `hand_eye_calibration_ros2`.

- Eye-in-hand calibration (Tsai-Lenz, AX=XB) from end-effector poses (`/fk_pose`) and ArUco marker poses.
- Captures refused while the arm is moving (position and rotation) or with a stale marker detection;
  calibration refused when the rotations are almost all about one axis.
- Result written to YAML, attached to the camera's root frame; on `/tf_static` only with `publish_tf:=true`.
