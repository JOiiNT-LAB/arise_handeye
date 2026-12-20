# Changelog

## Unreleased (arise-v2)

- Repository renamed `handeye_ros2` → `arise_handeye` (the old URL redirects), package renamed
  `hand_eye_calibration_ros2` → `arise_handeye`. Node, service and topic names as in 0.2.0 below.
- Licensed Apache-2.0 (LICENSE, CONTRIBUTING.md, headers in the Python sources), like the other ARISE modules.
- Automatic calibration and the 0.2.0 changes below, from the v1 branch `auto-calibration`.
- Manual mode without commands: holding the arm still on a new view (turned at least
  `min_view_change_deg` from every capture) captures by itself; from `target_poses` captures on
  it solves, saves and shows PASS/FAIL. Status on the camera view in RViz, which both modes now
  publish on `/hand_eye/view` (captured poses on `/hand_eye/captured_poses`). The services stay.
  `max_spread_mm` is now a parameter of both nodes.
- `auto_calibrator`: round 1 turns the flange in place by an angle that keeps the marker in the
  image, so it no longer needs a right camera estimate (on the real FR3 the marker was lost at
  every pose). Every round-2 pose keeps the whole marker `image_margin_px` inside the image
  (`camera_info` + `marker_size`). After a search the rounds start from the pose that sees the
  marker; the safety box stays around the start pose.

## 0.2.0 (branch auto-calibration, on v1)

- New `auto_calibrator` node: finds the ArUco marker (looks around if it is not in view), moves
  the arm around it inside a safety box, captures, solves and reports PASS/FAIL on the marker
  spread. `dry_run` shows the planned poses without moving. Never installs, never publishes TF.
  `rviz:=true` opens a view of the run (planned and captured poses, camera image with status).
  Two rounds: small moves first, whose rough result aims the full-size poses (tolerates a
  camera moved since the last calibration). The run stops if the arm controller does not answer.
- Solver: least-squares refinement after Tsai-Lenz, outlier captures dropped, marker spread
  reported with every result.
- Manual node: services are `std_srvs/Trigger` (were `Empty`) and answer with what happened; new
  `/calibration_reset`; marker topic is a parameter (`marker_pose_topic`); node renamed
  `hand_eye_calibrator`; all messages in English.
- The result is written only to `results_dir` (no more copy in the package share directory).
- Code split into `solver`, `pose_planner`, `quality`, `transforms`; launch file
  `hand_eye.launch.py` with one config per robot (`fr3_real`, `fr3`, `ur10e`).
- `package.xml`/`setup.py`: dependencies declared, Apache-2.0 license, description.

## v1.0.0 (2026-12-19)

The package as it is in ARISE v1 (`main`, tag `v1.0.0`), still named `hand_eye_calibration_ros2`.

- Eye-in-hand calibration (Tsai-Lenz, AX=XB) from end-effector poses (`/fk_pose`) and ArUco marker poses.
- Captures refused while the arm is moving (position and rotation) or with a stale marker detection;
  calibration refused when the rotations are almost all about one axis.
- Result written to YAML, attached to the camera's root frame; on `/tf_static` only with `publish_tf:=true`.
