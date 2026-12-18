# Changelog

## 0.2.0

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
