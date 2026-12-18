# handeye_ros2

Calibrates a camera mounted on the arm (eye-in-hand) from an ArUco marker: it finds the fixed
transform **end effector → camera**. ROS 2 package `hand_eye_calibration_ros2`, two nodes:

| Node | What you do | What it does |
|---|---|---|
| `auto_calibrator` | put the arm at a safe pose near the marker, start it | finds the marker, moves around it, captures, solves, saves, says PASS/FAIL |
| `hand_eye_calibration_node` | move the arm yourself and call a service at each pose | captures and solves |

Neither node installs the result or publishes it on TF unless asked: in the
[`ros2_arise_vulcanexus`](https://github.com/JOiiNT-LAB/ros2_arise_vulcanexus) workspace you check
and install it with `generic_arm_controller`'s `install_hand_eye` (see that workspace's
`docs/hand-eye-calibration.md`).

## Automatic calibration

Needs, already running: the arm controller (`/fk_pose`, `/target_cartesian_pose`,
`/ik_action_result`, i.e. `generic_arm_controller`'s `ik_trajectory_node` and `fk_node`), the
camera and `aruco_single` (`/aruco_single/pose`), and the camera's TF from the end effector
(the calibration in use, or the robot model in simulation).

```bash
# 1. jog the arm to a safe pose, camera roughly towards the marker, 30-60 cm away
# 2. look first: the planned poses go to RViz (PoseArray on /hand_eye_auto_calibrator/planned_poses)
ros2 launch hand_eye_calibration_ros2 hand_eye.launch.py robot:=fr3_real start:=true dry_run:=true
# 3. run it (about 1-2 min) and follow it
ros2 launch hand_eye_calibration_ros2 hand_eye.launch.py robot:=fr3_real start:=true
ros2 topic echo /hand_eye_auto_calibrator/status
```

RViz opens with it (`rviz:=false` to skip): robot, planned poses (yellow), captured poses
(green), the marker, and the camera image with the marker outlined and the current status
written on it (`/hand_eye/view`, the same view as the manual mode). On the real FR3 the robot model is built
locally from `franka_description_panda_legacy` (the robot's own `/robot_description` points to
meshes missing on this machine); without that package the view just has no robot model.

Without `start:=true` it waits for `ros2 service call /auto_calibrate std_srvs/srv/Trigger`.
Stop at any time with `ros2 service call /auto_calibrate_stop std_srvs/srv/Trigger`: the current
motion is cancelled (`/ik_cancel`) and the arm stays where it is.

What happens:
1. **Find the marker.** If it is not in view, the camera tilts in place on two rings (12 directions,
   up to `search_tilt_deg`) until it sees it.
2. **Round 1, no camera estimate needed.** Six small turns of the flange in place (± about its
   x, y, z axes). The angle comes from the room the marker has in the image now (from
   `camera_info` and `marker_size`), so a marker seen at the start stays fully in view even if
   the camera estimate is wrong. Start with the marker near the image centre, not filling it.
   Their rough solution aims round 2.
3. **Rounds 2 and 3, plan.** Round 2: `num_poses / 3` poses at 40 % of the tilt, roll and
   distance below, aimed with the round-1 solution; round 3: `num_poses` full-size poses, aimed
   with the solution of rounds 1 + 2. Up to `num_poses` camera poses on a cap around the marker, all looking at
   it: tilted up to `max_tilt_deg`, rolled up to `max_roll_deg`, closer and farther by
   `distance_jitter_m`. Rotations about three axes are what the solver needs. A pose outside the
   safety box, or that would put a marker corner within `image_margin_px` of the image border,
   has its tilt reduced until it fits, or is left out.
4. **Capture.** At each pose: wait until the arm is still, average `samples_per_pose` detections.
   A pose the arm cannot reach or where the marker is lost is skipped and reported.
5. **Solve and judge.** Tsai-Lenz, refined by least squares on "the marker does not move",
   captures far from the others (outliers) dropped. PASS if the marker moves at most
   `max_spread_mm` on every axis in the base frame. Then back to the start pose.

Output in `results_dir` (default `~/ros2_ws/calibration_results/`):
`hand_eye_calibration_ws_results.yaml` (the result, the format `install_hand_eye` reads) and
`auto_<robot>_<date>.yaml` (the same plus a `report`: spread, captures, skipped poses).
The spread is measured on the captures used for the solution, so it is optimistic: for an
independent check record a capture with `capture_hand_eye` and score it with `evaluate_hand_eye`.

In the FR3 Gazebo simulation (`robot:=fr3`) the camera sits exactly where the robot model puts it,
so the result can be compared with the truth: 13 poses in ~70 s, 3 mm and 0.13° from it.

### Safety (real robot)

Every planned flange pose stays within `max_offset_m` (0.15 m) and `max_rotation_deg` (50°) of
the start pose and above `min_z_m` (0.10 m) in the base frame. With `workspace`
(`[x_min x_max y_min y_max z_min z_max]` in the base frame) the flange and the camera must also
stay in that box: use it to keep away from fixed obstacles (on the real FR3, the frame columns
and crossbars behind the robot; `config/fr3_real.yaml` has smaller moves and a box that still
has to be measured). The start pose itself must be allowed, or nothing moves. Only those two
points are checked, not the elbow or the other links, and there is no collision model: the
table, the marker's support and the cables are up to you. Start from a pose with free space
around, run `dry_run:=true` first and keep the robot's emergency stop at hand. Speed is the arm
controller's (`trajectory_duration`, `max_joint_speed` in its robot profile).

## Manual calibration

```bash
ros2 launch hand_eye_calibration_ros2 hand_eye.launch.py robot:=fr3_real mode:=manual
```

No commands needed: watch the camera view in RViz, where the status is written on the image.
1. Move the arm by hand (teach mode) until the camera sees the whole marker.
2. Hold it still: after ~1 s it says `capture n/15 taken`.
3. Move to a new view, tilted 20-40 deg around a different axis (a view turned less than
   `min_view_change_deg` from an earlier capture is not taken: it says which one), and hold still.
4. From `target_poses` (15) captures on it solves by itself and shows `PASS`/`FAIL` with the
   marker spread; every further view solves and saves again.

The services still work (parameter `auto_capture: false` leaves only them): `/calibration_take_pose`
captures now even a view close to an earlier one, `/calibrate` solves now (at least 3
captures), `/calibration_reset` starts again. Every service answers with what happened. A capture is refused while the arm moves or turns
(`still_*` parameters) or when the marker detection is older than `marker_max_age_s`: the arm
and marker poses are paired by latest message, and a moving arm pairs with a detection a few
hundred ms old. Captures are kept across `/calibrate` calls (add more and solve again);
`/calibration_reset` drops them. `publish_tf:=true` also publishes the result on `/tf_static`:
leave it off when the stack already publishes the calibration in use.

## Parameters

Per robot in `config/<robot>.yaml` (`fr3_real`, `fr3`, `ur10e`): `robot`, `ee_frame_id`,
`camera_root_frame`, `use_sim_time`.

| Parameter | Default | Node | Meaning |
|---|---|---|---|
| `robot_pose_topic` | `/fk_pose` | both | end-effector pose in the base frame |
| `marker_pose_topic` | `/aruco_single/pose` | both | marker pose in the camera optical frame |
| `ee_frame_id` | `tool0` | both | parent frame of the result: must exist in the live TF tree |
| `camera_root_frame` | `camera_link` | both | child frame of the result (see below) |
| `results_dir` | `~/ros2_ws/calibration_results` | both | where results are written |
| `still_window_s`, `still_tolerance_m`, `still_tolerance_deg` | 1.0, 0.0015, 0.3 | both | how still the arm must be |
| `marker_max_age_s` | 0.5 | both | max age of the marker detection |
| `require_still`, `publish_tf` | true, false | manual | capture guard on, TF off |
| `auto_capture`, `min_view_change_deg`, `target_poses` | true, 10, 15 | manual | capture when still on a new view, solve from 15 captures |
| `robot` | `''` | auto | profile name, for the install hint |
| `initial_guess` | none | auto | ee → optical frame `[x y z qx qy qz qw]` if TF has no camera yet |
| `num_poses`, `max_tilt_deg`, `max_roll_deg`, `distance_jitter_m` | 15, 30, 45, 0.05 | auto | the poses |
| `search_tilt_deg` | 25 | auto | how far the search looks |
| `camera_info_topic`, `marker_size`, `image_margin_px` | `/camera/camera/color/camera_info`, 0.15, 40 | auto | keep the whole marker in the image (set by the launch arguments) |
| `max_offset_m`, `max_rotation_deg`, `min_z_m` | 0.15, 50, 0.10 | auto | limits around the start pose |
| `workspace` | none | auto | box for flange and camera in the base frame `[x_min x_max y_min y_max z_min z_max]` |
| `samples_per_pose`, `settle_timeout_s`, `move_timeout_s` | 5, 8, 30 | auto | capture timing |
| `max_spread_mm` | 5.0 | both | PASS limit |
| `dry_run`, `start_on_launch` | false, false | auto | |
| `target_pose_topic`, `ik_result_topic`, `ik_reason_topic`, `ik_cancel_topic` | `/target_cartesian_pose`, `/ik_action_result`, `/ik_action_result_reason`, `/ik_cancel` | auto | the arm controller's interface |

Launch arguments: `robot`, `mode` (`auto`/`manual`), `start`, `dry_run`, `rviz`, `start_aruco` (off:
the workspace's robot launch already starts `aruco_single`), `marker_id`, `marker_size`,
`image_topic`, `camera_info_topic`.

### Why `camera_root_frame`

The marker pose is in the optical frame (`camera_color_optical_frame`), which already has a parent
in the camera driver's own TF tree (`camera_link → camera_color_frame → camera_color_optical_frame`).
A result published against the optical frame would give it a second parent and split the TF tree.
So the result is corrected by the driver's `camera_root_frame → optical` transform and given
against `camera_root_frame`. If that TF is missing (camera driver not running) it falls back to
the optical frame with a warning.

## Code

| File | Content |
|---|---|
| `solver.py` | Tsai-Lenz, least-squares refinement, marker spread, outliers (no ROS) |
| `pose_planner.py` | search poses and the cap of calibration poses, safety box (no ROS) |
| `quality.py` | the "arm still, marker fresh" capture guard |
| `transforms.py` | 4x4 matrices ↔ ROS messages |
| `calibration_node.py` | manual node, shared parameters, saving the result |
| `auto_calibrator.py` | automatic node |

Tests: `colcon test --packages-select hand_eye_calibration_ros2` (in the workspace container add
`--pytest-args -p no:anyio`). `test_pose_planner.py` checks that planned poses stay in the box,
look at the marker, and give the camera mount back through the solver.

## Install

```bash
cd ~/ros2_ws/src && git clone https://github.com/JOiiNT-LAB/handeye_ros2.git
cd ~/ros2_ws && colcon build --packages-select hand_eye_calibration_ros2
```

Needs ROS 2 Humble or later, numpy, scipy ≥ 1.4, PyYAML, `aruco_ros`. If the node crashes with
`numpy.dtype size changed`, an apt `python3-scipy` built for an older numpy shadows a newer numpy:
`pip3 install --upgrade --no-cache-dir 'scipy>=1.13'`.
