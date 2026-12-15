# handeye_ros2

## Overview
ament_python package `hand_eye_calibration_ros2` containing a single hand-eye calibration node.

## ROS 2 Hand-Eye Calibration Package
This ROS 2 package provides a Python node that performs Hand-Eye calibration (AX=XB method) using the Tsai-Lenz algorithm. It determines the fixed transform between a robot's end-effector and a camera mounted on it (eye-in-hand).

The node subscribes to the robot end-effector pose and the marker pose, offers services to capture poses and to run the calibration itself, and writes the result to a YAML file (and, with `publish_tf:=true`, publishes it as a static TF2 transform).

### Requirements
- ROS 2 (Humble Hawksbill or later recommended)
- Python 3
- Python packages: numpy, scipy (for `scipy.spatial.transform.Rotation`), PyYAML
  - `scipy` needs to actually be a build compatible with your numpy version - see the note below if you hit a `numpy.dtype size changed` error on import.
- ROS 2 packages: rclpy, geometry_msgs, std_srvs, tf2_ros

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone git@github.com:JOiiNT-LAB/handeye_ros2.git
```

```bash
cd ~/ros2_ws
colcon build --packages-select hand_eye_calibration_ros2
```

#### numpy/scipy ABI mismatch
If the node crashes on startup with `ValueError: numpy.dtype size changed, may indicate binary incompatibility`, it means an apt-installed `python3-scipy` (built for an older numpy) is shadowing a newer numpy pulled in separately (e.g. via pip). Fix with:
```bash
pip3 install --upgrade --no-cache-dir 'scipy>=1.13'
```

### Node parameters
The node is robot-agnostic - the frames that differ between setups are exposed as parameters instead of being hardcoded:

| Parameter | Default | Description |
|---|---|---|
| `robot_pose_topic` | `/fk_pose` | `geometry_msgs/PoseStamped` topic publishing the end-effector pose in the robot base frame. |
| `ee_frame_id` | `tool0` | Frame id used as the parent of the published calibration TF - must be a frame that actually exists in the live TF tree published by your robot (check with `ros2 run tf2_ros tf2_echo <base_frame> <ee_frame_id>` before calibrating). |
| `camera_root_frame` | `camera_link` | Frame the calibration TF is published against (see below) - should be the root of the camera driver's own static TF tree. |
| `publish_tf` | `false` | Also publish the result on `/tf_static`. Leave it off when another node already publishes the calibration in use (e.g. from a reviewed YAML): the new result would replace it in every running node before anyone checked it. |

Example for a robot whose FK node publishes `/fk_pose` and whose reachable end-effector frame is `panda_link8`:
```bash
ros2 run hand_eye_calibration_ros2 hand_eye_calibration_node --ros-args \
  -p robot_pose_topic:=/fk_pose -p ee_frame_id:=panda_link8
```

### Why `camera_root_frame` matters
The marker pose from `aruco_ros` is expressed in the camera's optical frame (e.g. `camera_color_optical_frame`), which already has a parent published by the camera driver's own static TF tree (e.g. `realsense2_camera`'s `camera_link -> camera_color_frame -> camera_color_optical_frame`). Publishing the calibration result directly against that optical frame would give it a *second*, conflicting parent, splitting TF into two disconnected trees.

To avoid this, the node looks up the known, already-published offset between `camera_root_frame` and the frame the marker pose is actually reported in, and publishes the calibration transform against `camera_root_frame` instead - cleanly attaching to the camera's existing tree. If that lookup fails (e.g. the camera driver isn't running yet), the node falls back to publishing directly against the marker's frame and logs a warning.

### Nodes to launch
RealSense camera:
```bash
ros2 launch realsense2_camera rs_launch.py
```

ArUco marker detector (adjust `marker_size`/`marker_id` to your printed marker):
```bash
ros2 launch aruco_ros single.launch.py \
  image_topic:=/camera/camera/color/image_raw \
  camera_info_topic:=/camera/camera/color/camera_info \
  marker_size:=0.15 marker_id:=26 camera_frame:=camera_color_optical_frame
```

### Calibration process
Calibration is a two-phase process.

#### Phase 1: Capturing poses
A reliable calibration needs at least 3 distinct poses. More poses - and more spatially varied ones - generally give better results. Favor real rotational diversity between captures (not just translation on a single plane), since the underlying AX=XB solve needs it to be well-conditioned.

Move the robot to a position where the marker is visible and stable for the camera, then call:
```bash
ros2 service call /calibration_take_pose std_srvs/srv/Empty {}
```
The node logs a success or warning message.

Repeat this at least 3 times, moving the robot to significantly different poses between captures.

#### Phase 2: Running the calibration
Once enough poses are captured, run:
```bash
ros2 service call /calibrate std_srvs/srv/Empty {}
```
The node runs the Hand-Eye calibration algorithm. On success it logs the resulting transformation matrix (end-effector -> camera) and saves it to YAML; with `publish_tf:=true` it also publishes it as a static TF2 transform (`ee_frame_id` -> `camera_root_frame`, see above). The real log messages are in Italian; the lines below are translated examples:

```
[INFO] [hand_eye_calibrator_python]: Calibration completed successfully!
[INFO] [hand_eye_calibrator_python]: Transformation matrix (End-Effector -> Camera):
[[X.XXX Y.YYY Z.ZZZ W.WWW]
 [A.AAA B.BBB C.CCC D.DDD]
 [E.EEE F.FFF G.GGG H.HHH]
 [0.000 0.000 0.000 1.000]]
[INFO] [hand_eye_calibrator_python]: Transform published on /tf_static.   (only with publish_tf:=true)
```

If the captured rotations are almost all about one axis (for example only the last joint
turned), `/calibrate` refuses with `Calibrazione rifiutata: pose troppo simili...`: the offset
along that axis cannot be measured. Capture more poses with the wrist tilted.

#### Captured poses are kept, not reset
Running `/calibrate` does **not** clear the captured poses: they accumulate for
the lifetime of the node. This is deliberate - if the result doesn't look right
you can keep capturing more poses and call `/calibrate` again, and the new solve
uses the previous poses *plus* the new ones, instead of starting over.

The flip side: **restarting the node loses every captured pose**, and there is no
way to drop a single bad capture - to start from a clean set, restart the node.

#### Capture quality guard
`take_pose_callback` pairs the latest robot pose message with the latest marker
pose message *without* synchronizing their timestamps. With the arm at rest this
is fine, but capturing while the arm is still moving or settling pairs the
current arm pose with a marker detection that is several hundred milliseconds
old (image pipeline latency), which silently misplaces that capture by
centimetres - and a few such captures are enough to ruin the whole calibration.

The node therefore refuses to capture unless the arm has been still and the
marker detection is fresh, logging the reason instead of storing a bad pose:

```
[WARN] POSA NON CATTURATA: il braccio si sta ancora muovendo (12.4 mm negli
       ultimi 1.0 s, tolleranza 1.5 mm): fermalo e riprova. (Catture valide finora: 7)
```

| Parameter | Default | Description |
|---|---|---|
| `require_still` | `true` | Set to `false` to disable the guard entirely. |
| `still_window_s` | `1.0` | How long the arm must have been still. |
| `still_tolerance_m` | `0.0015` | Max end-effector movement allowed within that window. |
| `still_tolerance_deg` | `0.3` | Max end-effector rotation allowed within that window (a J7 turn barely moves the flange). |
| `marker_max_age_s` | `0.5` | Max age of the latest marker detection. |

#### Saving to YAML (dual save)
The transform is saved to two locations:

- **Package share directory**: `install/hand_eye_calibration_ros2/share/hand_eye_calibration_ros2/config/hand_eye_calibration_pkg_share.yaml` - convenient for distributing the package.
- **Workspace `calibration_results` directory**: `~/ros2_ws/calibration_results/hand_eye_calibration_ws_results.yaml` (assuming your workspace is `~/ros2_ws`) - convenient for direct access and debugging.

Neither file is read by anything automatically. In the
[`ros2_arise_vulcanexus`](https://github.com/JOiiNT-LAB/ros2_arise_vulcanexus) workspace the
result is checked and installed per robot with `generic_arm_controller`'s `evaluate_hand_eye` /
`install_hand_eye` tools: see that workspace's `docs/hand-eye-calibration.md`.

## Interface
- Package `hand_eye_calibration_ros2` (ament_python) with console script `hand_eye_calibration_node` [setup.py:entry_points].
- Node, services, topics and parameters: see [`./hand_eye_calibration_ros2/README.md`](./hand_eye_calibration_ros2/README.md).

## Invariants
- `package.xml` declares `rclpy`, `geometry_msgs`, `sensor_msgs`, `tf2_ros`; the node also imports `std_srvs`, `numpy`, `scipy`, `yaml` and `ament_index_python`, which are not declared there [package.xml, hand_eye_calibration_ros2/hand_eye_calibration_node.py:imports].
- `package.xml` and `setup.py` still carry `TODO` description and license placeholders [package.xml:description, license; setup.py:description, license].
- `setup.py` installs only the ament resource marker and `package.xml`; no `config/` directory is installed [setup.py:data_files].

## Side Effects
- Running the node writes YAML files and can publish `/tf_static`; see [`./hand_eye_calibration_ros2/README.md`](./hand_eye_calibration_ros2/README.md).

## Verification
- Run: `colcon test --packages-select hand_eye_calibration_ros2` (not run here). Tests: `test/test_hand_eye_solver.py`, plus ament `test_flake8.py`, `test_pep257.py`, `test_copyright.py`.
