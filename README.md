## ROS 2 Hand-Eye Calibration Package
This ROS 2 package provides a Python node that performs Hand-Eye calibration (AX=XB method) using the Tsai-Lenz algorithm. It determines the fixed transform between a robot's end-effector and a camera mounted on it (eye-in-hand).

The node subscribes to the robot end-effector pose and the marker pose, offers services to capture poses and to run the calibration itself, and publishes the result as a static TF2 transform.

### Requirements
- ROS 2 (Humble Hawksbill or later recommended)
- Python 3
- Python packages: numpy, scipy (for `scipy.spatial.transform.Rotation`), PyYAML
  - `scipy` needs to actually be a build compatible with your numpy version - see the note below if you hit a `numpy.dtype size changed` error on import.
- ROS 2 packages: rclpy, geometry_msgs, std_srvs, tf2_ros

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <YOUR_REPOSITORY_URL> hand_eye_calibration_pkg # replace with the actual URL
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
| `robot_pose_topic` | `/ur10e_fk_pose` | `geometry_msgs/PoseStamped` topic publishing the end-effector pose in the robot base frame. |
| `ee_frame_id` | `tool0` | Frame id used as the parent of the published calibration TF - must be a frame that actually exists in the live TF tree published by your robot (check with `ros2 run tf2_ros tf2_echo <base_frame> <ee_frame_id>` before calibrating). |
| `camera_root_frame` | `camera_link` | Frame the calibration TF is published against (see below) - should be the root of the camera driver's own static TF tree. |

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
  marker_size:=0.15 marker_id:=257 camera_frame:=camera_color_optical_frame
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
The node runs the Hand-Eye calibration algorithm. On success it logs the resulting transformation matrix (end-effector -> camera) and publishes it as a static TF2 transform (`ee_frame_id` -> `camera_root_frame`, see above):

```
[INFO] [hand_eye_calibrator_python]: Calibration completed successfully!
[INFO] [hand_eye_calibrator_python]: Transformation matrix (End-Effector -> Camera):
[[X.XXX Y.YYY Z.ZZZ W.WWW]
 [A.AAA B.BBB C.CCC D.DDD]
 [E.EEE F.FFF G.GGG H.HHH]
 [0.000 0.000 0.000 1.000]]
[INFO] [hand_eye_calibrator_python]: Transform published on /tf_static.
[INFO] [hand_eye_calibrator_python]: Captured poses reset.
```

#### Saving to YAML (dual save)
The transform is saved to two locations:

- **Package share directory**: `install/<your_package_name>/share/<your_package_name>/config/hand_eye_calibration_pkg_share.yaml` - convenient for distributing the package.
- **Workspace `calibration_results` directory**: `~/ros2_ws/calibration_results/hand_eye_calibration_ws_results.yaml` (assuming your workspace is `~/ros2_ws`) - convenient for direct access and debugging.
