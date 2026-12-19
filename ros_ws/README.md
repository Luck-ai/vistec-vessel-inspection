# Pressure vessel inspection • ROS 2 Jazzy

This reference implements Task 1 on the cylindrical wall. It runs without Blender or Gazebo. The ROS 2 nodes and accelerated experiments share the same kinematics, measurement models, estimator, controller and image processing.

## Requirements

Use ROS 2 Jazzy Desktop on Ubuntu 24.04 with colcon, a C++ compiler, Nav2 NavFn, Xacro, Python OpenCV, NumPy and PyQt5. With rosdep configured, resolve package dependencies from this directory with `rosdep install --from-paths src --ignore-src -r -y`. Install FFmpeg, Matplotlib, DejaVu fonts and python3-reportlab for the demo and PDF. To reproduce the report typography, install Times New Roman or set `TIMES_NEW_ROMAN_DIR` to the directory containing its regular, bold and italic font files. The generator falls back to Liberation Serif when Times New Roman is unavailable.

## Run

From the ros_ws folder, use a terminal with ROS 2 Jazzy, RViz, Xacro, Python OpenCV and NumPy installed.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch inspection_bringup inspection.launch.py
```

The desktop console starts by default. The upper view is the measured LiDAR map, which you can drag to rotate. The lower map is the cylinder cut along the ceiling. The top and bottom edges connect. Click a destination there. The red opening and clearance band are blocked. The orange dot is the robot. Green indicates the area viewed along the camera path. The circular weld is at 3.6 m depth. The length weld runs along the floor.

- **Follow length** drives to the start of the floor seam and tracks toward the rear. **Follow ring** brings the camera to the ring and drives one lap. The speed limit is 5 cm/s, so expect minutes per drive.
- **Stop** cancels automatic movement. Avoid sending manual commands at the same time.
- Select a numbered finding to inspect its saved image. Accept or reject it, or choose **Correct**, click along the crack and press **Save trace**. **Add** freezes the live image and starts a new trace. **Live** cancels editing. Review changes are saved immediately.
- Choose **Revisit** after selecting a finding, or click a confirmed green marker on the lower map. The goal accounts for the 21 cm camera offset. **Export CSV** writes confirmed records under the timestamped session directory printed at launch. Images, floating-point depth arrays and review.json are saved beside the CSV. No detections are automatically accepted.
- Use `rviz:=true` to also open RViz or `gui:=false` for a headless run. The inspector requires fresh encoder, gravity, end-cap and camera measurements. Stale input, a lost seam, or no progress stops a mission. Resolve the cause and start a new mission.

### Optional manual control

In a second terminal, also in ros_ws, run

```bash
source install/setup.bash
ros2 run inspection_simulation keyboard
```

Keep focus in the keyboard terminal. Hold W or S for depth, A or D for left or right around the wall. Use Space to stop or Q to quit. The terminal uses key repeat, so there may be a short pause after the first key press. Commands expire on release. The chassis faces +X and the wheels roll into a new steering angle over about one second. Expect a small arc when changing direction. Reverse away from a blocked boundary.

Try holding S for about 11 seconds from the initial pose. A dark crack should pass next to the bright weld. Enable LiDAR in RViz to see the current scan. Turn off Tank for an unobstructed view of the robot.

Reset with the keyboard stopped in a sourced terminal.

```bash
ros2 service call /reset_sim std_srvs/srv/Empty '{}'
```

To remove measurement noise and slip append `noise:=false slip:=0.0`. The default slip is a fixed 3% travel loss. The random seed is 42.

## Where to start reading

1. `src/inspection_description/urdf/robot.urdf.xacro` uses one wheel macro four times. The tank has its own Xacro so the simulator can move the base using TF.
2. `src/inspection_simulation/inspection_simulation/motion.py` converts depth and angle to a 3D position. At zero angle the robot sits on the floor. Positive angles climb left. The wheel axles sit 1.1479 m from the tank axis.
3. `surface_sim.py` processes /cmd_vel (geometry_msgs/Twist), limits speed to 0.05 m/s and publishes TF. `sensors.py` publishes measurements. `optics.py` computes camera and LiDAR rays.
4. `localization.py` compares wheel integration with geometry-based complementary corrections. Read `navigation.py` next. It wraps the arc coordinate and calls the installed Nav2 NavFn A* implementation via `inspection_navfn/bridge.cpp`. A short lookahead follower controls parallel steering. There is no Nav2 behavior tree or AMCL process.
5. `vision.py` detects beads and dark lines. `survey.py` handles measurement, duplicate suppression and review persistence. `inspector.py` wires these to ROS. `window.py` draws the operator interface.
6. `src/inspection_bringup/launch/inspection.launch.py` starts both model publishers and the simulator.

## Sensor interfaces

Use best-effort sensor QoS. Frequencies are nominal. The frame chain is world → tank_link → base_link → sensors and forks → wheels.

| Topic | Type | Rate | Content |
|---|---|---|---|
| /wheel_encoders | sensor_msgs/JointState | 50 Hz | Joint names, angles in rad, speeds in rad/s. Use steering position and drive velocity. |
| /livox/imu | sensor_msgs/Imu | 50 Hz | Specific force including gravity and angular velocity. No orientation estimate. |
| /livox/lidar | sensor_msgs/PointCloud2 | 10 Hz | Local XYZ in metres. 4096 sampled rays per scan before dropped returns. |
| /camera/color/image_raw | sensor_msgs/Image | 10 Hz | 320 × 240 rgb8 with grayscale lighting and dark synthetic traces. |
| /camera/depth/image_raw | sensor_msgs/Image | 10 Hz | Registered 32FC1 metres. Missing depths are NaN. |
| /camera/camera_info | sensor_msgs/CameraInfo | 10 Hz | Shared ideal pinhole intrinsics for both images. |

Default Gaussian standard deviations are 1 cm for range, 0.25 mm for depth, 3 gray levels for intensity, 0.03 m/s² for acceleration, 0.002 rad/s for gyro, 0.001 rad for joint angle and 0.005 rad/s for joint velocity.

## Evaluation boundary

The simulator publishes /ground_truth/pose (geometry_msgs/PoseStamped), exact /joint_states and the true tank_link → base_link TF for display. Keep these out of the estimator. Use only sensor topics and known mounting offsets. The crack JSON is reserved for evaluation.
The inspector publishes /inspection/pose and /inspection/wheel_pose (PoseStamped), /inspection/map (PointCloud2, on demand) and /inspection/status (String). Both estimates start from the same IMU and end-plane fix. Once initialized the baseline uses only wheel measurements. The fused estimate uses all three sensors. There is no Kalman filter.

For a headless command, in another sourced terminal send one of the following. Coordinates are depth and signed distance around the wall, both in metres. Positive arc goes left from the floor.

```bash
ros2 topic pub --once /inspection/request std_msgs/msg/String "{data: '2.65 3.12'}"
ros2 topic pub --once /inspection/request std_msgs/msg/String "{data: 'ring'}"
ros2 topic pub --once /inspection/request std_msgs/msg/String "{data: 'length'}"
ros2 topic pub --once /inspection/request std_msgs/msg/String "{data: 'stop'}"
```

## Reproduce the results

From a built and sourced ros_ws directory, run the following. The last two commands overwrite the generated files in results. Close the live simulation first if CPU usage matters.

```bash
colcon test
colcon test-result --verbose
OPENBLAS_NUM_THREADS=1 python3 tools/evaluate.py
python3 tools/report.py
```

The replay runs locally at fixed timesteps without ROS transport. It renders the real Qt console offscreen and encodes the four drives into an accelerated MP4. The CSV trajectories contain the exact simulator state only for scoring. The map array stores XYZ in metres. At 1:30 the demo switches to a scripted review of copies of the length-weld records. It accepts one finding, redraws a second trace with eight sampled points, checks both CSV rows, and uses the Revisit button’s goal in the fourth drive. The temporary files are discarded. Scores use the original detections before any edits.

## Measure live CPU and RAM

Install Ubuntu's `python3-psutil` package for this optional Linux benchmark. From the sourced workspace, choose an unused local ROS domain, then run

```bash
ROS_DOMAIN_ID=143 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tools/benchmark.py
```

This starts a separate ROS launch with an offscreen inspector and a temporary review directory. It requests a length weld when ready, samples the launch process and its children about once per second until completion and writes [benchmark.json](results/benchmark.json). The file includes process names and all samples. Run `python3 tools/report.py` to refresh the report. The checked-in measurement covers a laptop run with the simulator, two state publishers and Qt. A separate replay ran during part of this test. CPU percentages use one logical CPU as 100%. Proportional set size (PSS) apportions shared pages, while summed resident set size (RSS) counts shared pages multiple times. Neither metric accounts for all system memory. The Jetson still needs its own test.

## Scope and assumptions

The estimator uses the given cylindrical dimensions and assumes planar caps, a camera facing the wall and motion parallel to the tank axis or sideways with fixed body heading. The position of the manhole and nominal seam starting coordinates are part of the simulated facility plan. The live scan builds a 5 cm voxel map while the robot localizes. This is model-assisted mapping, without arbitrary-shape SLAM or loop closure. The planner uses the facility plan, so unknown obstacles are outside this version.

The four steer and drive joints use a common crab direction. Yaw commands are ignored. There is no suspension, magnetic physics or end-cap travel. The simulator stops at conservative keep-outs. The LiDAR samples a cylinder and flat caps without welds or self-occlusion. The RGB-D model uses raised weld profiles, projected STL triangles and brightness falloff. Sensor timing and calibration are illustrative. A dark-line detector is evaluated only on synthetic steel. The simulation scores exclude real recordings. No training, real crack testing or Jetson benchmark is included.

## Real HERO camera recordings

The simulator and real-data replay share the raised-weld detector in `ridge.py`. It tests each row relative to the steel on both sides of the weld. It fits a line through consistent responses, rejecting gaps and large depth jumps. It checks both orientations. Only the simulation converts image offsets into motion. The real data has a different camera mount and the SQLite bags lack steering/drive encoders.

The following commands assume a sourced ROS workspace and the current working directory `ros_ws`. ROS 2 deserializes camera images from the SQLite bag. Pass a single DB3, a folder containing DB3 files, the stored HERO ZIP, or its growing .part file. By default the ZIP reader processes only whole members already present at startup and never modifies the archive. It expects the specific uncompressed ZIP64 layout from SharePoint. Only read trusted recordings. ZIP reads use optional APSW, installed locally in .hero-deps on this machine. For an extracted DB3 the standard SQLite module suffices.

```bash
# Only on a fresh machine for direct ZIP access
python3 -m pip install --target .hero-deps apsw==3.55.0.0

export PYTHONPATH="$PWD/.hero-deps:$PYTHONPATH"
python3 tools/hero_replay.py ~/Downloads/HERO_MAP.zip --stride 1 --markers
python3 tools/score_hero.py
python3 tools/report.py
```

The local HERO_MAP ZIP ends inside cirdefect2. The first four databases and their metadata passed ZIP CRC checks. To reproduce the partial fifth run, run the command below before scoring. It scans messages in database order and stops at the first unavailable page. A partial recording has a `missing_bytes` field in the metrics. This counts missing database bytes only. The archive may also lack later files. An intact replacement can be replayed directly using its DB3 path with the same output directory to replace the partial scores.

```bash
python3 tools/hero_replay.py ~/Downloads/HERO_MAP.zip --only cirdefect2 --recover-prefix --stride 1 --markers --video
```

For an active download replace the ZIP path with `~/Downloads/HERO_MAP*zip.part`. Run again as new members finish. Use `--only cirdefect1 --stride 1 --markers --video` for a local side-by-side MP4 with the RGB marker and depth line overlays. The video shows matched frames at 24 fps for review. Add `--ros` to send the side-by-side image to /hero/preview and JSON measurements to /hero/weld. The replay never publishes movement commands. Exact camera header timestamps pair RGB and depth, including a two-frame search on either side. Only the depth panel receives the fitted line because image registration has not been verified.

Per-frame CSVs, images and videos in hero-output stay local. The line's centre is measured in pixels at the middle row (vertical) or column (horizontal). The fraction of inlier rows is a support measure. The number of lines returned is an availability statistic. Ground-truth labels are absent. The small cir3_reference.csv contains visual estimates made from 20 evenly spaced depth views before comparing the detector output. It does not establish real-world crack accuracy. The marker finder screens for broad dark tape and requires two overlapping consecutive hits. Its frame counts cannot be interpreted as distinct defects. A separate synthetic crack detector still handles the simulator.

When comparing against the old detector the replay assumes 0.1 mm per integer count and resizes to 320 × 240. The native depth scale has not been independently calibrated. The updated detector uses relative profiles, so the real replay has no dependency on this conversion. At present the real recordings are used for camera processing only. The Livox driver-specific messages are not fed into the simulated map or localization score.
