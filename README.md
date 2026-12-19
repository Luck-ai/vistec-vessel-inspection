# Pressure vessel inspection with ROS 2 Jazzy

VISTEC navigation internship, Task 1. The simulated robot builds a 3D map, plans around a manhole, follows two weld seams and revisits a finding selected by the inspector.

[Read the report](ros_ws/results/task1.pdf) · [Download the demo video](https://github.com/Luck-ai/vistec-vessel-inspection/raw/main/ros_ws/results/demo.mp4) · [Run and reproduce the experiments](ros_ws/README.md)

![Inspector console after completing a ring weld](ros_ws/results/ring.png)

## Watch the demo

The 1 min 56 s video shows four accelerated drives. At **1:30**, a scripted inspector accepts a finding, corrects another trace, exports two confirmed records and requests a return to the accepted finding. Review actions use temporary copies of the detections.

## Run the simulator

Use Ubuntu 24.04 with ROS 2 Jazzy Desktop, colcon and initialized rosdep. See the [workspace guide](ros_ws/README.md) for dependencies and controls. No bag download is needed.

```bash
git clone https://github.com/Luck-ai/vistec-vessel-inspection.git
cd vistec-vessel-inspection/ros_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch inspection_bringup inspection.launch.py
```

Wait for **Ready**. Select **Follow length** to inspect the floor weld or **Follow ring** for a full lap. Stop the simulation with Ctrl+C in the launch terminal. The inspector saves local images and review decisions under `~/VISTEC-inspections/`.

## Evaluation

- [Simulation](ros_ws/results/metrics.json) covers four drives and 12 synthetic cracks. Eleven cracks were detected. The model assumes known tank geometry, a fixed chassis heading and software adhesion.
- [Camera replay](ros_ws/results/hero_metrics.json) measures weld-line availability on HERO images. It includes a partial fifth recording. Raw data stays outside the repository. Real crack accuracy remains unverified.
- [Live ROS measurements](ros_ws/results/benchmark.json) cover CPU and RAM during one length-weld mission on a laptop. See page 6 of the report for the method and limitations.

The authoritative Blender source is `Inspection_Scene.blend`. The other Blender files are earlier construction stages. Runtime meshes live under `ros_ws/src/inspection_description/meshes/`. The simulator uses a copy of the visual geometry and the scorer alone reads `crack_ground_truth.json`. This is a student reference implementation, with no physical robot validation.
