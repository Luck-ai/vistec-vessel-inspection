# Task 1 • Pressure vessel inspection

ROS 2 Jazzy simulation and study reference. Start with the [workspace guide](ros_ws/README.md).
The synthetic [evaluation](ros_ws/results/metrics.json), [report](ros_ws/results/task1.pdf) and
[accelerated demonstration](ros_ws/results/demo.mp4) cover four simulated drives. The report also includes a separate [HERO camera check](ros_ws/results/hero_metrics.json).

From this directory on the configured Jazzy machine:

```bash
source /opt/ros/jazzy/setup.bash
cd ros_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch inspection_bringup inspection.launch.py
```

Select **Follow length** to inspect the floor weld or **Follow ring** for a full lap. Stop the simulation with Ctrl+C in the launch terminal. The inspector saves local images and review decisions under `~/VISTEC-inspections/`.

The authoritative Blender source is `Inspection_Scene.blend`. The other Blender files are earlier construction stages. Runtime meshes live under `ros_ws/src/inspection_description/meshes/`. The simulator uses a copy of the visual geometry and the scorer alone reads `crack_ground_truth.json`. This is a student reference implementation, with no physical robot validation.
