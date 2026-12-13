# Inspection scene meshes

Use metres and scale 1 1 1. STL files carry geometry only. Assign colours in URDF.

The tank frame starts at the centre of the front end cap. +X goes deeper into the tank, +Y goes left and +Z goes up. Place tank_shell.stl, welds.stl and cracks.stl together at the origin. The inside faces of the caps are at X = 0 and 6 m. The manhole is on the left at X = 2 m.

For the first RViz test, use robot.stl at (1.3, 0, -1.1479) m with zero rotation. Its origin is between the wheel axles. The robot faces +X.

For movable wheels, replace robot.stl with chassis.stl and four copies each of steering_fork.stl and wheel.stl. Each fork turns about local +Z at (±0.120, ±0.112, 0) m in the chassis frame. Positive X is front and positive Y is left. Each wheel rolls around its fork's local +Y at (0, 0, 0). Wheel radius is 0.045 m.

These are simplified visual models. Wheel contact was checked only at the initial pose. The meshes do not implement adhesion, suspension, motor control or sensor readings.
