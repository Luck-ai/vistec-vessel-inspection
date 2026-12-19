"""Tank geometry and rolling motion, independent of ROS."""

from dataclasses import dataclass
from math import atan2, cos, hypot, pi, remainder, sin

RADIUS = 1.2
AXLE_RADIUS = 1.1479  # distance from tank centreline to base_link in Blender
WHEEL_RADIUS = 0.045
MAX_SPEED = 0.05
STEER_RATE = pi / 2  # radians per second, illustrative
MAX_STEER_PER_M = 250.0  # rad of steering per metre of wheel travel
CLEARANCE = 0.27  # enclosing radius of the robot, including camera


def allowed(depth, angle):
    """Leave room for the chassis at the end caps and left-side opening."""
    if not CLEARANCE <= depth <= 6.0 - CLEARANCE:
        return False
    # The cutter is centred at X=2, Y=+1.2, Z=0. Inflate its surface footprint.
    around = RADIUS * remainder(angle - pi / 2, 2 * pi)
    return hypot(depth - 2.0, around) > 0.31 + CLEARANCE


@dataclass
class Motion:
    """Positive travel around the tank goes left from the floor."""

    depth: float = 1.3
    angle: float = 0.0
    steering: float = 0.0
    spin: float = 0.0

    def position(self):
        return self.depth, AXLE_RADIUS * sin(self.angle), -AXLE_RADIUS * cos(self.angle)

    def step(self, forward, left, dt, slip=0.0):
        """All modules roll in parallel. Return False if the next step is blocked."""
        speed = min(hypot(forward, left), MAX_SPEED)
        if speed < 1e-6 or dt <= 0:
            return True
        # Reverse the motors instead of steering more than a quarter turn.
        delta = remainder(atan2(left, forward) - self.steering, 2 * pi)
        if abs(delta) > pi / 2:
            delta -= pi if delta > 0 else -pi
            speed = -speed
        limit = min(STEER_RATE * dt, MAX_STEER_PER_M * abs(speed) * dt)
        turn = max(-limit, min(limit, delta))
        direction = self.steering + turn / 2
        distance = speed * dt * (1 - slip)
        depth = self.depth + distance * cos(direction)
        angle = self.angle + distance * sin(direction) / RADIUS
        if not allowed(depth, angle):
            return False
        self.depth, self.angle = depth, angle
        self.steering += turn
        self.spin += speed * dt / WHEEL_RADIUS
        return True
