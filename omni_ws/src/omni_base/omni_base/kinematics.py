"""Mecanum kinematics, X roller layout. Wheel order: FL, FR, RL, RR."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Mecanum:
    """
    Robot geometry in metres, measured between wheel centres.

    center_x is where the middle of the four wheels sits in base_link.
    """

    wheel_radius: float
    wheelbase: float
    track: float
    center_x: float = 0.0

    @property
    def k(self):
        return (self.wheelbase + self.track) / 2

    def inverse(self, vx, vy, wz):
        """Body speed of base_link to wheel speeds in rad/s."""
        vy = vy + wz * self.center_x
        r, k = self.wheel_radius, self.k
        return (
            (vx - vy - k * wz) / r,
            (vx + vy + k * wz) / r,
            (vx + vy - k * wz) / r,
            (vx - vy + k * wz) / r,
        )

    def forward(self, wheels):
        """Wheel speeds (or angles) to the speed (or movement) of base_link."""
        fl, fr, rl, rr = wheels
        r = self.wheel_radius
        vx = r / 4 * (fl + fr + rl + rr)
        vy = r / 4 * (-fl + fr + rl - rr)
        wz = r / (4 * self.k) * (-fl + fr - rl + rr)
        return vx, vy - wz * self.center_x, wz


def limit(wheels, max_speed):
    """Scale all wheels together, so the direction of motion is kept."""
    peak = max(abs(w) for w in wheels)
    if peak <= max_speed:
        return tuple(wheels)
    return tuple(w * max_speed / peak for w in wheels)


def tick_difference(new, old):
    """Ticks moved since old. Handles the int32 counter wrapping around."""
    return (new - old + 2**31) % 2**32 - 2**31


def move(pose, dx, dy, dtheta):
    """Add a small movement, given in the robot's own frame, to (x, y, theta)."""
    x, y, theta = pose
    middle = theta + dtheta / 2
    return (
        x + dx * math.cos(middle) - dy * math.sin(middle),
        y + dx * math.sin(middle) + dy * math.cos(middle),
        math.remainder(theta + dtheta, math.tau),
    )
