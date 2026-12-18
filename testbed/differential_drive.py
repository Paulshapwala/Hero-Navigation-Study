"""Differential-drive kinematics and a Genesis wheel-command interface.

Conventions: body +X forward, +Y left, +Z up. Positive yaw turns left.
Inputs: v in m/s, omega in rad/s. Wheel outputs: rad/s, left then right.
Geometry defaults are provisional values from hero-model/hero.urdf.

Genesis usage, after scene.build():
    controller = DDRController(robot)
    controller.command(v=0.02, omega=0.0)
    scene.step()

The scene must have a free robot, gravity, ground contact, and configured
wheel velocity gains and torque limits. This module does not configure
physics, step the scene, estimate pose, or implement heading control.
"""

import argparse
from math import isfinite


def wheel_speeds(v, omega, wheel_radius=0.025, wheel_separation=0.0646):
    """Convert desired body motion to ideal no-slip wheel angular speeds.

    Rigid-body motion gives wheel ground speeds v +/- omega*b/2;
    no-slip rolling gives ground speed = r * wheel angular speed.
    """
    if not all(isfinite(x) for x in (v, omega, wheel_radius, wheel_separation)):
        raise ValueError("Inputs must be finite numbers.")
    if wheel_radius <= 0 or wheel_separation <= 0:
        raise ValueError("Wheel radius and separation must be positive.")
    left = (v - omega * wheel_separation / 2) / wheel_radius
    right = (v + omega * wheel_separation / 2) / wheel_radius
    return left, right


class DDRController:
    """Send wheel velocity targets to a built Genesis HeRo entity.

    Targets are not guaranteed actual speeds: motor limits, contact and
    slip affect the resulting motion. Speed limiting is not implemented.
    """

    def __init__(self, robot, wheel_radius=0.025, wheel_separation=0.0646):
        wheel_speeds(0.0, 0.0, wheel_radius, wheel_separation)
        self.robot = robot
        self.wheel_radius = wheel_radius
        self.wheel_separation = wheel_separation
        self.wheel_dofs = [
            robot.get_joint(name).dofs_idx_local[0]
            for name in ("left_wheel_joint", "right_wheel_joint")
        ]

    def command(self, v, omega):
        """Send (v, omega) as left/right wheel targets; return those targets."""
        speeds = wheel_speeds(v, omega, self.wheel_radius, self.wheel_separation)
        self.robot.control_dofs_velocity(list(speeds), dofs_idx_local=self.wheel_dofs)
        return speeds

    def stop(self):
        """Command zero wheel speed; braking still takes simulation time."""
        return self.command(0.0, 0.0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Calculate wheel targets without starting Genesis.")
    parser.add_argument("--v", type=float, default=0.02, help="Forward speed in m/s")
    parser.add_argument("--omega", type=float, default=0.0, help="Yaw rate in rad/s")
    args = parser.parse_args()
    left, right = wheel_speeds(args.v, args.omega)
    print(f"Left: {left:.6f} rad/s; right: {right:.6f} rad/s")
