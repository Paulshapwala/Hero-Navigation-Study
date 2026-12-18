"""Exercise one policy per robot in a shared arena."""
import argparse
from testbed.sensors import add_sensor_options, selected_sensor
from testbed.arena import build_arena
from .policy import Policy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arena", type=int, choices=range(8), default=3)
    parser.add_argument("--robots", type=int, choices=range(1, 9), default=2)
    parser.add_argument("--steps", type=int, default=10)
    add_sensor_options(parser)
    args = parser.parse_args()
    spec = selected_sensor(parser, args)
    print(f"Sensor: {spec.name}" + (f" ({spec.range_mm:g} mm)" if spec.range_mm is not None else ""))
    if args.steps < 1:
        parser.error("--steps must be positive")
    world = build_arena(args.arena, args.robots, sensor=spec.name, range_mm=spec.range_mm)
    policies = [Policy() for _ in world.robots]
    for _ in range(args.steps):
        # All robots observe the same instant before any action advances time.
        observations = [bank.read() for bank in world.banks]
        for policy, readings, drive in zip(policies, observations, world.controls, strict=True):
            drive.command(*policy.act(readings))
        world.scene.step()
    for drive in world.controls:
        drive.stop()
    print(f"Arena {args.arena}, {len(policies)} robots, {args.steps * world.dt:.3f} simulated seconds")


if __name__ == "__main__":
    main()
