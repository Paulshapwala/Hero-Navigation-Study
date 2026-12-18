"""Shared Genesis scene for the eight local HeRo Gazebo arena layouts."""
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from testbed.sensors import add_sensor_options, selected_sensor
from testbed.arena import build_arena, layout, spawn_points
from testbed.physics import pose


def run(args):
    world = build_arena(args.arena, args.robots, headless=args.headless,
                        plain=args.plain, snapshot=bool(args.snapshot),
                        sensor=args.sensor, range_mm=args.range_mm)
    scene, robots = world.scene, world.robots
    controls, banks = world.controls, world.banks
    if args.snapshot:
        from PIL import Image
        Image.fromarray(world.camera.render()[0]).save(args.snapshot)
    initial = [pose(r) for r in robots]
    for step in range(round(args.seconds/world.dt)):
        if not args.headless and not scene.viewer.is_alive():
            return
        for i,c in enumerate(controls):
            c.command(.05 if i%2==0 else .035,0.)
        scene.step()
        if step%20==0:
            for bank in banks:
                if len(bank.read()) != 8:
                    raise RuntimeError("Missing sensor readings")
    for c in controls:
        c.stop()
    for _ in range(20):
        scene.step()
    for i,(r,bank) in enumerate(zip(robots,banks)):
        end = pose(r)
        readings = bank.read()
        if args.sensor != "legacy":
            ranges = {k: round(v["distance_m"] * 1000, 1) if v["distance_m"] is not None else None
                      for k, v in readings.items()}
            print(f"HeRo {i+1} ranges in mm (None = no detection): {ranges}")
        print(f"HeRo {i+1}: {1000*(end[0]-initial[i][0]):.1f} mm forward, z={end[2]:.4f} m, {len(readings)} sensors",flush=True)
        if not .015 < end[2] < .04 or (args.seconds >= 1 and end[0] <= initial[i][0] + .01):
            raise RuntimeError("Unexpected robot motion")
    if not args.headless:
        while scene.viewer.is_alive():
            scene.step()


def select(label, options, default):
    while True:
        try:
            reply = input(f"{label} ({options.start}–{options.stop-1}) [{default}]: ").strip()
            number = int(reply) if reply else default
            if number in options:
                return number
        except ValueError:
            pass
        print(f"Enter a whole number from {options.start} to {options.stop-1}.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arena", type=int, choices=range(8))
    parser.add_argument("--robots", type=int, choices=range(1, 9))
    parser.add_argument("--seconds", type=float, default=0,
                        help="Optional straight drive in seconds (0–10). Default is stationary.")
    parser.add_argument("--headless", action="store_true", help="Check the scene without opening a window")
    parser.add_argument("--plain", action="store_true", help="Use the original untextured scene")
    parser.add_argument("--snapshot", type=Path, help="Save a view of the settled arena as a PNG")
    parser.add_argument("--check", action="store_true", help="Check placement without starting Genesis")
    add_sensor_options(parser)
    args = parser.parse_args()
    spec = selected_sensor(parser, args)
    print(f"Sensor: {spec.name}" + (f" ({spec.range_mm:g} mm)" if spec.range_mm is not None else ""))
    if not 0 <= args.seconds <= 10:
        parser.error("Drive duration must be between 0 and 10 seconds")
    prompt = sys.stdin.isatty() and not (args.headless or args.check)
    if args.arena is None:
        args.arena = select("Arena number", range(8), 3) if prompt else 3
    if args.robots is None:
        args.robots = select("Number of robots", range(1, 9), 2) if prompt else 2
    print(f"Arena {args.arena}, {args.robots} robot(s)", flush=True)
    if args.check:
        print("Starting positions in metres", spawn_points(layout(args.arena), args.robots))
    else:
        run(args)


if __name__ == "__main__":
    main()
