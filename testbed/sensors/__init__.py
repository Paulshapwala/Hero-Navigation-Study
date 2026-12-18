"""Swappable eight-channel observations. Legacy optics are loaded only on request."""
from dataclasses import dataclass
from math import isfinite
import sys
from ..physics import ROOT
from .sensor_bank import PlanarBank
from .hero import hero
from .ideal import ideal

RESPONSES = {"hero": hero, "ideal": ideal}


@dataclass(frozen=True)
class SensorSpec:
    name: str = "legacy"
    range_mm: float | None = None

    def __post_init__(self):
        if self.name not in ("legacy", *RESPONSES):
            raise ValueError(f"Unknown sensor: {self.name}")
        if self.range_mm is not None:
            if self.name != "ideal":
                raise ValueError("--range-mm applies only to --sensor ideal")
            if not isfinite(self.range_mm) or self.range_mm <= 0:
                raise ValueError("Range must be finite and positive")

    def attach(self, scene, robots, config, boxes):
        if self.name == "legacy":
            path = str(ROOT / "sensor model")
            if path not in sys.path:
                sys.path.insert(0, path)
            from genesis_ir import GenesisIRBank
            return [GenesisIRBank(scene, robot, config) for robot in robots]
        limit = (self.range_mm if self.range_mm is not None else 200.) / 1000
        return [PlanarBank(robot, robots, boxes, config["sensors"], RESPONSES[self.name], limit)
                for robot in robots]


def add_sensor_options(parser):
    parser.add_argument("--sensor", choices=("legacy", *RESPONSES), default="legacy",
                        help="legacy optics (default), hero inverse square, or ideal range")
    parser.add_argument("--range-mm", type=float, help="Ideal sensor cutoff in mm (default 200)")


def selected_sensor(parser, args):
    try:
        return SensorSpec(args.sensor, args.range_mm)
    except ValueError as error:
        parser.error(str(error))
