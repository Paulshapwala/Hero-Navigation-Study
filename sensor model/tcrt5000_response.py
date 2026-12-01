"""Datasheet-based TCRT5000 response using two-point Lagrange interpolation.

Distances are millimetres; output is dimensionless relative collector current.
This is a geometric response approximation, not calibrated HeRo ADC output.
"""
from bisect import bisect_left
import csv
from dataclasses import dataclass
import math
from pathlib import Path


DEFAULT_DATA = Path(__file__).resolve().parent / 'data/tcrt5000-distance-response.csv'


@dataclass(frozen=True)
class DistanceResponse:
    distances_mm: tuple[float, ...]
    responses: tuple[float, ...]

    def __post_init__(self):
        if len(self.distances_mm) < 2 or len(self.distances_mm) != len(self.responses):
            raise ValueError('At least two matching distance/response samples are required.')
        if not all(math.isfinite(v) for v in (*self.distances_mm, *self.responses)):
            raise ValueError('All samples must be finite.')
        if any(v < 0 for v in (*self.distances_mm, *self.responses)):
            raise ValueError('Distances and responses must be non-negative.')
        if any(a >= b for a, b in zip(self.distances_mm, self.distances_mm[1:])):
            raise ValueError('Sample distances must be strictly increasing.')

    @classmethod
    def from_csv(cls, path=DEFAULT_DATA):
        with Path(path).open(newline='') as source:
            rows = list(csv.DictReader(source))
        return cls(tuple(float(r['distance_mm']) for r in rows),
                   tuple(float(r['relative_collector_current']) for r in rows))

    def __call__(self, distance_mm: float, incidence_angle_deg: float = 0.0) -> float:
        """Return relative response; reject unknown distances without extrapolation.

        A ValueError outside the sampled interval means the model is undefined
        there. It does not imply a physical sensor's no-detection state.
        """
        angle = float(incidence_angle_deg)
        if not math.isfinite(angle) or not 0 <= angle <= 180:
            raise ValueError('Incidence angle must be finite and between 0 and 180 degrees.')
        d = float(distance_mm)
        if not math.isfinite(d):
            raise ValueError('Distance must be finite.')
        lo, hi = self.distances_mm[0], self.distances_mm[-1]
        if not lo <= d <= hi:
            raise ValueError(f'Distance {d:g} mm is outside the modelled interval '
                             f'[{lo:.6f}, {hi:.6f}] mm; extrapolation is undefined.')
        right = bisect_left(self.distances_mm, d)
        if self.distances_mm[right] == d:
            normal_response = self.responses[right]
        else:
            left = right - 1
            d1, d2 = self.distances_mm[left], self.distances_mm[right]
            f1, f2 = self.responses[left], self.responses[right]
            normal_response = f1 + (d - d1) / (d2 - d1) * (f2 - f1)
        # Assumed diffuse incidence response, separate from sensor field of view.
        # Explicitly zero grazing/back-facing returns to avoid cos(pi/2) roundoff.
        factor = math.cos(math.radians(angle)) if angle < 90 else 0.0
        return normal_response * factor


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('distance_mm', type=float, help='Distance in millimetres')
    parser.add_argument('--angle-deg', type=float, default=0.0,
                        help='Unsigned incidence angle from facing surface normal (default: 0)')
    args = parser.parse_args()
    try:
        value = DistanceResponse.from_csv()(args.distance_mm, args.angle_deg)
    except ValueError as error:
        parser.error(str(error))
    angle_label = f', incidence {args.angle_deg:g} deg' if args.angle_deg else ''
    print(f'{args.distance_mm:g} mm{angle_label} -> {value:.6f} relative collector current')
