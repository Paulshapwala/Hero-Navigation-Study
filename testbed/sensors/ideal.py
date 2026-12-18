"""Ideal distance with a linear proximity score."""


def ideal(distance, limit):
    """Perfect clipped range and a linear proximity score for signal-based policies."""
    if distance > limit + 1e-12:
        return dict(status="no_detection", relative_signal=0., distance_m=None)
    measured = min(distance, limit)
    return dict(status="signal", relative_signal=1. - measured / limit, distance_m=measured)
