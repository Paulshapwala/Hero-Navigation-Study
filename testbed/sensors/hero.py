"""HeRo approximation with a normalized inverse-square response."""


def hero(distance, limit):
    """Normalize inverse-square intensity to 1 at 10 mm, with near saturation."""
    if distance > limit + 1e-12:
        return dict(status="no_detection", relative_signal=0., distance_m=None)
    measured = max(.01, min(distance, limit))
    return dict(status="signal", relative_signal=(.01 / measured)**2, distance_m=measured)
