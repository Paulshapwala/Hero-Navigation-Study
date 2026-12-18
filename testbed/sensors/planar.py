"""Intersect 2D rays with walls and robot shells. Return distances in metres, infinity on a miss."""
import numpy as np


def first_hits(origins, directions, low, high, centers, radius):
    """Nearest forward intersections of unit rays with wall boxes and other robots."""
    hits = np.full(len(origins), np.inf)
    if len(low):
        delta = origins[:, None, :]
        rays = directions[:, None, :]
        parallel = np.abs(rays) < 1e-12
        divisor = np.where(parallel, 1., rays)
        a, b = (low - delta) / divisor, (high - delta) / divisor
        outside = (parallel & ((delta < low) | (delta > high))).any(axis=2)
        enter = np.maximum(0., np.where(parallel, -np.inf, np.minimum(a,b)).max(axis=2))
        leave = np.where(parallel, np.inf, np.maximum(a,b)).min(axis=2)
        hits = np.where(~outside & (leave >= enter), enter, np.inf).min(axis=1)
    for center in centers:
        offset = center - origins
        along = (offset * directions).sum(axis=1)
        across = offset[:,0] * directions[:,1] - offset[:,1] * directions[:,0]
        disc = radius**2 - across**2
        half = np.sqrt(np.maximum(disc, 0.))
        valid = (disc >= 0.) & (along + half >= 0.)
        hits = np.minimum(hits, np.where(valid, np.maximum(0., along-half), np.inf))
    return hits
