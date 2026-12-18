"""Transform the eight mounts into world rays and apply a response to each distance."""
import math
import numpy as np

from ..physics import pose
from .planar import first_hits


class PlanarBank:
    def __init__(self, robot, robots, boxes, mounts, response, limit):
        self.robot = robot
        self.others = [r for r in robots if r is not robot]
        self.low = boxes[:, :2] - boxes[:, 2:] / 2
        self.high = boxes[:, :2] + boxes[:, 2:] / 2
        self.names = [s["reference"] for s in mounts]
        self.origins = np.array([s["xyz_m"][:2] for s in mounts])
        self.directions = np.array([s["direction_unit_vector"][:2] for s in mounts])
        self.directions /= np.linalg.norm(self.directions, axis=1, keepdims=True)
        self.response, self.limit = response, limit

    def read(self):
        x, y, _, yaw = pose(self.robot)
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c, s], [-s, c]])
        centers = [np.array(pose(r)[:2]) for r in self.others]
        # Main shell radius in hero-model/hero.urdf. Ignore wheels and protrusions.
        hits = first_hits(self.origins @ rotation + [x,y], self.directions @ rotation,
                          self.low, self.high, centers, .0361482459718)
        return {name: self.response(float(distance), self.limit)
                for name, distance in zip(self.names, hits, strict=True)}
