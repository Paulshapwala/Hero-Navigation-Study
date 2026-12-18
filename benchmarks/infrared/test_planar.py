"""Deterministic observation checks without starting Genesis."""
import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from testbed.arena import layout
from testbed.sensors import SensorSpec
from testbed.sensors.hero import hero
from testbed.sensors.ideal import ideal
from testbed.sensors.planar import first_hits


class Sensors(unittest.TestCase):
    def test_raw_distances(self):
        origins = np.array([[1., 2.], [1., 2.]])
        directions = np.array([[.6, .8], [-1., 0.]])
        hits = first_hits(origins, directions, np.array([[1.3, 2.3]]),
                          np.array([[1.4, 2.5]]), [], .036)
        self.assertEqual(hits.shape, (2,))
        self.assertAlmostEqual(hits[0], .5)
        self.assertEqual(hits[1], math.inf)

    def test_response(self):
        self.assertEqual(hero(.005,.2)["distance_m"], .01)
        self.assertAlmostEqual(hero(.05,.2)["relative_signal"], 4*hero(.1,.2)["relative_signal"])
        self.assertAlmostEqual(hero(.2,.2)["relative_signal"], .0025)
        self.assertEqual(ideal(.1,.2)["relative_signal"], .5)
        for model in (hero, ideal):
            self.assertEqual(model(.2,.2)["status"], "signal")
            for d in (.2001, math.inf):
                self.assertEqual(model(d,.2)["status"], "no_detection")
                self.assertIsNone(model(d,.2)["distance_m"])

    def test_options(self):
        for model, limit in [("hero",100),("legacy",100),("unknown",None),
                             ("ideal",0),("ideal",math.inf),("ideal",math.nan)]:
            with self.assertRaises(ValueError):
                SensorSpec(model, limit)

    @patch("testbed.sensors.sensor_bank.pose", side_effect=lambda robot: robot)
    def test_geometry(self, _):
        cfg = json.loads((ROOT/"hero-model/sensors.json").read_text())
        r = [0.,0.,.025,0.]
        other = [.15,0.,.025,0.]
        boxes = np.array([[.21,0.,.02,1.],[-.1,0.,.02,1.]])
        bank = SensorSpec("hero").attach(None,[r,other],cfg,boxes)[0]
        self.assertEqual(len(bank.read()), 8)
        self.assertAlmostEqual(bank.read()["P6"]["distance_m"], .07965733, places=5)
        other[0] = .6
        self.assertAlmostEqual(bank.read()["P6"]["distance_m"], .2-.034195211)
        r[3] = math.pi/2
        self.assertIsNone(bank.read()["P6"]["distance_m"])
        r[3] = math.pi
        self.assertAlmostEqual(bank.read()["P6"]["distance_m"], .09-.034195211)

    @patch("testbed.sensors.sensor_bank.pose", side_effect=lambda robot: robot)
    def test_arena_7_corridor(self, _):
        cfg = json.loads((ROOT/"hero-model/sensors.json").read_text())
        r = [0.,0.,.025,-math.pi/2]
        boxes = layout(7)
        def read(spec):
            return spec.attach(None,[r],cfg,boxes)[0].read()
        for key in ("P5","P2"):
            self.assertIsNone(read(SensorSpec("hero"))[key]["distance_m"])
            self.assertAlmostEqual(read(SensorSpec("ideal",250))[key]["distance_m"], .216, delta=.001)
        r[0] = .05
        self.assertAlmostEqual(read(SensorSpec("hero"))["P5"]["distance_m"], .166, delta=.001)


if __name__ == "__main__":
    unittest.main()
