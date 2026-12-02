import math
import unittest

import numpy as np

from rgbd_esdf_nav.metrics import OdometryMetrics, samples, slice_stats
from rgbd_esdf_nav.simulation import Renderer, advance, blocked, room


class SimulationTests(unittest.TestCase):
    def test_obstacle_depth_and_color(self):
        renderer = Renderer(width=161, height=121)
        depth, rgb = renderer.render((0, 0, 0), room())
        self.assertEqual(depth.shape, (121, 161))
        self.assertAlmostEqual(float(depth[60, 80]), 1.45, places=5)
        np.testing.assert_array_equal(rgb[60, 80], [220, 120, 55])
        self.assertEqual(renderer.render((0, 0, 0), room(False))[0][60, 80], 0)

    def test_forward_depth_is_camera_z_even_off_axis(self):
        r = Renderer(width=161, height=121)
        depth, _ = r.render((2, 0, 0), room(False))
        self.assertAlmostEqual(float(depth[60, 90]), 4.0)

    def test_rotated_camera_hits_obstacle(self):
        r = Renderer(width=161, height=121)
        depth, _ = r.render((1.6, -1, math.pi / 2), room())
        self.assertAlmostEqual(float(depth[60, 80]), .7, places=5)

    def test_drive_stops_at_contact(self):
        pose, contact = advance((1.20, 0, 0), .40, 0, .1, .22, room())
        self.assertTrue(contact)
        self.assertAlmostEqual(pose[0], 1.20)
        self.assertFalse(blocked(0, 0, .22, room()))

    def test_example_goals_clear_of_geometry(self):
        import json
        from pathlib import Path
        goals = json.loads((Path(__file__).resolve().parents[1] / 'config/goals.json').read_text())
        for goal in goals:
            self.assertFalse(blocked(goal['x'], goal['y'], .22, room()))


class MetricsTests(unittest.TestCase):
    def test_slice_ignores_unknown_and_nonfinite(self):
        result = slice_stats([123., -.1, 0., .5, float('nan'), float('inf')], 3, 2, .05, 123.)
        self.assertEqual(result['known_cells'], 3)
        self.assertEqual(result['nonpositive_cells'], 2)
        self.assertAlmostEqual(result['known_area_m2'], .0075)

    def test_malformed_grid_fails(self):
        with self.assertRaises(ValueError):
            slice_stats([1.], 2, 2, .05, -1000.)

    def test_percentiles_and_empty(self):
        self.assertEqual(samples([])['p95'], None)
        self.assertAlmostEqual(samples([1, 2, 3])['median'], 2.)
        self.assertAlmostEqual(samples([1, 2, 3])['p95'], 2.9)

    def test_odometry_rejects_jumps_and_frame_changes(self):
        trace = OdometryMetrics()
        for point in [(0., 0., 'odom'), (.1, .1, 'odom'), (1., 1., 'odom'),
                      (1., 1., 'map'), (1., 1.2, 'map')]:
            trace.add(*point)
        self.assertEqual(trace.jumps, 2)
        self.assertAlmostEqual(trace.distance, math.sqrt(.02) + .2)


if __name__ == '__main__':
    unittest.main()
