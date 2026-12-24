"""terrain_global_node /terrain/global_grid/reset (called with the elevation map's clear_map)."""
import importlib.util
import os
import types
import unittest

import numpy as np


def load_cls():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts", "terrain_global_node.py")
    spec = importlib.util.spec_from_file_location("terrain_global_node", path)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, "merged")][0]


class Reset(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import rclpy  # noqa: F401
        except ImportError:
            raise unittest.SkipTest("rclpy not available")
        cls.Node = load_cls()

    def node(self, dmem):
        n = self.Node.__new__(self.Node)                    # the reset only: no node, no ROS
        n.terr = np.array([[99, 0], [-1, 40]], np.int8)
        n.seen = np.array([[5.0, 6.0], [0.0, 7.0]])
        n.lseen = np.array([[5.0, np.nan], [np.nan, np.nan]])
        n.prior = np.array([[89, -1], [30, 0]], np.int8)
        n.dmem = dmem
        n.get_logger = lambda: types.SimpleNamespace(info=lambda *a, **k: None)
        return n

    def test_forgets_the_live_terrain_and_the_drop_memory_and_keeps_the_prior(self):
        resets = []
        n = self.node(types.SimpleNamespace(reset=lambda: resets.append(1)))
        prior = n.prior.copy()
        res = n.on_reset(None, types.SimpleNamespace())
        self.assertTrue(res.success)
        self.assertTrue((n.terr == -1).all())
        self.assertTrue((n.seen == 0.0).all())
        self.assertTrue(np.isnan(n.lseen).all())
        self.assertEqual(len(resets), 1)
        np.testing.assert_array_equal(n.prior, prior)

    def test_without_a_map_or_a_drop_guard_it_still_answers(self):
        n = self.node(None)
        n.terr = None
        self.assertTrue(n.on_reset(None, types.SimpleNamespace()).success)


if __name__ == "__main__":
    unittest.main()
