#
# Unit tests for haechi_terrain.body_prior (the mapper's standing prior, tilted with the body).
#
#   cd <package dir> && python3 -m unittest discover -s tests -v
#
import math
import unittest

import numpy as np

from haechi_terrain.body_prior import MIN_NZ, plane_heights


def _rot(roll=0.0, pitch=0.0, yaw=0.0):
    """body -> map rotation, Z-Y-X (yaw, pitch, roll); pitch > 0 = nose down (ROS: positive about +y)."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


class BodyPriorTest(unittest.TestCase):
    def test_level_is_the_flat_prior(self):
        dx, dy = np.meshgrid(np.linspace(-0.8, 0.8, 9), np.linspace(-0.3, 0.3, 5))
        np.testing.assert_allclose(plane_heights(dx, dy, np.eye(3), 0.74), -0.74)

    def test_nose_down_on_a_flight(self):
        # 21.8 deg (0.12 / 0.30 stairs) nose down, heading +x: the nose 0.8 m ahead lies 0.8 tan(21.8) = 0.32 m lower,
        # the tail as much higher, the point under the sensor stays at -0.74, sideways nothing changes
        r = _rot(pitch=math.atan2(0.12, 0.30))
        z = plane_heights(np.array([0.8, -0.8, 0.0, 0.0]), np.array([0.0, 0.0, 0.0, 0.3]), r, 0.74)
        np.testing.assert_allclose(z, [-0.74 - 0.32, -0.74 + 0.32, -0.74, -0.74], atol=1e-9)

    def test_heading_and_roll(self):
        # the same pitch with the robot heading +y: the slope runs along y; a roll tilts the plane sideways
        r = _rot(pitch=0.3, yaw=math.pi / 2)
        z = plane_heights(np.array([0.0, 1.0]), np.array([1.0, 0.0]), r, 0.74)
        np.testing.assert_allclose(z, [-0.74 - math.tan(0.3), -0.74], atol=1e-9)
        r = _rot(roll=0.2)
        z = plane_heights(np.array([0.0]), np.array([0.3]), r, 0.74)
        self.assertAlmostEqual(float(z[0]), -0.74 + 0.3 * math.tan(0.2), places=9)

    def test_extreme_tilt_is_held(self):
        # past 60 deg the plane is held at 60 deg in the same direction; no attitude -> flat; finite everywhere
        z = plane_heights(np.array([1.0]), np.array([0.0]), _rot(pitch=1.4), 0.74)
        self.assertAlmostEqual(float(z[0]), -0.74 - math.tan(math.acos(MIN_NZ)), places=9)
        z = plane_heights(np.array([1.0]), np.array([0.0]), _rot(roll=math.pi), 0.74)
        self.assertAlmostEqual(float(z[0]), -0.74, places=9)
        z = plane_heights(np.array([1.0]), np.array([0.0]), np.full((3, 3), np.nan), 0.74)
        self.assertAlmostEqual(float(z[0]), -0.74, places=9)


if __name__ == "__main__":
    unittest.main()
