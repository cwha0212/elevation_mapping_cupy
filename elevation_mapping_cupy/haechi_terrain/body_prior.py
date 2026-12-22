"""Ground under the robot's body for elevation_mapping_node's standing prior (body_prior). numpy only, no ROS:
tests/test_body_prior.py tests it.

The lidars never see under the body, so the mapper writes the ground the robot stands on there. That ground is the plane
of the body, tilted with it, through the point sensor_height straight below the sensor:

    z(x, y) = sensor z - sensor_height - (n_x dx + n_y dy) / n_z

with n the body's z axis in the map frame and (dx, dy) the cell's offset from the sensor. On level ground n = (0, 0, 1) and
this is the flat sensor z - sensor_height of before. The point below the sensor keeps that height whatever the tilt, so the
drop filter's robot level (elevation + sensor_height, a vertical offset) is unchanged.

Why tilted (Isaac runs g2r114 / g2r115, 2026-12-12): flat at the sensor's ground, the prior under a robot pitched 20-28 deg
on a flight hung 0.3 m above the treads at its nose. The drop filter took the nose as an edge of the robot's surface, walked
across the unseen treads ahead to the floor at the foot, 0.3-0.5 m lower, and wrote a drop band there. Outside the stairs
lane the band went into the drop memory and closed the foot of the flight: the robot stopped on the stairs for good. The
same plateau stood 0.30 m below a 21.5 deg ramp at the front and 0.21 m above it at the rear (map of 2026-11-23).
"""
import numpy as np

# Below this n_z (a tilt of more than 60 deg: the robot is falling or lying on its side) the plane is held at 60 deg: the
# division must stay finite, and no ground under a robot in that state is worth more than a bounded guess.
MIN_NZ = 0.5


def plane_heights(dx, dy, rot, sensor_height):
    """Ground heights [m] relative to the sensor z for cells at offsets dx, dy [m] (map frame, any shape) from the sensor,
    under a body with rotation matrix rot (3 x 3, body -> map) and the sensor sensor_height [m] above the ground."""
    rot = np.asarray(rot, dtype=np.float64)
    nx, ny, nz = float(rot[0, 2]), float(rot[1, 2]), float(rot[2, 2])
    if not (np.isfinite(nx) and np.isfinite(ny) and np.isfinite(nz)):
        nx, ny, nz = 0.0, 0.0, 1.0           # no attitude: the flat plane of before
    elif nz < MIN_NZ:
        h = np.hypot(nx, ny)                 # tilt held at 60 deg in the same direction (flat when there is none)
        k = np.sqrt(1.0 - MIN_NZ ** 2) / h if h > 1e-9 else 0.0
        nx, ny, nz = nx * k, ny * k, MIN_NZ
    dx = np.asarray(dx, dtype=np.float64)
    dy = np.asarray(dy, dtype=np.float64)
    return -float(sensor_height) - (nx * dx + ny * dy) / nz
