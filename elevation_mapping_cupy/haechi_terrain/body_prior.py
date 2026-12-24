"""Ground under the robot's body for elevation_mapping_node's standing prior: the lidars never see there.

It is the plane of the body, tilted with it: a flat one hangs above the treads at the nose of a robot pitched on a flight, and
the drop filter reads that as a drop edge. The point below the sensor stays at sensor z - sensor_height whatever the tilt:
the drop filter's robot level (elevation + sensor_height) relies on it.
"""
import numpy as np

MIN_NZ = 0.5       # cos 60 deg: beyond that tilt (falling, lying) the plane is held there, the division must stay finite


def plane_heights(dx, dy, rot, sensor_height):
    """Ground heights [m] relative to the sensor z for cells at offsets dx, dy [m] (map frame, any shape) from the sensor;
    rot 3 x 3, body -> map; sensor_height [m] above the ground."""
    rot = np.asarray(rot, dtype=np.float64)
    nx, ny, nz = float(rot[0, 2]), float(rot[1, 2]), float(rot[2, 2])
    if not (np.isfinite(nx) and np.isfinite(ny) and np.isfinite(nz)):
        nx, ny, nz = 0.0, 0.0, 1.0           # no attitude: flat
    elif nz < MIN_NZ:
        h = np.hypot(nx, ny)
        k = np.sqrt(1.0 - MIN_NZ ** 2) / h if h > 1e-9 else 0.0
        nx, ny, nz = nx * k, ny * k, MIN_NZ
    dx = np.asarray(dx, dtype=np.float64)
    dy = np.asarray(dy, dtype=np.float64)
    return -float(sensor_height) - (nx * dx + ny * dy) / nz
