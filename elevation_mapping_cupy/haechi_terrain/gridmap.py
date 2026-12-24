"""grid_map_msgs/GridMap layers as numpy arrays. Plain python + numpy, no ROS."""
import numpy as np


def gridmap_layer(m, name):
    """grid_map_msgs/GridMap (duck-typed: layers, data[].layout.dim / .data, info.resolution, info.pose.position) -> the
    layer `name` as (z float32 (h, w) with row = y and column = x ascending, (x0, y0) lower-left corner [m], res [m]), or
    None when the message has no such layer. Layout as this repo's mapper publishes it and terrain_prior_recorder reads it:
    data reshaped to (dim[0].size, dim[1].size), index (0, 0) = the +x/+y corner."""
    layers = list(m.layers)
    if name not in layers:
        return None
    d = m.data[layers.index(name)]
    h, w = d.layout.dim[0].size, d.layout.dim[1].size
    res = float(m.info.resolution)
    z = np.asarray(d.data, np.float32).reshape(h, w)[::-1, ::-1]
    return z, (m.info.pose.position.x - 0.5 * w * res, m.info.pose.position.y - 0.5 * h * res), res
