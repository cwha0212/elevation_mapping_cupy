import numpy as np


def gridmap_layer(m, name):
    """Layer of a grid_map_msgs/GridMap (duck-typed) as (z float32 (h, w) with row = y and column = x ascending, (x0, y0)
    lower-left corner [m], res [m]), or None without such a layer. Layout as this repo's mapper publishes it: index (0, 0) =
    the +x/+y corner."""
    layers = list(m.layers)
    if name not in layers:
        return None
    d = m.data[layers.index(name)]
    h, w = d.layout.dim[0].size, d.layout.dim[1].size
    res = float(m.info.resolution)
    z = np.asarray(d.data, np.float32).reshape(h, w)[::-1, ::-1]
    return z, (m.info.pose.position.x - 0.5 * w * res, m.info.pose.position.y - 0.5 * h * res), res
