"""Speed limit rules (docs/design.md 17.5): the logic of scripts/terrain_speed_limit.py without ROS.

The smallest limit of the active conditions wins:
  flight      the footprint box (not base_link) overlaps a gate's zone widened by flight_end along and flight_side beside it
  drop_ahead  a drop cell within drop_range of the footprint box, in the half-plane of the motion through base_link; below
              still_speed every direction
  side_back   estimated |vy| > side_vy or vx < back_vx, base frame
  restart     for restart_s after moving off from a still stretch of at least restart_still_s
  drop_stale  drop input on and no drop grid for more than drop_stale_s
  tf_stale    no pose, or its odom -> base_link stamp older than tf_stale_s, or its map -> odom stamp older than
              map_tf_stale_s
Release: the last limit is kept for release_s after the last condition ended.
Fail-safe: a condition whose limit is not finite or negative is replaced by safe_limit, the smallest configured limit
(reason 'guard'); a pose with a value that is not finite counts as no pose. The output is always finite and >= 0.
"""
import math
from collections import deque

import numpy as np

from . import gates as gates_mod

EPS = 1e-6

# the ROS node declares exactly these parameters (stairs.yaml terrain_speed_limit). [m/s], [m], [s]; max_speed = MPPI vx_max
DEFAULTS = dict(
    max_speed=0.6,min_limit=0.10, release_s=1.0, vel_window=0.3, still_speed=0.05,
    flight_limit=0.30, flight_end=1.0, flight_side=0.3,
    drop_limit=0.25, drop_range=1.5,
    side_limit=0.30, side_vy=0.10, back_vx=-0.05,
    restart_limit=0.30, restart_still_s=5.0, restart_s=2.0,
    drop_stale_limit=0.30, drop_stale_s=1.0,
    tf_stale_limit=0.25, tf_stale_s=0.5, map_tf_stale_s=0.5,
    footprint=[-0.79, 0.82, -0.31, 0.31],     # base_link box x_min, x_max, y_min, y_max [m] (profile footprint + padding + front)
)
LIMITS = ("flight_limit", "drop_limit", "side_limit", "restart_limit", "drop_stale_limit", "tf_stale_limit")


def _wrap(a):
    """[rad] -> (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


class SpeedRules:
    def __init__(self, drop_input=True, **kw):
        unknown = set(kw) - set(DEFAULTS)
        if unknown:
            raise ValueError("SpeedRules: unknown parameters %s" % sorted(unknown))
        p = dict(DEFAULTS, **kw)
        for k, v in p.items():
            if k != "footprint":
                setattr(self, k, float(v))
        self.footprint = [float(v) for v in p["footprint"]]
        if not self.max_speed > 0.0:
            raise ValueError("SpeedRules: max_speed must be > 0 (got %s)" % self.max_speed)
        if not 0.0 < self.min_limit < self.max_speed:
            raise ValueError("SpeedRules: min_limit must be in (0, max_speed) (got %s)" % self.min_limit)
        times = ("release_s", "vel_window", "restart_still_s", "restart_s", "drop_stale_s", "tf_stale_s", "map_tf_stale_s")
        bad = [k for k in p if k != "footprint" and not math.isfinite(getattr(self, k))]
        bad += [k for k in LIMITS + times + ("still_speed", "drop_range", "side_vy") if not getattr(self, k) > 0.0]
        bad += [k for k in ("flight_end", "flight_side") if getattr(self, k) < 0.0]
        if self.back_vx > 0.0:
            bad.append("back_vx")
        x0, x1, y0, y1 = self.footprint if len(self.footprint) == 4 else (0.0, 0.0, 0.0, 0.0)
        if not (x0 < x1 and y0 < y1 and all(math.isfinite(v) for v in self.footprint)):
            bad.append("footprint")
        if bad:
            raise ValueError("SpeedRules: bad %s" % ", ".join(dict.fromkeys(bad)))
        self.drop_input = bool(drop_input)
        self.safe_limit = max(self.min_limit, min(getattr(self, k) for k in LIMITS))
        self._poses = deque()             # (stamp, x, y, yaw), newest last, ~2 s
        self._still_since = None          # pose stamp
        self._restart_until = -math.inf   # node time
        self._held = 0.0                  # limit kept while released
        self._clear_t = None              # node time the conditions were first all off
        self.v = None                     # (vx, vy) base frame [m/s] of the last update, None = unknown

    def _push(self, pose):
        x, y, yaw, stamp = (float(v) for v in pose[:4])
        if self._poses and stamp <= self._poses[-1][0]:
            return
        self._poses.append((stamp, x, y, yaw))
        while self._poses and self._poses[0][0] < stamp - 2.0:
            self._poses.popleft()

    def _velocity(self):
        """(vx, vy, stamp_old, stamp_new) in the base frame, or None (history shorter than half the window)."""
        if len(self._poses) < 2:
            return None
        s1, x1, y1, yaw1 = self._poses[-1]
        old = [q for q in self._poses if s1 - q[0] >= 0.5 * self.vel_window - EPS]
        if not old:
            return None
        s0, x0, y0, yaw0 = min(old, key=lambda q: abs(s1 - q[0] - self.vel_window))
        dt = s1 - s0
        vx_m, vy_m = (x1 - x0) / dt, (y1 - y0) / dt
        yaw = yaw0 + 0.5 * _wrap(yaw1 - yaw0)          # mid-window heading: the current yaw would fake a vy in a turn
        c, s = math.cos(yaw), math.sin(yaw)
        return c * vx_m + s * vy_m, -s * vx_m + c * vy_m, s0, s1

    def _track_still(self, t, vel):
        if vel is None:
            return
        vx, vy, s0, s1 = vel
        if math.hypot(vx, vy) < self.still_speed:
            if self._still_since is None:
                self._still_since = s0
            return
        if self._still_since is not None and s1 - self._still_since >= self.restart_still_s - EPS:
            self._restart_until = t + self.restart_s
        self._still_since = None

    def _drop_ahead(self, x, y, yaw, xy):
        xy = np.asarray(xy, float).reshape(-1, 2)
        if not len(xy):
            return False
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = xy[:, 0] - x, xy[:, 1] - y
        bx, by = c * dx + s * dy, -s * dx + c * dy
        x0, x1, y0, y1 = self.footprint
        ex = np.maximum(np.maximum(x0 - bx, bx - x1), 0.0)
        ey = np.maximum(np.maximum(y0 - by, by - y1), 0.0)
        near = np.hypot(ex, ey) <= self.drop_range + EPS
        if self.v is not None and math.hypot(*self.v) >= self.still_speed:
            near &= bx * self.v[0] + by * self.v[1] >= 0.0
        return bool(near.any())

    def _tf_stale(self, t, pose):
        if pose is None:
            return True
        map_stamp = pose[4] if len(pose) > 4 else None
        return (t - float(pose[3]) > self.tf_stale_s + EPS
                or (map_stamp is not None and t - float(map_stamp) > self.map_tf_stale_s + EPS))

    def update(self, t, pose, drop_xy, gates):
        """-> (limit [m/s], reasons). limit 0.0 = no limit (nav2 NO_SPEED_LIMIT); reasons = sorted condition names, ['hold']
        while a released limit is kept.
          t        now [s] (node clock)
          pose     (x, y, yaw, stamp[, map_stamp]) of base_link in the map frame or None. stamp = odom -> base_link TF
                   [s], also differenced for the velocity; map_stamp = map -> odom TF [s], omitted or None = no separate
                   map link (stamp is then the map -> base_link stamp)
          drop_xy  (xy (N, 2) map-frame centres of the drop cells, receipt time [s]) or None (none received yet)
          gates    gate dicts (gates.gate_from_marker)"""
        if pose is not None and not all(math.isfinite(float(v)) for v in pose if v is not None):
            pose = None                       # a NaN pose would silently switch the flight and drop rules off
        active = {}
        if self._tf_stale(t, pose):
            active["tf_stale"] = self.tf_stale_limit
        if pose is not None:
            self._push(pose)
        vel = self._velocity()
        self.v = None if vel is None else (vel[0], vel[1])
        self._track_still(t, vel)
        if t < self._restart_until:
            active["restart"] = self.restart_limit
        if self.v is not None and (abs(self.v[1]) > self.side_vy + EPS or self.v[0] < self.back_vx - EPS):
            active["side_back"] = self.side_limit
        if self.drop_input and (drop_xy is None or t - float(drop_xy[1]) > self.drop_stale_s + EPS):
            active["drop_stale"] = self.drop_stale_limit
        if pose is not None:
            x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
            if any(gates_mod.box_in_zone(g, x, y, yaw, self.footprint, self.flight_end, self.flight_side, EPS) for g in gates or []):
                active["flight"] = self.flight_limit
            if self.drop_input and drop_xy is not None and self._drop_ahead(x, y, yaw, drop_xy[0]):
                active["drop_ahead"] = self.drop_limit
        broken = [k for k, v in active.items() if not (math.isfinite(v) and v >= 0.0)]
        for k in broken:
            del active[k]
        if broken:
            active["guard"] = self.safe_limit
        raw = min(active.values()) if active else None
        if raw is not None and raw >= self.max_speed - EPS:
            raw, active = None, {}            # an absolute limit >= vx_max would raise the controller's cap
        if raw is not None:
            self._held, self._clear_t = max(raw, self.min_limit), None
            return self._held, sorted(active)
        if self._held > 0.0:
            if self._clear_t is None:
                self._clear_t = t
            if t - self._clear_t < self.release_s - EPS:
                return self._held, ["hold"]
            self._held = 0.0
        return 0.0, []
