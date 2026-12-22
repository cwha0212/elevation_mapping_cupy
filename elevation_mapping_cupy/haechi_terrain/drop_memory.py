"""Map-frame memory of drop edges for the drop guard (docs/design.md section 5). numpy only, no ROS: terrain_global_node
feeds it, tests/test_drop_guard.py tests it.

A drop edge is visible only while the robot looks over it: the ground beyond is a LiDAR shadow, unknown to the local map, so
the live detection loses the edge as soon as the robot turns away or comes too close to see past it. The memory keeps the
edge on the /map grid the global costmap plans on and hands a crop of it back to terrain_grid_node.

Input: terrain_grid_node's /terrain/drop_grid, an int8 OccupancyGrid of the local window in the map frame,
  100  live drop outside the stairs lane: a vote       50  drop inside the stairs lane: local only, never remembered
    0  level ground re-observed: release evidence      -1  nothing known
with the robot (lidar_frame) z in info.origin.position.z for the z-jump check.

Per /map cell (a coarser /map cell aggregates its drop-grid sub-cells: one 100 sub-cell makes it drop evidence):
  - confirm: confirm_votes frames with drop evidence within confirm_window_s. Noise of 1-4 frames never confirms; the live
    drop protects the robot locally in the meantime.
  - release: release_votes frames of level evidence without drop evidence in between. A shadow stays unknown and never
    releases; only ground seen flat again does.
  - z jump (SLAM correction, relocalisation): a z step >= jump_dz faster than jump_rate drops the candidate votes and holds
    confirmations for jump_hold_s, since every live drop right after a jump is measured against a shifted map. Confirmed
    cells stay; release stays allowed.
  - a grid stamped no later than the latest one seen carries no new measurement (the mapper re-sends its map at its own
    rate, stamped with its last sensor input): it does not vote, so a stalled sensor cannot confirm on one map state.
  - time going backwards by more than back_tol_s: the grid is ignored (one late or wrong stamp must not cost the walls).
    Only when back_frames grids in a row are in the past (bag loop, sim reset) the clock restarts: candidates and timers
    go, CONFIRMED CELLS STAY. They leave by level re-observation, forget_s or reset() only.
  - forget_s > 0: a confirmed cell without drop evidence for forget_s is released (swept once per second); 0 = never.
Deliberately absent: the terrain memory's "unknown inside the window clears" rule (the shadow beyond an edge is unknown by
nature) and any automatic release of a pocket that encloses the robot (an operator reset is safer than freeing a real edge).

Times are stored as float32 seconds after the first update: float32 of an epoch stamp resolves only 128 s.
"""
import math

import numpy as np

DROP, LANE, LEVEL = 100, 50, 0             # /terrain/drop_grid values (-1 = nothing); LANE never votes
CONFIRMED, CANDIDATE, NONE = 100, 30, -1   # crop() values


def far_live_drops(X, Y, drop, dx, dy, dres, radius):
    """Which points (cell centres X, Y [m], any shape) lie on a live drop of the drop grid `drop` (int8, row = y, origin
    dx, dy [m], resolution dres [m]; DROP or LANE) farther than `radius` from that grid's centre (= the robot).
    The memory believes drop evidence only within its judge_radius: from farther a ramp going down hides behind its own
    crest and reads as a drop. terrain_global_node uses this for the same cells of the local grid it merges: out there
    a live drop is a cost in the global grid, not a wall, so the planner may still route towards it (the local costmap
    keeps it lethal at any range). radius <= 0: nothing is far."""
    X = np.asarray(X, dtype=np.float64)
    Y = np.asarray(Y, dtype=np.float64)
    far = np.zeros(X.shape, bool)
    if not radius > 0.0:
        return far
    i = np.floor((Y - dy) / dres).astype(np.int64)
    j = np.floor((X - dx) / dres).astype(np.int64)
    inside = (i >= 0) & (i < drop.shape[0]) & (j >= 0) & (j < drop.shape[1])
    far[inside] = drop[i[inside], j[inside]] >= LANE
    cx = dx + 0.5 * drop.shape[1] * dres
    cy = dy + 0.5 * drop.shape[0] * dres
    return far & (np.hypot(X - cx, Y - cy) > radius)


class DropMemory:
    """Drop votes on a fixed grid: the /map (origin ox, oy [m], res [m], width x height cells, row = y)."""

    def __init__(self, ox, oy, res, width, height, judge_radius=4.0, confirm_votes=5, confirm_window_s=2.0,
                 release_votes=5, jump_dz=0.15, jump_rate=1.0, jump_hold_s=10.0, forget_s=0.0, back_tol_s=1.0,
                 back_frames=10):
        """back_tol_s: the drop grid's stamp is the elevation map's, i.e. its latest input (point cloud OR camera score,
        elevation_mapping_node), and a camera frame processed after a newer cloud steps it back by its latency. Only a
        step back larger than this is a stamp from the past; back_frames of them in a row are a bag loop / sim reset and
        restart the clock (confirmed cells are kept)."""
        self.ox, self.oy, self.res = float(ox), float(oy), float(res)
        self.width, self.height = int(width), int(height)
        self.judge_radius = float(judge_radius)            # m around the drop grid's centre (= the robot); <= 0 = all of it
        self.confirm_votes, self.release_votes = int(confirm_votes), int(release_votes)
        self.confirm_window_s = float(confirm_window_s)
        self.jump_dz, self.jump_rate, self.jump_hold_s = float(jump_dz), float(jump_rate), float(jump_hold_s)
        self.forget_s, self.back_tol_s = float(forget_s), float(back_tol_s)
        self.back_frames = max(1, int(back_frames))
        if not self.res > 0.0 or self.width < 0 or self.height < 0:
            raise ValueError("drop memory: bad grid %dx%d @ %r m" % (self.width, self.height, res))
        # the counters are uint8 and saturate at 255: a threshold above that could never be reached
        if not (1 <= self.confirm_votes <= 255 and 1 <= self.release_votes <= 255):
            raise ValueError("drop memory: confirm_votes %d / release_votes %d outside 1..255" % (self.confirm_votes, self.release_votes))
        if not (self.confirm_window_s > 0.0 and self.jump_dz > 0.0 and self.jump_rate >= 0.0 and self.jump_hold_s >= 0.0
                and self.forget_s >= 0.0 and self.back_tol_s >= 0.0):
            raise ValueError("drop memory: confirm_window_s and jump_dz must be > 0, jump_rate, jump_hold_s, forget_s and "
                             "back_tol_s >= 0")
        shape = (self.height, self.width)                  # 11 B per cell: 29 MB for a 2.6 M cell /map
        self.votes = np.zeros(shape, np.uint8)             # drop frames in the current confirm window
        self.rel = np.zeros(shape, np.uint8)               # level frames since the last drop evidence
        self.confirmed = np.zeros(shape, bool)             # the memory: terrain_global_node publishes it as 100
        self.t_first = np.zeros(shape, np.float32)         # s after t0: first vote of the current window
        self.t_last = np.zeros(shape, np.float32)          # s after t0: last drop evidence (forget_s)
        # flat views of the same memory: every per-message write is fancy indexing on the touched cells only
        self._votes, self._rel, self._conf = self.votes.reshape(-1), self.rel.reshape(-1), self.confirmed.reshape(-1)
        self._tf, self._tl = self.t_first.reshape(-1), self.t_last.reshape(-1)
        self._clear_clock()

    def _clear_clock(self):
        self._t0 = None                  # stamp [s] of the first update; stored times are relative to it
        self._t_seen = None              # latest stamp seen (time-goes-backwards check)
        self._back_n = 0                 # grids in a row stamped more than back_tol_s in the past
        self._z_prev = self._t_z = None  # last finite robot z and its stamp (z-jump check)
        self._hold_until = -math.inf     # stamp until which drop evidence does not vote
        self._t_forget = None            # stamp of the last forget_s sweep

    def _restart_clock(self):
        """Stamps restarted (bag loop, sim reset): votes, release runs and timers refer to the old clock and go. The
        confirmed cells stay: forgetting a wall is the one thing this must not do by itself."""
        self.votes[:] = 0
        self.rel[:] = 0
        self.t_first[:] = 0.0
        self.t_last[:] = 0.0
        self._clear_clock()

    def reset(self):
        """Forget everything: votes, confirmed cells, the z-jump hold and the clock (the next update starts a new t0)."""
        self.votes[:] = 0
        self.rel[:] = 0
        self.confirmed[:] = False
        self.t_first[:] = 0.0
        self.t_last[:] = 0.0
        self._clear_clock()

    def update(self, grid, gox, goy, gres, robot_z, t):
        """Vote one drop grid (int8 h x w, row = y, lower-left corner gox, goy [m], cell gres [m]) stamped t [s], with the
        robot at robot_z [m] (NaN: no jump check this frame). Only the cells the grid reports are touched (np.unique +
        np.bincount); the whole map is visited only on a z jump (candidates dropped) and by the 1 Hz forget_s sweep.

        Returns {drop, level, confirmed_new, released, jump, frozen, dz, dt, cleared, skipped}: map cells with drop / level
        evidence in this grid, cells newly confirmed / released (forget_s included), a z jump in this frame, confirmations
        on hold, the z step [m] and time step [s] of the jump check (NaN when skipped), whether stamps staying in the past
        restarted the clock before this grid was voted (confirmed cells kept), and whether the grid was not voted at all
        (no newer than the latest one seen, or a stamp from the past)."""
        t = float(t)
        out = dict(drop=0, level=0, confirmed_new=0, released=0, jump=False, frozen=False, dz=math.nan, dt=math.nan,
                   cleared=False, skipped=False)
        if self._t_seen is not None and t < self._t_seen - self.back_tol_s:
            self._back_n += 1
            if self._back_n < self.back_frames:
                out["skipped"] = True                      # one stamp from the past (or after one from the future)
                return out
            self._restart_clock()                          # bag loop / sim reset: the stored times mean nothing now
            out["cleared"] = True
        elif self._t_seen is not None and t <= self._t_seen:
            self._back_n = 0
            out["skipped"] = True                          # the same map state again: no new measurement, no vote
            return out
        else:
            self._back_n = 0
        if self._t0 is None:
            self._t0 = t
        self._t_seen = t if self._t_seen is None else max(self._t_seen, t)
        self._check_jump(float(robot_z), t, out)
        frozen = t < self._hold_until
        out["frozen"] = frozen
        now = np.float32(t - self._t0)

        cells, n_drop, n_level = self._evidence(np.asarray(grid), float(gox), float(goy), float(gres))
        drop = cells[n_drop > 0]
        level = cells[(n_drop == 0) & (n_level > 0)]
        out["drop"], out["level"] = int(drop.size), int(level.size)
        if drop.size:
            # Drop evidence always breaks a release run and refreshes forget_s, also during a hold: after a jump it may be
            # false, but it can only keep an existing wall, never create one. It votes only outside the hold.
            self._rel[drop] = 0
            self._tl[drop] = now
            if not frozen:
                out["confirmed_new"] = self._vote(drop, now)
        if level.size:
            out["released"] += self._release(level)
        if self.forget_s > 0.0 and (self._t_forget is None or t - self._t_forget >= 1.0):
            self._t_forget = t
            out["released"] += self._forget(now)
        return out

    def _check_jump(self, z, t, out):
        if not math.isfinite(z):
            return                                         # no z this frame: skip the check, keep the last good sample
        if self._z_prev is not None:
            dz, dt = abs(z - self._z_prev), t - self._t_z
            out["dz"], out["dt"] = dz, dt
            # A step of jump_dz faster than jump_rate: a pose correction jumps, a walked stair does not
            # (0.17 m in 0.5 s = 0.34 m/s). dt is clamped: a stamp a little back in time (see back_tol_s) is no rate.
            if dz >= self.jump_dz and dz >= self.jump_rate * max(dt, 0.0):
                self._hold_until = t + self.jump_hold_s
                self.votes[:] = 0                          # the candidates were measured against the old pose
                out["jump"] = True
        self._z_prev, self._t_z = z, t

    def _evidence(self, g, gox, goy, gres):
        """Map cells (flat indices) this grid has evidence for, with their counts of drop (100) and level (0) sub-cells."""
        r, c = np.nonzero((g == DROP) | (g == LEVEL))
        x = gox + (c + 0.5) * gres
        y = goy + (r + 0.5) * gres
        ok = np.ones(r.size, bool)
        if self.judge_radius > 0.0:
            # believe only the inner disc around the window centre (= the robot), like the terrain memory's judge_radius:
            # the outer ring is seen at grazing angles and its edges are the least certain
            cx = gox + 0.5 * g.shape[1] * gres
            cy = goy + 0.5 * g.shape[0] * gres
            ok = (x - cx) ** 2 + (y - cy) ** 2 <= self.judge_radius ** 2
        gi = np.floor((y - self.oy) / self.res).astype(np.int64)
        gj = np.floor((x - self.ox) / self.res).astype(np.int64)
        ok &= (gi >= 0) & (gi < self.height) & (gj >= 0) & (gj < self.width)
        if not ok.any():
            none = np.zeros(0, np.int64)
            return none, none, none
        cells, inv = np.unique(gi[ok] * self.width + gj[ok], return_inverse=True)
        inv = inv.reshape(-1)
        is_drop = g[r[ok], c[ok]] == DROP
        return cells, np.bincount(inv[is_drop], minlength=cells.size), np.bincount(inv[~is_drop], minlength=cells.size)

    def _vote(self, cells, now):
        v = self._votes[cells]
        tf = self._tf[cells]
        # a new window starts at the first vote, or when the window's first vote is older than confirm_window_s
        start = (v == 0) | (now - tf > self.confirm_window_s)
        v = np.where(start, 1, np.minimum(v, 254) + 1).astype(np.uint8)   # saturate at 255, never wrap to 0
        self._votes[cells] = v
        self._tf[cells] = np.where(start, now, tf)
        hit = cells[v >= self.confirm_votes]
        new = hit[~self._conf[hit]]
        self._conf[new] = True
        return int(new.size)

    def _release(self, cells):
        self._votes[cells] = 0                             # a level frame breaks the vote run: flicker never confirms
        r = (np.minimum(self._rel[cells], 254) + 1).astype(np.uint8)
        self._rel[cells] = r
        gone = cells[self._conf[cells] & (r >= self.release_votes)]
        self._conf[gone] = False
        self._rel[gone] = 0
        return int(gone.size)

    def _forget(self, now):
        idx = np.flatnonzero(self._conf)
        old = idx[now - self._tl[idx] > self.forget_s]
        self._conf[old] = False
        self._rel[old] = 0
        return int(old.size)

    def crop(self, cx, cy, size):
        """The memory in a size x size m square around (cx, cy), cut at the grid border: (int8 array, x0, y0) with x0, y0
        the lower-left corner [m] on the grid's cell lines and values 100 confirmed, 30 candidate (votes > 0), -1 else.
        An empty array when the square misses the grid."""
        half = 0.5 * float(size)
        j0 = min(max(0, int(math.floor((cx - half - self.ox) / self.res))), self.width)
        j1 = min(max(0, int(math.ceil((cx + half - self.ox) / self.res))), self.width)
        i0 = min(max(0, int(math.floor((cy - half - self.oy) / self.res))), self.height)
        i1 = min(max(0, int(math.ceil((cy + half - self.oy) / self.res))), self.height)
        x0, y0 = self.ox + j0 * self.res, self.oy + i0 * self.res
        if i1 <= i0 or j1 <= j0:
            return np.full((0, 0), NONE, np.int8), x0, y0
        out = np.full((i1 - i0, j1 - j0), NONE, np.int8)
        out[self.votes[i0:i1, j0:j1] > 0] = CANDIDATE
        out[self.confirmed[i0:i1, j0:j1]] = CONFIRMED
        return out, x0, y0

    def counts(self):
        """(confirmed cells, candidate cells): a whole-map pass, for the periodic log only."""
        return int(np.count_nonzero(self.confirmed)), int(np.count_nonzero((self.votes > 0) & ~self.confirmed))
