#!/usr/bin/env python3
"""Speed limit near registered flights and live drops (docs/design.md 17.5, M3). The rules: haechi_terrain/speed_rules.py.

Inputs
  TF map -> base_link  latest, never waited for, composed through odom_frame so a slow SLAM map -> odom does not age the
                       pose. Stale = speed limited: odom_frame -> base_link against tf_stale_s, map -> odom_frame against
                       map_tf_stale_s. odom_frame '' (or not between the two): map -> base_link against tf_stale_s
  drop_topic           terrain_grid_node's drop grid, cells of value 100 are live drops; '' = off (no drop_ahead, no
                       drop_stale)
  gates_topic          stairs_prior_publisher's flight gates (transient local), every array replaces the set; '' = off
Outputs
  speed_limit_topic    nav2_msgs/SpeedLimit [m/s], 0.0 = no limit; only with mode true. Sent on a change and every
                       republish_s for a restarted controller. A failing evaluation, or a limit that is negative or not
                       finite, sends the most conservative configured limit
  state_topic          std_msgs/String JSON {"limit": m/s, "applied": bool, "reasons": [...]} whatever the mode

mode: false = the node exits; log = state_topic only, the robot's speed is untouched; true (and any other value) = limit
applied. The controller keeps the last limit across a reset (Nav2 fork, optimizer.cpp): if this node dies, it stays.

  ros2 run elevation_mapping_cupy terrain_speed_limit.py --ros-args -p mode:=log
"""
import json
import math

import numpy as np
import rclpy
import tf2_ros
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from haechi_terrain import gates as gates_mod
from haechi_terrain.speed_rules import DEFAULTS as RULES, SpeedRules


def _stamp(tr):
    """[s], 0.0 = a static transform."""
    return tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9


def _xy_yaw(tr):
    p, q = tr.transform.translation, tr.transform.rotation
    return p.x, p.y, math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TerrainSpeedLimit(Node):
    def __init__(self):
        super().__init__("terrain_speed_limit")
        dyn = ParameterDescriptor(dynamic_typing=True)    # "true" from a launch file arrives as a bool, 10 as an int
        g = lambda n, v: self.declare_parameter(n, v, dyn).value  # noqa: E731
        mode = str(g("mode", "log")).strip().lower()
        self.off = mode in ("false", "0")
        if self.off:
            self.get_logger().info("mode false: no speed limit evaluated")
            return
        if mode not in ("log", "true", "1"):
            self.get_logger().warn("mode '%s' is not false | log | true: treated as true" % mode)
        self.apply = mode != "log"
        self.map_frame, self.base_frame = str(g("map_frame", "map")), str(g("base_frame", "base_link"))
        self.odom_frame = str(g("odom_frame", "odom_2d"))
        drop_topic, gates_topic = str(g("drop_topic", "/terrain/drop_grid")), str(g("gates_topic", "/terrain/flight_gates"))
        limit_topic = str(g("speed_limit_topic", "/speed_limit"))      # absolute: the controller's topic
        rules = {k: g(k, v) for k, v in RULES.items()}
        self.rules = SpeedRules(drop_input=bool(drop_topic), **rules)      # bad numbers stop the node here, at start
        self.republish_s = float(g("republish_s", 0.5))
        self.drop = None          # (xy of the drop cells, receipt time) or None
        self.gates = []
        self.limit, self.reasons = 0.0, []
        self.sent, self.sent_t = None, -math.inf
        self.warned = set()
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        if drop_topic:
            # best effort matches a reliable and a best effort publisher; depth 1: a late grid is replaced
            self.create_subscription(OccupancyGrid, drop_topic, self.on_drop, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        if gates_topic:
            tl = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(MarkerArray, gates_topic, self.on_gates, tl)
        self.pub_limit = self.create_publisher(SpeedLimit, limit_topic, 10) if self.apply else None
        self.pub_state = self.create_publisher(String, str(g("state_topic", "/terrain/speed_limit_state")), 10)
        self.create_timer(1.0 / float(g("rate_hz", 10.0)), self.tick)
        self.create_timer(1.0 / float(g("state_rate_hz", 2.0)), self.publish_state)
        self.get_logger().info("speed limit %s: drops %s, gates %s, %s -> %s%s, max_speed %.2f m/s" % (
            "APPLIED on %s" % limit_topic if self.apply else "log only", drop_topic or "(off)", gates_topic or "(off)",
            self.map_frame, "%s -> " % self.odom_frame if self.odom_frame else "", self.base_frame, self.rules.max_speed))

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def warn_once(self, key, msg):
        if key not in self.warned:
            self.warned.add(key); self.get_logger().warn(msg)

    def pose(self):
        """(x, y, yaw, stamp, map_stamp) of base_link in the map frame or None; stamp: odom_frame -> base_link, map_stamp:
        map -> odom_frame or None."""
        latest = rclpy.time.Time()
        if self.odom_frame:
            try:
                ob = self.tf.lookup_transform(self.odom_frame, self.base_frame, latest)
                mo = self.tf.lookup_transform(self.map_frame, self.odom_frame, latest)
                tr = self.tf.lookup_transform_full(self.map_frame, latest, self.base_frame, latest, self.odom_frame)
            except tf2_ros.TransformException:
                pass
            else:
                t_ob, t_mo = _stamp(ob), _stamp(mo)
                # a static link (stamp 0) has no age: with a static odom -> base_link the motion is in map -> odom
                stamp, map_stamp = (t_mo, None) if t_ob <= 0.0 else (t_ob, t_mo if t_mo > 0.0 else None)
                return _xy_yaw(tr) + (stamp, map_stamp)
        try:
            tr = self.tf.lookup_transform(self.map_frame, self.base_frame, latest)
        except tf2_ros.TransformException:
            return None
        if self.odom_frame:
            self.warn_once("odom_frame", "no TF %s -> %s -> %s: TF freshness from %s -> %s against tf_stale_s" % (
                self.map_frame, self.odom_frame, self.base_frame, self.map_frame, self.base_frame))
        return _xy_yaw(tr) + (_stamp(tr), None)

    def on_drop(self, m):
        if m.header.frame_id and m.header.frame_id != self.map_frame:
            # fail-safe: an ignored grid (also a malformed one below) ages into drop_stale, which limits the speed
            self.warn_once("drop_frame", "drop grid in frame '%s', not '%s': ignored" % (m.header.frame_id, self.map_frame))
            return
        try:
            a = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
        except ValueError:
            self.warn_once("drop_shape", "drop grid of %d cells is not %d x %d: ignored" % (len(m.data), m.info.width, m.info.height))
            return
        i, j = np.nonzero(a == 100)
        res, o = m.info.resolution, m.info.origin.position
        self.drop = (np.c_[o.x + (j + 0.5) * res, o.y + (i + 0.5) * res], self.now_s())

    def on_gates(self, ma):
        self.gates, n_gate, dropped = gates_mod.gates_from_markers(ma.markers, self.map_frame)
        for key, msg in dropped:
            self.warn_once(key, msg)
        counts = (len(self.gates), n_gate)              # re-sent at 1 Hz: log a change only
        if counts != getattr(self, "_gate_counts", None):
            self._gate_counts = counts
            self.get_logger().info("flight gates: %d valid of %d markers" % counts)

    def tick(self):
        now = self.now_s()
        try:
            limit, reasons = self.rules.update(now, self.pose(), self.drop, self.gates)
            why = "a limit that is not finite or is negative"
        except Exception as e:  # noqa: BLE001 - a dead node would leave the controller with its last limit, maybe none
            limit, reasons = self.rules.safe_limit, ["guard"]
            why = "the rules failed (%r)" % (e,)
        if "guard" in reasons:
            self.get_logger().warn("speed limit guard: %s -> %.2f m/s, the most conservative limit" % (why, self.rules.safe_limit),
                                   throttle_duration_sec=5.0)
        if abs(limit - self.limit) > 1e-9:
            self.get_logger().info("speed limit %s (%s)%s" % ("%.2f m/s" % limit if limit > 0.0 else "off", ", ".join(reasons) or "-",
                                                             "" if self.apply else " [log]"))
        self.limit, self.reasons = limit, reasons
        if self.pub_limit is None:
            return
        if self.sent is None or abs(limit - self.sent) > 1e-9 or now - self.sent_t >= self.republish_s - 1e-6:
            msg = SpeedLimit(); msg.header.stamp = self.get_clock().now().to_msg()
            msg.percentage = False; msg.speed_limit = float(limit)
            self.pub_limit.publish(msg)
            self.sent, self.sent_t = limit, now

    def publish_state(self):
        self.pub_state.publish(String(data=json.dumps(dict(limit=round(self.limit, 3), applied=self.apply, reasons=self.reasons))))


def main():
    rclpy.init()
    n = TerrainSpeedLimit()
    try:
        if not n.off:
            rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            n.destroy_node(); rclpy.shutdown()
        except BaseException:   # a second SIGINT from launch lands here
            pass


if __name__ == "__main__":
    main()
