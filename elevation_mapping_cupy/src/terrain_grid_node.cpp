// Publish a terrain layer as the LOCAL grid Nav2 reads. No ray casting, unlike the bearing fan of the global map: the
// local grid is rebuilt every cycle and the elevation map holds only measured cells.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{

// body_frame in the map frame. z goes out with the drop grid: the drop memory tells a localisation jump by it.
struct Pose2
{
  double x, y, z, yaw;
};

// Map frame, with its bounding box.
struct Polygon
{
  std::vector<double> x, y;
  double x0{0.0}, x1{0.0}, y0{0.0}, y1{0.0};
};

// Same even-odd test as navi_lidar insideFootprint(). An empty polygon contains nothing.
bool inside(const Polygon & p, double x, double y)
{
  if (p.x.size() < 3 || x < p.x0 || x > p.x1 || y < p.y0 || y > p.y1) {
    return false;
  }
  bool in = false;
  for (size_t i = 0, j = p.x.size() - 1; i < p.x.size(); j = i++) {
    if ((p.y[i] > y) != (p.y[j] > y) &&
      x < (p.x[j] - p.x[i]) * (y - p.y[i]) / (p.y[j] - p.y[i]) + p.x[i])
    {
      in = !in;
    }
  }
  return in;
}

bool usableGrid(const nav_msgs::msg::OccupancyGrid & g)
{
  return g.info.resolution > 0.0f && std::isfinite(g.info.origin.position.x) &&
         std::isfinite(g.info.origin.position.y) &&
         g.data.size() == static_cast<size_t>(g.info.width) * g.info.height;
}

// -1 outside the grid. By world position, never by index: the drop memory crop has the /map resolution.
int gridValueAt(const nav_msgs::msg::OccupancyGrid & g, double x, double y)
{
  const double res = g.info.resolution;
  const double fj = std::floor((x - g.info.origin.position.x) / res);
  const double fi = std::floor((y - g.info.origin.position.y) / res);
  if (!(fj >= 0.0 && fi >= 0.0 && fj < g.info.width && fi < g.info.height)) {   // the negation also catches NaN
    return -1;
  }
  return g.data[static_cast<size_t>(fi) * g.info.width + static_cast<size_t>(fj)];
}

// World cell, not grid index: the grid origin follows the robot, so an index names other ground in the next frame.
// Unsigned shift (a negative int64 is undefined before C++20); y cut to 32 bits so its sign cannot spill over x.
int64_t latchKey(double x, double y, double res)
{
  const auto kx = static_cast<uint64_t>(static_cast<int64_t>(std::floor(x / res)));
  const auto ky = static_cast<uint32_t>(static_cast<int32_t>(std::floor(y / res)));
  return static_cast<int64_t>((kx << 32) | ky);
}

enum DropClass : uint8_t { kNone = 0, kDrop = 1, kLevel = 2 };

// 8-connected kDrop clusters smaller than min_cells become kNone (cls row-major); returns the number of cells cleared.
size_t clearSmallClusters(std::vector<uint8_t> & cls, int rows, int cols, int min_cells)
{
  std::vector<uint8_t> seen(cls.size(), 0);
  std::vector<int> stack, comp;
  size_t cleared = 0;
  for (int id = 0; id < rows * cols; ++id) {
    if (seen[id] || cls[id] != kDrop) {
      continue;
    }
    stack.assign(1, id); seen[id] = 1; comp.clear();
    while (!stack.empty()) {
      const int k = stack.back(); stack.pop_back(); comp.push_back(k);
      const int kr = k / cols, kc = k % cols;
      for (int dr = -1; dr <= 1; ++dr) {
        for (int dc = -1; dc <= 1; ++dc) {
          const int nr = kr + dr, nc = kc + dc;
          if (nr < 0 || nc < 0 || nr >= rows || nc >= cols) {
            continue;
          }
          const int nid = nr * cols + nc;
          if (!seen[nid] && cls[nid] == kDrop) {
            seen[nid] = 1; stack.push_back(nid);
          }
        }
      }
    }
    if (static_cast<int>(comp.size()) < min_cells) {
      for (int k : comp) {
        cls[k] = kNone;
      }
      cleared += comp.size();
    }
  }
  return cleared;
}

}  // namespace

class TerrainGridNode : public rclcpp::Node
{
public:
  TerrainGridNode()
  : Node("terrain_grid_node")
  {
    input_topic_ = declare_parameter<std::string>(
      "input_topic", "/elevation_mapping_node/elevation_map_terrain");
    output_topic_ = declare_parameter<std::string>("output_topic", "/terrain/local_grid");
    layer_ = declare_parameter<std::string>("layer", "safety");
    // min > max on purpose: the layer runs 1 (safe) .. 0 (forbidden), an OccupancyGrid 0 (free) .. 100 (lethal)
    data_min_ = declare_parameter<double>("data_min", 1.0);
    data_max_ = declare_parameter<double>("data_max", 0.0);
    // Below = lethal; the bearing fan uses the same threshold. < 0 = linear scaling data_min .. data_max, of which a
    // trinary StaticLayer keeps only the cells at exactly 100.
    threshold_ = declare_parameter<double>("threshold", 0.4);
    // A cell the geometry (base_layer) passes and only the camera fails gets veto_cost (0..99), not 100: low grass
    // beside a path stays crossable. -1 = the veto is lethal. Needs trinary_costmap off downstream, or the value
    // collapses to free.
    base_layer_ = declare_parameter<std::string>("base_layer", "drivability");
    veto_cost_ = declare_parameter<int>("veto_cost", 70);
    // Replaces the cut at threshold: safety >= graded_free is free, <= graded_lethal lethal, linear in between.
    // Needs trinary_costmap off downstream. graded_lethal < 0 = off.
    graded_free_ = declare_parameter<double>("graded_free", -1.0);
    graded_lethal_ = declare_parameter<double>("graded_lethal", -1.0);
    // Cells under the robot are forced free: stale leg returns there are never re-measured. The polygon is navi_lidar's
    // footprint in body_frame (flat x0 y0 x1 y1 ... [m]), grown by body_margin, body_tail more behind.
    body_polygon_ = declare_parameter<std::vector<double>>("body_polygon", std::vector<double>{});
    body_frame_ = declare_parameter<std::string>("body_frame", "lidar_frame");
    body_margin_ = declare_parameter<double>("body_margin", 0.10);
    body_tail_ = declare_parameter<double>("body_tail", 0.40);
    // The margin must not erase a wall the robot walks up to (docs/design.md 17.28): a lethal cluster in the front / side
    // margin that goes on for body_wall_cells or more outside the grown polygon is kept (leg returns stay inside it).
    // Not within body_wall_stairs [m] of a registered stair cell: the lethal risers there would close a narrow flight.
    // The footprint, the margin behind it and the tail are always forced free, a wall included (docs/design.md 18.25).
    // 0 = off: the whole grown polygon is forced free.
    body_wall_cells_ = declare_parameter<int>("body_wall_cells", 0);
    body_wall_stairs_ = declare_parameter<double>("body_wall_stairs", 0.30);
    body_ok_ = body_polygon_.size() >= 6 && body_polygon_.size() % 2 == 0;
    if (body_ok_) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
      RCLCPP_INFO(get_logger(), "body polygon: %zu vertices in %s (+%.2f m margin, %.2f m tail) forced free%s",
        body_polygon_.size() / 2, body_frame_.c_str(), body_margin_, body_tail_,
        body_wall_cells_ > 0 ? "; walls that go on outside the margin are kept at the front and the sides" : "");
    }

    // Registered stairs (stairs_prior_publisher.py). The safety layer calls every riser a wall, so their cells get
    // stairs_cost: low, because the MPPI obstacle critic repels from any non-zero cost (~0 at 8). stairs_output_topic
    // tells the scan filter and the stairs supervisor where the flights are. Empty stairs_prior_topic = off.
    stairs_cost_ = declare_parameter<int>("stairs_cost", 8);
    stairs_output_topic_ = declare_parameter<std::string>("stairs_output_topic", "/terrain/stairs_grid");
    stairs_prior_topic_ = declare_parameter<std::string>("stairs_prior_topic", "");
    // Lethal clusters smaller than this [cells] get speckle_cost: the costmap inflates one lone lethal cell by the
    // inscribed radius into a disc MPPI treats as collision. 1 = off.
    lethal_min_cluster_ = declare_parameter<int>("lethal_min_cluster", 1);
    speckle_cost_ = declare_parameter<int>("speckle_cost", 70);
    if (!stairs_prior_topic_.empty()) {
      stairs_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(stairs_output_topic_, 1);
      rclcpp::QoS q(1);
      q.transient_local().reliable();
      prior_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        stairs_prior_topic_, q, [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) {prior_ = m;});
      RCLCPP_INFO(get_logger(), "stairs: registered flights on '%s' -> cost %d, grid '%s'", stairs_prior_topic_.c_str(),
        stairs_cost_, stairs_output_topic_.c_str());
    }

    // Drop guard (docs/design.md sections 4, 6, 7). Ground beyond an edge is LiDAR shadow = unknown, which Nav2's local
    // StaticLayer reads as FREE. The mapper's drop_filter writes the drop height [m] (> 0) on a band at every edge, 0.0
    // where the ground was seen level again, NaN elsewhere. A layer of its own, not part of drivability: it must
    // be applied after clearBody, which wipes the band beside and behind the robot. Empty = off.
    drop_layer_ = declare_parameter<std::string>("drop_layer", "");
    // false = log mode: classify and publish drop_output_topic, never touch the local grid.
    drop_apply_ = declare_parameter<bool>("drop_apply", true);
    // the drop memory's input: 100 live drop outside the lanes, 50 in a lane, 0 level, -1 unknown; origin.z = robot z
    drop_output_topic_ = declare_parameter<std::string>("drop_output_topic", "/terrain/drop_grid");
    // terrain_global_node's crop of the drop memory (100 = confirmed): keeps an edge lethal once its live band is gone.
    // '' = live drops only.
    drop_memory_topic_ = declare_parameter<std::string>("drop_memory_topic", "");
    // Flight footprints (>= 50) from stairs_prior_publisher. A flight reads as a drop from its top, so a live drop in a
    // lane is ignored, except within drop_lane_near [m] of the robot (0 = never; 1.0 stops it at the top of a flight).
    // The open side of a flight is guarded by the band cells outside the lane. '' = no lanes: every drop applies.
    drop_lane_topic_ = declare_parameter<std::string>("drop_lane_topic", "");
    drop_lane_near_ = declare_parameter<double>("drop_lane_near", 0.0);
    // F = the Nav2 footprint (body polygon + padding, + front ahead): never made lethal by the guard: the current pose is
    // not in collision and MPPI can still back off or turn. E = F + ring: only cells lethal within the last
    // drop_latch_frames stay lethal there (the latch), so creeping forward gains one ring, not one ring per frame.
    drop_clear_padding_ = declare_parameter<double>("drop_clear_padding", 0.03);
    drop_clear_front_ = declare_parameter<double>("drop_clear_front", 0.25);
    drop_clear_ring_ = declare_parameter<double>("drop_clear_ring", 0.04);
    // [cells] one edge cell makes a band of 10-11 cells, a real edge has at least two
    drop_min_cluster_ = declare_parameter<int>("drop_min_cluster", 15);
    drop_memory_stale_warn_ = declare_parameter<double>("drop_memory_stale_warn", 2.0);
    // Fail-safe: no drop layer for this long [s] (plugin missing or failing) makes unknown cells outside E lethal, and
    // inside E those that were lethal before (latch): the robot can turn where it stands, not creep on.
    drop_missing_timeout_ = declare_parameter<double>("drop_missing_timeout", 1.0);
    // Fail-safe: the terrain map has stopped for this long [s] (no usable message, or a frozen map: old stamp) ->
    // everything outside the footprint is lethal; a wall-clock timer re-sends the last grid that way when no message
    // comes. Needed because Nav2's static layer keeps the last grid for ever and reads unknown as free. 0 = off.
    drop_input_timeout_ = declare_parameter<double>("drop_input_timeout", 1.0);
    // More than one: a single frame without the band, or a jump of the unsnapped grid origin, would lose the ring.
    drop_latch_frames_ = declare_parameter<int>("drop_latch_frames", 5);
    // While a configured lane grid has not arrived, for this long [s] live drops apply locally but are sent as 50: the
    // memory must not confirm a registered flight as a drop. Then no lanes (a map without stairs has no publisher).
    drop_lane_wait_ = declare_parameter<double>("drop_lane_wait", 5.0);
    if (!drop_layer_.empty()) {
      setupDropGuard();
    }

    publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(output_topic_, 1);
    subscription_ = create_subscription<grid_map_msgs::msg::GridMap>(
      input_topic_, 1,
      std::bind(&TerrainGridNode::onGridMap, this, std::placeholders::_1));

    if (threshold_ >= 0.0) {
      RCLCPP_INFO(
        get_logger(), "'%s' layer '%s' -> '%s' (below %.2f = lethal, else free, NaN = unknown; "
        "camera-only fail -> cost %d over '%s')",
        input_topic_.c_str(), layer_.c_str(), output_topic_.c_str(), threshold_, veto_cost_,
        base_layer_.c_str());
    } else {
      RCLCPP_INFO(
        get_logger(), "'%s' layer '%s' -> '%s' (%.2f = free, %.2f = lethal)",
        input_topic_.c_str(), layer_.c_str(), output_topic_.c_str(), data_min_, data_max_);
    }
  }

private:
  void onGridMap(const grid_map_msgs::msg::GridMap::SharedPtr msg)
  {
    // only the layers read here are converted: the full conversion copies every layer of the message
    const bool soft = threshold_ >= 0.0 && veto_cost_ >= 0 && veto_cost_ < 100 &&
      base_layer_ != layer_;
    std::vector<std::string> wanted{layer_};
    if (soft) {
      wanted.push_back(base_layer_);
    }
    // the converter silently skips a wanted layer the message lacks: check map.exists before use
    const bool drop_on = !drop_layer_.empty();
    if (drop_on) {
      wanted.push_back(drop_layer_);
      // The stamp is that of the last point cloud the mapper fused: old = frozen map, far in the future = clock fault,
      // zero = no cloud fused yet; a negative one would throw in rclcpp::Time.
      const auto & st = msg->header.stamp;
      const bool unset = st.sec < 0 || (st.sec == 0 && st.nanosec == 0);
      const double age = unset ? 0.0 : (now() - rclcpp::Time(st, get_clock()->get_clock_type())).seconds();
      const bool off = drop_input_timeout_ > 0.0 && (unset || std::abs(age) > drop_input_timeout_);
      drop_input_stale_ = drop_apply_ && off;
      if (off) {
        const char * what = drop_apply_ ? "everything outside the footprint lethal (fail-safe)" : "log mode: nothing changed";
        if (unset) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "drop guard: terrain map without a stamp (no point cloud fused yet) -> %s", what);
        } else {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
            "drop guard: terrain map stamp %.1f s %s (no point cloud fused, or clocks apart) -> %s", std::abs(age),
            age > 0.0 ? "old" : "in the future", what);
        }
      }
    }
    grid_map::GridMap map;
    if (!grid_map::GridMapRosConverter::fromMessage(*msg, map, wanted, false, false)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "could not read the incoming grid map");
      return;
    }
    if (!map.exists(layer_)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "no layer '%s' in the map", layer_.c_str());
      return;
    }
    // one TF lookup per message: the cells clearBody frees and the footprint applyDrop spares must not disagree
    Pose2 pose{0.0, 0.0, 0.0, 0.0};
    const bool have_pose = tf_buffer_ != nullptr && (threshold_ >= 0.0 || drop_on) &&
      lookupPose(map.getFrameId(), pose);
    const Pose2 * body_pose = have_pose ? &pose : nullptr;
    nav_msgs::msg::OccupancyGrid grid;
    if (threshold_ >= 0.0) {
      // from here on cut is 1 = free, 0 = lethal, NaN = never judged; the converter turns that into 0, 100, -1
      grid_map::Matrix & cut = map.get(layer_);
      const grid_map::Matrix * base =
        (soft && map.exists(base_layer_)) ? &map.get(base_layer_) : nullptr;
      const float veto_value = 1.0f - static_cast<float>(veto_cost_) / 100.0f;
      const float thr = static_cast<float>(threshold_);
      const bool graded = graded_lethal_ >= 0.0 && graded_free_ > graded_lethal_;
      const float g_free = static_cast<float>(graded_free_), g_leth = static_cast<float>(graded_lethal_);
      for (int i = 0; i < cut.size(); ++i) {
        const float v = cut(i);
        if (!std::isfinite(v)) {
          continue;
        }
        if (graded) {
          float score = (v - g_leth) / (g_free - g_leth);
          score = std::min(1.0f, std::max(0.0f, score));
          if (base != nullptr && std::isfinite((*base)(i)) && (*base)(i) >= g_free && score < veto_value) {
            score = veto_value;   // camera-only fail: never worse than the veto cost
          }
          cut(i) = score;
        } else if (v >= thr) {
          cut(i) = 1.0f;
        } else if (base != nullptr && std::isfinite((*base)(i)) && (*base)(i) >= thr) {
          cut(i) = veto_value;
        } else {
          cut(i) = 0.0f;
        }
      }
      if (prior_) {
        applyStairs(map, cut);
      }
      clearBody(map, cut, body_pose);
      if (lethal_min_cluster_ > 1) {
        dropSpeckles(cut, lethal_min_cluster_, 1.0f - static_cast<float>(speckle_cost_) / 100.0f);
      }
      if (drop_on) {
        applyDrop(map, cut, 0.0f, body_pose);   // last: neither clearBody nor the speckle pass may undo a drop
      }
      grid_map::GridMapRosConverter::toOccupancyGrid(map, layer_, 1.0, 0.0, grid);
    } else {
      if (drop_on) {
        // no cut in the linear scaling: a drop cell takes the layer's own lethal end, data_max
        applyDrop(map, map.get(layer_), static_cast<float>(data_max_), body_pose);
      }
      grid_map::GridMapRosConverter::toOccupancyGrid(map, layer_, data_min_, data_max_, grid);
    }
    publisher_->publish(grid);
    if (drop_on) {
      drop_rx_ = std::chrono::steady_clock::now();     // only a message that became a grid feeds the watchdog
      drop_last_grid_ = grid;
      drop_have_grid_ = true;
      if (have_pose) {
        drop_last_pose_ = pose;
        drop_have_pose_ = true;
      }
    }
    if (++published_ % 30 == 1) {
      RCLCPP_INFO(
        get_logger(), "published %zu grids (%u x %u at %.3f m)",
        published_, grid.info.width, grid.info.height, grid.info.resolution);
    }
  }

  // Registered stair cells -> stairs_cost, and the stairs grid (70 = stairs, -1 elsewhere). Prior kObstacleMin .. 49 =
  // an obstacle standing on a flight (docs/design.md 17.27): lethal even where the live map holds nothing (the lidars'
  // blind zone), and left out of the stairs grid so the scan filter keeps the beams that end on it.
  static constexpr int kStairsMin = 50;
  static constexpr int kObstacleMin = 20;
  void applyStairs(grid_map::GridMap & map, grid_map::Matrix & cut)
  {
    const auto & info = prior_->info;
    map.add("stairs_band", NAN);
    map.add("flight_obstacle", NAN);
    grid_map::Matrix & sb = map.get("stairs_band");
    grid_map::Matrix & fo = map.get("flight_obstacle");
    const float stair = 1.0f - static_cast<float>(stairs_cost_) / 100.0f;
    size_t n = 0, n_obstacle = 0;
    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      grid_map::Position pos;
      map.getPosition(*it, pos);
      const int pj = static_cast<int>(std::floor((pos.x() - info.origin.position.x) / info.resolution));
      const int pi = static_cast<int>(std::floor((pos.y() - info.origin.position.y) / info.resolution));
      if (pi < 0 || pj < 0 || pi >= static_cast<int>(info.height) || pj >= static_cast<int>(info.width)) {
        continue;
      }
      const int pv = prior_->data[static_cast<size_t>(pi) * info.width + pj];
      if (pv >= kStairsMin) {
        cut((*it)(0), (*it)(1)) = stair;
        sb((*it)(0), (*it)(1)) = 0.7f;
        ++n;
      } else if (pv >= kObstacleMin) {
        cut((*it)(0), (*it)(1)) = 0.0f;
        fo((*it)(0), (*it)(1)) = 1.0f;
        ++n_obstacle;
      }
    }
    nav_msgs::msg::OccupancyGrid sg;
    grid_map::GridMapRosConverter::toOccupancyGrid(map, "stairs_band", 0.0, 1.0, sg);
    stairs_pub_->publish(sg);
    if (published_ % 30 == 1) {
      RCLCPP_INFO(
        get_logger(), "stairs: %zu registered cells at cost %d, %zu obstacle cells on them lethal", n, stairs_cost_,
        n_obstacle);
    }
  }

  // lethal (cut == 0) 8-connected clusters of fewer than min_cells cells -> value
  void dropSpeckles(grid_map::Matrix & cut, int min_cells, float value)
  {
    const int R = static_cast<int>(cut.rows()), C = static_cast<int>(cut.cols());
    std::vector<uint8_t> seen(static_cast<size_t>(R) * C, 0);
    std::vector<int> stack, comp;
    int n_dropped = 0;
    for (int r = 0; r < R; ++r) {
      for (int c = 0; c < C; ++c) {
        const int id = r * C + c;
        if (seen[id] || cut(r, c) != 0.0f) {
          continue;
        }
        stack.assign(1, id); seen[id] = 1; comp.clear();
        while (!stack.empty()) {
          const int k = stack.back(); stack.pop_back(); comp.push_back(k);
          const int kr = k / C, kc = k % C;
          for (int dr = -1; dr <= 1; ++dr) {
            for (int dc = -1; dc <= 1; ++dc) {
              const int nr = kr + dr, nc = kc + dc;
              if (nr < 0 || nc < 0 || nr >= R || nc >= C) {
                continue;
              }
              const int nid = nr * C + nc;
              if (!seen[nid] && cut(nr, nc) == 0.0f) {
                seen[nid] = 1; stack.push_back(nid);
              }
            }
          }
        }
        if (static_cast<int>(comp.size()) < min_cells) {
          for (int k : comp) {
            cut(k / C, k % C) = value;
          }
          n_dropped += static_cast<int>(comp.size());
        }
      }
    }
    speckles_dropped_ += n_dropped;
  }

  // latest TF, never waits; on failure returns false and leaves the reason in tf_error_
  bool lookupPose(const std::string & frame, Pose2 & pose)
  {
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(frame, body_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      tf_error_ = e.what();
      return false;
    }
    const auto & q = tf.transform.rotation;
    pose.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    pose.x = tf.transform.translation.x;
    pose.y = tf.transform.translation.y;
    pose.z = tf.transform.translation.z;
    return true;
  }

  // body_polygon at pose in the map frame, each vertex moved outwards by the sign of its body-frame x (front, back) /
  // y (side) [m]; empty without a body polygon.
  Polygon grow(const Pose2 & pose, double side, double front, double back) const
  {
    Polygon p;
    if (!body_ok_) {
      return p;
    }
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    for (size_t k = 0; k + 1 < body_polygon_.size(); k += 2) {
      double x = body_polygon_[k], y = body_polygon_[k + 1];
      x += (x >= 0 ? front : -back);
      y += (y >= 0 ? side : -side);
      p.x.push_back(pose.x + c * x - s * y);
      p.y.push_back(pose.y + s * x + c * y);
    }
    p.x0 = *std::min_element(p.x.begin(), p.x.end());
    p.x1 = *std::max_element(p.x.begin(), p.x.end());
    p.y0 = *std::min_element(p.y.begin(), p.y.end());
    p.y1 = *std::max_element(p.y.begin(), p.y.end());
    return p;
  }

  void clearBody(grid_map::GridMap & map, grid_map::Matrix & cut, const Pose2 * pose)
  {
    if (!body_ok_) {
      return;
    }
    if (pose == nullptr) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "body polygon: no TF %s -> %s (%s)",
        map.getFrameId().c_str(), body_frame_.c_str(), tf_error_.c_str());
      return;
    }
    const Polygon body = grow(*pose, body_margin_, body_margin_, body_margin_ + body_tail_);
    const bool keep_walls = body_wall_cells_ > 0;
    const Polygon core = keep_walls ? grow(*pose, 0.0, 0.0, 0.0) : Polygon{};
    const Polygon ahead = keep_walls ? grow(*pose, body_margin_, body_margin_, 0.0) : Polygon{};
    const int R = static_cast<int>(cut.rows()), C = static_cast<int>(cut.cols());
    std::vector<uint8_t> zone;   // 0 = outside the grown polygon, 1 = its margin at the front / the sides, 2 = its rest
    std::vector<int> ring_lethal;
    int r0 = R, r1 = -1, c0 = C, c1 = -1;
    if (keep_walls) {
      zone.assign(static_cast<size_t>(R) * C, 0);
    }
    size_t n = 0, kept = 0;
    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      grid_map::Position pos;
      map.getPosition(*it, pos);
      if (!inside(body, pos.x(), pos.y())) {
        continue;
      }
      const int r = (*it)(0), c = (*it)(1);
      if (keep_walls) {
        const bool ring = inside(ahead, pos.x(), pos.y()) && !inside(core, pos.x(), pos.y());
        zone[static_cast<size_t>(r) * C + c] = ring ? 1 : 2;
        r0 = std::min(r0, r); r1 = std::max(r1, r); c0 = std::min(c0, c); c1 = std::max(c1, c);
        if (ring && cut(r, c) == 0.0f) {
          ring_lethal.push_back(r * C + c);    // a wall or a leg return: keepWalls decides
          continue;
        }
      }
      cut(r, c) = 1.0f;
      ++n;
    }
    if (!ring_lethal.empty()) {
      kept = keepWalls(map, cut, zone, ring_lethal, r0, r1, c0, c1, n);
    }
    // logged one cycle in 60: count what happened in between
    kept_cycles_ += kept ? 1 : 0;
    kept_max_ = std::max(kept_max_, kept);
    if ((n || kept || kept_cycles_) && published_ % 60 == 0) {
      RCLCPP_INFO(
        get_logger(),
        "body polygon: %zu cells under the footprint forced free, %zu wall cells in its margin kept "
        "(since the last line: kept in %zu cycles, at most %zu cells)", n, kept, kept_cycles_, kept_max_);
      kept_cycles_ = 0;
      kept_max_ = 0;
    }
  }

  // The body_wall_cells rule on the lethal margin cells (ring_lethal); [r0, r1] x [c0, c1] is the grown polygon's box.
  // Next to registered stairs only an obstacle on the flight is kept. Returns the cells kept; n_free += those freed.
  size_t keepWalls(
    const grid_map::GridMap & map, grid_map::Matrix & cut, const std::vector<uint8_t> & zone,
    const std::vector<int> & ring_lethal, int r0, int r1, int c0, int c1, size_t & n_free)
  {
    const int R = static_cast<int>(cut.rows()), C = static_cast<int>(cut.cols());
    const int reach = body_wall_cells_ + 2;
    r0 = std::max(r0 - reach, 0); r1 = std::min(r1 + reach, R - 1);
    c0 = std::max(c0 - reach, 0); c1 = std::min(c1 + reach, C - 1);
    const grid_map::Matrix * stairs = map.exists("stairs_band") ? &map.get("stairs_band") : nullptr;
    const grid_map::Matrix * obstacle = map.exists("flight_obstacle") ? &map.get("flight_obstacle") : nullptr;
    const int near = static_cast<int>(std::ceil(body_wall_stairs_ / map.getResolution()));
    std::vector<uint8_t> seen(static_cast<size_t>(R) * C, 0);
    std::vector<int> stack, ring;
    size_t kept = 0;
    for (int seed : ring_lethal) {
      if (seen[seed]) {
        continue;
      }
      stack.assign(1, seed); seen[seed] = 1; ring.clear();
      int n_out = 0;
      while (!stack.empty()) {
        const int k = stack.back(); stack.pop_back();
        if (zone[k] == 1) {
          ring.push_back(k);
        } else if (zone[k] == 0) {
          ++n_out;
        }
        const int kr = k / C, kc = k % C;
        for (int dr = -1; dr <= 1; ++dr) {
          for (int dc = -1; dc <= 1; ++dc) {
            const int nr = kr + dr, nc = kc + dc;
            if (nr < r0 || nc < c0 || nr > r1 || nc > c1) {
              continue;
            }
            const int nid = nr * C + nc;
            if (!seen[nid] && cut(nr, nc) == 0.0f) {
              seen[nid] = 1; stack.push_back(nid);
            }
          }
        }
      }
      const bool wall = n_out >= body_wall_cells_;
      for (int k : ring) {
        const int kr = k / C, kc = k % C;
        bool keep = wall;
        if (keep && stairs != nullptr && !(obstacle != nullptr && std::isfinite((*obstacle)(kr, kc)))) {
          for (int nr = std::max(kr - near, 0); keep && nr <= std::min(kr + near, R - 1); ++nr) {
            for (int nc = std::max(kc - near, 0); nc <= std::min(kc + near, C - 1); ++nc) {
              if (std::isfinite((*stairs)(nr, nc))) {
                keep = false;
                break;
              }
            }
          }
        }
        if (keep) {
          ++kept;
        } else {
          cut(kr, kc) = 1.0f;
          ++n_free;
        }
      }
    }
    return kept;
  }

  void setupDropGuard()
  {
    // A wrong number would weaken the guard silently (a negative ring puts E inside F), so the node refuses to start:
    // without /terrain/local_grid NAVI cancels the goals.
    if (!(drop_clear_padding_ >= 0.0 && drop_clear_front_ >= 0.0 && drop_clear_ring_ >= 0.0 &&
      drop_lane_near_ >= 0.0 && drop_missing_timeout_ >= 0.0 && drop_memory_stale_warn_ > 0.0 &&
      drop_min_cluster_ >= 1 && drop_input_timeout_ >= 0.0 && drop_lane_wait_ >= 0.0 && drop_latch_frames_ >= 1))
    {
      throw std::invalid_argument(
              "drop guard: drop_clear_padding, drop_clear_front, drop_clear_ring, drop_lane_near, drop_missing_timeout, "
              "drop_input_timeout and drop_lane_wait must be >= 0, drop_memory_stale_warn > 0, drop_min_cluster and "
              "drop_latch_frames >= 1");
    }
    if (drop_apply_ && drop_input_timeout_ > 0.0) {
      drop_rx_ = std::chrono::steady_clock::now();
      drop_watch_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {onDropWatch();});
    }
    if (!tf_buffer_) {             // no body polygon: the lane distance and the drop grid's z still need the pose
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }
    drop_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(drop_output_topic_, 1);
    if (!drop_memory_topic_.empty()) {
      rclcpp::QoS q(1);
      q.reliable().durability_volatile();
      drop_memory_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        drop_memory_topic_, q, [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) {
          if (!usableGrid(*m)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "drop guard: memory '%s' crop malformed, ignored",
              drop_memory_topic_.c_str());
            return;
          }
          drop_memory_ = m;
          drop_memory_rx_s_ = get_clock()->now().seconds();
        });
    }
    if (!drop_lane_topic_.empty()) {
      rclcpp::QoS q(1);
      q.transient_local().reliable();
      drop_lane_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        drop_lane_topic_, q, [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) {
          if (!usableGrid(*m)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "drop guard: lane '%s' grid malformed, ignored",
              drop_lane_topic_.c_str());
            return;
          }
          if (!drop_lane_) {
            RCLCPP_INFO(get_logger(), "drop guard: lane grid '%s' %u x %u at %.3f m", drop_lane_topic_.c_str(),
              m->info.width, m->info.height, m->info.resolution);
          }
          drop_lane_ = m;
        });
    }
    RCLCPP_INFO(get_logger(),
      "drop guard: layer '%s' apply=%d memory='%s' lane='%s' clear padding %.2f front %.2f ring %.2f m",
      drop_layer_.c_str(), static_cast<int>(drop_apply_), drop_memory_topic_.c_str(), drop_lane_topic_.c_str(),
      drop_clear_padding_, drop_clear_front_, drop_clear_ring_);
    if (!body_ok_) {
      RCLCPP_ERROR(get_logger(), "drop guard: no body_polygon -> no footprint exclusion, drops under the robot are "
        "lethal too (it stops where it would otherwise back off)");
    }
  }

  // Must run after clearBody and dropSpeckles (docs/design.md sections 6, 7; F, E and the latch: drop_clear_* above).
  // `lethal` is the layer value the converter turns into 100. No pose (no TF): no footprint to spare: every candidate
  // is applied (the robot stands in collision and stops) and no drop grid is published (the memory needs its z).
  void applyDrop(grid_map::GridMap & map, grid_map::Matrix & cut, float lethal, const Pose2 * pose)
  {
    const double now_s = get_clock()->now().seconds();
    if (!drop_clock_started_) {      // the missing / silent timers run from the first grid, not from node start
      drop_clock_started_ = true;
      drop_start_s_ = now_s;
      drop_layer_seen_s_ = now_s;
    }
    // a layer of another size would be read out of bounds: counts as missing
    const bool has_layer = map.exists(drop_layer_) && map.get(drop_layer_).rows() == cut.rows() &&
      map.get(drop_layer_).cols() == cut.cols();
    if (has_layer) {
      drop_layer_seen_s_ = now_s;
    }
    const bool have_pose = pose != nullptr;
    if (!have_pose) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "drop guard: no TF %s -> %s: drops %s under the robot and in the stairs lanes too, drop grid not published",
        map.getFrameId().c_str(), body_frame_.c_str(), drop_apply_ ? "applied" : "would be applied (log mode)");
    }
    const double pad = drop_clear_padding_, ring = drop_clear_ring_;
    Polygon foot, excl;            // empty without a pose: inside() is then false everywhere
    if (have_pose) {
      foot = grow(*pose, pad, pad + drop_clear_front_, pad);                       // F
      excl = grow(*pose, pad + ring, pad + drop_clear_front_ + ring, pad + ring);  // E
    }

    bool blind = false;            // the detector has stopped: only ground the map has seen is driven
    const double missing_s = now_s - drop_layer_seen_s_;
    if (!has_layer && missing_s > drop_missing_timeout_) {
      if (drop_apply_) {
        blind = true;
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
          "drop guard: layer '%s' missing %.1f s -> unknown cells lethal outside the footprint (fail-safe)",
          drop_layer_.c_str(), missing_s);
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "drop guard: layer '%s' missing %.1f s (log mode: nothing applied)", drop_layer_.c_str(), missing_s);
      }
    }

    // Clusters are taken before the lane gate: a band that straddles a lane boundary keeps its part outside the lane
    // even when that part alone is under drop_min_cluster.
    const int rows = static_cast<int>(cut.rows()), cols = static_cast<int>(cut.cols());
    std::vector<uint8_t> cls(static_cast<size_t>(rows) * cols, kNone);
    size_t n_live = 0, n_level = 0, n_speckle = 0;
    if (has_layer) {
      const grid_map::Matrix & d = map.get(drop_layer_);
      for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
          const float v = d(r, c);
          if (v > 0.0f) {                 // drop height [m]; NaN = no information
            cls[static_cast<size_t>(r) * cols + c] = kDrop;
            ++n_live;
          } else if (v == 0.0f) {         // ground seen level again: the memory's release evidence
            cls[static_cast<size_t>(r) * cols + c] = kLevel;
            ++n_level;
          }
        }
      }
      n_speckle = clearSmallClusters(cls, rows, cols, drop_min_cluster_);
    }

    // the last memory crop is applied whatever its age; staleness only raises a warning
    const nav_msgs::msg::OccupancyGrid * memory = drop_memory_.get();
    const nav_msgs::msg::OccupancyGrid * lane = drop_lane_.get();
    bool lane_pending = false;
    if (!drop_lane_topic_.empty() && lane == nullptr) {
      lane_pending = now_s - drop_start_s_ < drop_lane_wait_;
      if (!lane_pending && !drop_lane_warned_) {
        drop_lane_warned_ = true;
        RCLCPP_WARN(get_logger(),
          "drop guard: no lane grid on '%s' after %.1f s: going on without stairs lanes (a registered flight then "
          "reads as a drop from its top; expected only for a map without registered stairs)",
          drop_lane_topic_.c_str(), drop_lane_wait_);
      }
    }
    if (!drop_memory_topic_.empty()) {
      if (memory != nullptr && now_s - drop_memory_rx_s_ > drop_memory_stale_warn_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "drop guard: memory '%s' stale %.1f s (last crop kept)",
          drop_memory_topic_.c_str(), now_s - drop_memory_rx_s_);
      } else if (memory == nullptr && now_s - drop_start_s_ > drop_memory_stale_warn_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "drop guard: memory '%s' silent %.1f s (no crop yet)",
          drop_memory_topic_.c_str(), now_s - drop_start_s_);
      }
    }

    // the drop grid (drop_output_topic); the memory's own cells are never published back into it
    map.add("drop_out", NAN);
    grid_map::Matrix & out = map.get("drop_out");
    const double res = map.getResolution();
    const double near2 = drop_lane_near_ * drop_lane_near_;
    std::unordered_map<int64_t, int> latch;      // world cells applied in this frame -> frames they stay latched
    // here or one cell away: the grid origin moves against the world by up to a cell between frames
    const auto latched = [this, res](double x, double y) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (drop_latch_.count(latchKey(x + dx * res, y + dy * res, res)) != 0) {
              return true;
            }
          }
        }
        return false;
      };
    size_t n_lane = 0, n_lane_near = 0, n_memory = 0, n_applied = 0, n_ring = 0;
    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const int r = (*it)(0), c = (*it)(1);
      grid_map::Position pos;
      map.getPosition(*it, pos);
      const double x = pos.x(), y = pos.y();
      // E contains F only for a box-like body polygon: F is tested as well
      const bool in_foot = inside(foot, x, y), in_excl = inside(excl, x, y);
      if (drop_input_stale_ && !in_foot) {
        cut(r, c) = lethal;                // the map is frozen: nothing outside the footprint is known to be ground
      } else if (blind && !std::isfinite(cut(r, c)) && !in_foot && (!in_excl || latched(x, y))) {
        // latched in the ring: it moves with the robot, which would otherwise creep into unknown ground ring by ring
        cut(r, c) = lethal;
        latch[latchKey(x, y, res)] = drop_latch_frames_;
      }
      const uint8_t k = cls[static_cast<size_t>(r) * cols + c];
      const bool remembered = memory != nullptr && gridValueAt(*memory, x, y) >= 100;
      if (k == kLevel && !in_excl) {
        // release evidence, but not under and right around the robot: the body prior writes an assumed height there,
        // also over the air beside an edge the body overhangs
        out(r, c) = 0.0f;
      }
      if (k != kDrop && !remembered) {
        continue;
      }
      const bool in_lane = lane != nullptr && gridValueAt(*lane, x, y) >= 50;
      bool candidate = false;
      if (k == kDrop && in_lane) {
        out(r, c) = 50.0f;
        ++n_lane;
        if (!have_pose) {
          candidate = true;                // no pose: lane cells are not spared either (stop until TF is back)
        } else if (near2 > 0.0) {
          const double dx = x - pose->x, dy = y - pose->y;
          if (dx * dx + dy * dy <= near2) {
            candidate = true;
            ++n_lane_near;
          }
        }
      } else if (k == kDrop) {
        out(r, c) = lane_pending ? 50.0f : 100.0f;
        candidate = true;
      }
      if (remembered && !in_lane) {
        candidate = true;
        ++n_memory;
      }
      if (!candidate || in_foot) {
        continue;
      }
      if (in_excl) {
        // only if lethal before the robot came this close: a drop first appearing in the ring would put the current
        // pose in collision
        if (!latched(x, y)) {
          continue;
        }
        ++n_ring;
      }
      ++n_applied;                         // in log mode: what would have been applied
      if (drop_apply_) {
        cut(r, c) = lethal;
        latch[latchKey(x, y, res)] = drop_latch_frames_;
      }
    }
    if (drop_apply_) {
      for (const auto & kv : drop_latch_) {
        if (kv.second > 1 && latch.count(kv.first) == 0) {
          latch.emplace(kv.first, kv.second - 1);
        }
      }
      drop_latch_.swap(latch);
    }
    if (!have_pose) {
      return;                              // no robot z for the memory's jump test
    }

    // z of this very frame: the memory's z-jump test compares consecutive grids
    nav_msgs::msg::OccupancyGrid g;
    grid_map::GridMapRosConverter::toOccupancyGrid(map, "drop_out", 0.0, 100.0, g);
    g.info.origin.position.z = pose->z;
    drop_pub_->publish(g);
    if (published_ % 30 == 1) {
      RCLCPP_INFO(get_logger(),
        "drop: live %zu (lane %zu, lane-near %zu, speckle %zu), memory %zu, applied %zu (ring-latched %zu), level %zu",
        n_live, n_lane, n_lane_near, n_speckle, n_memory, n_applied, n_ring, n_level);
    }
  }

  // drop_input_timeout fail-safe when no message comes: re-sends the last grid, all lethal outside the footprint, until
  // a map arrives again. Wall clock: a stopped /clock must not stop the watchdog.
  void onDropWatch()
  {
    if (!drop_have_grid_) {
      return;                              // nothing was ever published: Nav2 has no costmap to drive on
    }
    const double idle = std::chrono::duration<double>(std::chrono::steady_clock::now() - drop_rx_).count();
    if (idle <= drop_input_timeout_) {
      return;
    }
    nav_msgs::msg::OccupancyGrid g = drop_last_grid_;
    Pose2 pose = drop_last_pose_;
    bool have_pose = drop_have_pose_;
    Pose2 fresh{0.0, 0.0, 0.0, 0.0};
    if (lookupPose(g.header.frame_id, fresh)) {
      pose = fresh;
      have_pose = true;
    }
    Polygon foot;
    if (have_pose) {
      foot = grow(pose, drop_clear_padding_, drop_clear_padding_ + drop_clear_front_, drop_clear_padding_);
    }
    const double res = g.info.resolution, ox = g.info.origin.position.x, oy = g.info.origin.position.y;
    for (uint32_t i = 0; i < g.info.height; ++i) {
      for (uint32_t j = 0; j < g.info.width; ++j) {
        if (!inside(foot, ox + (j + 0.5) * res, oy + (i + 0.5) * res)) {
          g.data[static_cast<size_t>(i) * g.info.width + j] = 100;
        }
      }
    }
    g.header.stamp = now();
    publisher_->publish(g);
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
      "drop guard: no terrain map for %.1f s -> everything outside the footprint lethal (fail-safe)", idle);
  }

  std::string stairs_output_topic_, stairs_prior_topic_;
  int stairs_cost_{8};
  nav_msgs::msg::OccupancyGrid::SharedPtr prior_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr prior_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr stairs_pub_;
  std::string input_topic_, output_topic_, layer_, base_layer_, body_frame_;
  double data_min_{1.0}, data_max_{0.0}, threshold_{0.4}, graded_free_{-1.0}, graded_lethal_{-1.0};
  int lethal_min_cluster_{1}, speckle_cost_{70};
  long speckles_dropped_{0};
  double body_margin_{0.1}, body_tail_{0.4};
  int body_wall_cells_{0};
  double body_wall_stairs_{0.30};
  std::vector<double> body_polygon_;
  bool body_ok_{false};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string tf_error_;
  int veto_cost_{70};
  size_t published_{0};
  size_t kept_cycles_{0};
  size_t kept_max_{0};
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr subscription_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr publisher_;
  std::string drop_layer_, drop_output_topic_, drop_memory_topic_, drop_lane_topic_;
  bool drop_apply_{true};
  double drop_lane_near_{0.0}, drop_clear_padding_{0.03}, drop_clear_front_{0.25}, drop_clear_ring_{0.04};
  double drop_memory_stale_warn_{2.0}, drop_missing_timeout_{1.0}, drop_input_timeout_{1.0}, drop_lane_wait_{5.0};
  int drop_min_cluster_{15}, drop_latch_frames_{5};
  bool drop_input_stale_{false}, drop_lane_warned_{false};
  std::chrono::steady_clock::time_point drop_rx_;
  nav_msgs::msg::OccupancyGrid drop_last_grid_;
  Pose2 drop_last_pose_{0.0, 0.0, 0.0, 0.0};
  bool drop_have_grid_{false}, drop_have_pose_{false};
  rclcpp::TimerBase::SharedPtr drop_watch_timer_;
  nav_msgs::msg::OccupancyGrid::SharedPtr drop_memory_, drop_lane_;
  double drop_memory_rx_s_{0.0}, drop_start_s_{0.0}, drop_layer_seen_s_{0.0};
  bool drop_clock_started_{false};
  std::unordered_map<int64_t, int> drop_latch_;   // latchKey -> frames left
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr drop_memory_sub_, drop_lane_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr drop_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TerrainGridNode>());
  rclcpp::shutdown();
  return 0;
}
