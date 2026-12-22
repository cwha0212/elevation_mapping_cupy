// Publish a terrain layer straight to Nav2, through grid_map's own converter.
//
// The existing path to a costmap goes through the bearing fan: 720 rays over
// a map of 40,000 judged cells, each ray keeping only the first thing it
// meets, then an octomap to accumulate what survives. That shape is right for
// a GLOBAL map -- it enforces line of sight, so nothing is asserted about
// ground behind an obstacle, and the octree outlives the rolling window.
//
// It is the wrong shape for a LOCAL costmap. A local costmap is rebuilt from
// scratch each cycle and covers exactly the window the elevation map already
// holds, and every cell in that window has been judged. Ray-casting it throws
// away everything except 720 first hits for no gain: there is nothing stale
// to guard against in a map that is rebuilt, and the elevation map only
// contains cells that were measured, so the shadow problem the fan exists to
// solve does not arise here.
//
// So this hands the layer over whole. grid_map_ros does the conversion, which
// is a solved problem in a library we already depend on for the message type.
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

// body_frame in the map frame at the latest TF. The polygons need x, y, yaw; z travels with the drop grid so the drop
// memory can tell a localisation jump from a walk down a flight.
struct Pose2
{
  double x, y, z, yaw;
};

// A polygon in the map frame with its bounding box: the box rejects nearly every cell before the even-odd test.
struct Polygon
{
  std::vector<double> x, y;
  double x0{0.0}, x1{0.0}, y0{0.0}, y1{0.0};
};

// even-odd, navi_lidar insideFootprint(). An empty polygon (no body_polygon) contains nothing.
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

// A grid that cannot be indexed safely (no resolution, NaN origin, data not width x height) is never looked into.
bool usableGrid(const nav_msgs::msg::OccupancyGrid & g)
{
  return g.info.resolution > 0.0f && std::isfinite(g.info.origin.position.x) &&
         std::isfinite(g.info.origin.position.y) &&
         g.data.size() == static_cast<size_t>(g.info.width) * g.info.height;
}

// Value of the OccupancyGrid cell holding the world point (x, y), -1 outside the grid. Found by position, never by
// index: the drop memory crop runs at the /map resolution, which need not be the terrain grid's 0.05 m.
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

// Latch key of the world cell holding (x, y): (floor(x/res) << 32) | (uint32)floor(y/res). World cells, not grid
// indices: the published grid's origin follows the robot by sub-cell amounts, its indices do not name the same ground
// from one frame to the next. The shift is done unsigned (shifting a negative int64 is undefined before C++20) and y
// is cut to its low 32 bits first, so a negative y cannot spill its sign bits over x.
int64_t latchKey(double x, double y, double res)
{
  const auto kx = static_cast<uint64_t>(static_cast<int64_t>(std::floor(x / res)));
  const auto ky = static_cast<uint32_t>(static_cast<int32_t>(std::floor(y / res)));
  return static_cast<int64_t>((kx << 32) | ky);
}

// Live reading of one cell of the drop layer.
enum DropClass : uint8_t { kNone = 0, kDrop = 1, kLevel = 2 };

// Drop cells (cls == kDrop, row-major rows x cols) in 8-connected clusters smaller than min_cells become kNone;
// returns how many cells that was.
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
    // The layer runs 1 (safe) to 0 (forbidden) and an OccupancyGrid runs 0
    // (free) to 100 (lethal), so the conversion is given the ends the right
    // way round and comes out inverted, which is what a costmap wants.
    data_min_ = declare_parameter<double>("data_min", 1.0);
    data_max_ = declare_parameter<double>("data_max", 0.0);
    // Measured on the real bag: the safety layer is bimodal, with 68% of
    // judged cells sitting at exactly 0 (walls, vegetation) and the rest
    // spread thinly. Scaled linearly into 0..100 that hands Nav2 a map that
    // is two thirds lethal with a smear of intermediate cost in between, and
    // StaticLayer's trinary reading then keeps only the cells at exactly 100.
    // So the layer is cut at the same threshold the bearing fan uses, and the
    // costmap receives three values: free, lethal, and unknown. A negative
    // threshold restores the linear scaling.
    threshold_ = declare_parameter<double>("threshold", 0.4);
    // The camera's veto as a cost, not a wall. Where the geometry passes a
    // cell and only the semantic layer fails it, the cell is published at
    // veto_cost (0..99) instead of 100: the planner and MPPI then prefer the
    // path the camera likes but can still cross low grass beside it, which
    // the quadruped walks over without trouble. Measured 2026-09-28 on the
    // real bag: with the veto lethal, a 1 m stepping-stone path narrowed to
    // under the robot's width and the robot's own route was unreachable in
    // most frames. -1 keeps the veto lethal. Needs base_layer to exist and
    // trinary_costmap off downstream, or the value collapses to free.
    base_layer_ = declare_parameter<std::string>("base_layer", "drivability");
    veto_cost_ = declare_parameter<int>("veto_cost", 70);
    // Graded cost instead of a wall at the threshold (2026-10-20): a cell scores 0 (free) at safety >= graded_free,
    // 100 (lethal) at safety <= graded_lethal and linear in between, so grass edges and flickering noise become
    // expensive rather than impassable; the camera veto still caps at veto_cost. Needs trinary_costmap off
    // downstream. graded_lethal < 0 keeps the old cut.
    graded_free_ = declare_parameter<double>("graded_free", -1.0);
    graded_lethal_ = declare_parameter<double>("graded_lethal", -1.0);
    // The robot is standing on the cells under its own footprint: they are free by definition, whatever the
    // never-re-measured map says (stale leg returns made the robot's own trail lethal). The polygon is
    // navi_lidar's footprint in the body frame (flat x0 y0 x1 y1 ...), grown by body_margin, placed with TF
    // map -> body_frame at the grid stamp.
    body_polygon_ = declare_parameter<std::vector<double>>("body_polygon", std::vector<double>{});
    body_frame_ = declare_parameter<std::string>("body_frame", "lidar_frame");
    body_margin_ = declare_parameter<double>("body_margin", 0.10);
    body_tail_ = declare_parameter<double>("body_tail", 0.40);
    // The margin must not erase a wall the robot walks up to (docs/design.md 17.28: with the 0.3 m margin of the sim
    // harness the robot cleared a 0.78 m face ahead of its nose cell by cell and pushed against it for 200 s). With
    // body_wall_cells > 0 a lethal cluster in the margin at the front or the sides that goes on outside the grown
    // polygon for at least that many cells is kept: a return from the robot's own legs stays inside the margin, a wall
    // does not. The footprint itself, the margin behind it and the tail are forced free as before, and so is the margin
    // within body_wall_stairs of a registered stair cell (the strips beside the stair cells hold the risers the safety
    // layer calls lethal; kept, they would close a narrow flight). 0 = off: the whole grown polygon is forced free.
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

    // Stairs (2026-10-29): stairs registered at mapping time (stairs_prior_publisher.py: map_stairs.yaml -> OccupancyGrid on
    // stairs_prior_topic, >= 50 = stairs). The safety layer scores a flight from slope/step/roughness and calls every riser
    // a wall, so the registered cells are published at stairs_cost instead (a low uniform cost: the MPPI obstacle critic
    // repels from any non-zero cost, ~0 at 8) and a second grid (stairs_output_topic, 70 = stairs, -1 elsewhere) tells the
    // scan filter and the stairs supervisor where the flights are. Empty stairs_prior_topic = off.
    stairs_cost_ = declare_parameter<int>("stairs_cost", 8);
    stairs_output_topic_ = declare_parameter<std::string>("stairs_output_topic", "/terrain/stairs_grid");
    stairs_prior_topic_ = declare_parameter<std::string>("stairs_prior_topic", "");
    // Speckle: lethal cells in 8-connected clusters smaller than lethal_min_cluster become speckle_cost instead of lethal.
    // A lone lethal cell is inflated by the costmap's inscribed radius (0.31 m haechi) into a ~120-cell disc that MPPI
    // treats as collision: 6 such specks on the upper floor closed the top exit of staircase A (sim, 2026-10-29). 1 = off.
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

    // Drop guard (2026-12-10, docs/design.md sections 4, 6, 7). Beyond a platform edge the ground is LiDAR shadow, i.e.
    // unknown, which Nav2's local StaticLayer reads as FREE, and clearBody wipes the band beside and behind the robot:
    // in the sim haechi backed off a 0.6 m platform that way (Run B). The mapper's drop_filter writes the drop height
    // [m] (> 0) on a band at every edge >= 0.30 m above the ground beyond it, 0.0 where the ground was seen level again,
    // NaN elsewhere. Mixed into drivability a drop could not be told from any other lethal cell, so it comes as its own
    // layer and is applied here, after clearBody. Empty drop_layer = off: the node does exactly what it did before.
    drop_layer_ = declare_parameter<std::string>("drop_layer", "");
    // false = log mode: classify and publish drop_output_topic, never touch the local grid.
    drop_apply_ = declare_parameter<bool>("drop_apply", true);
    // 100 live drop outside the lanes / 50 in a lane / 0 level / -1, origin.z = robot z: the drop memory's input.
    drop_output_topic_ = declare_parameter<std::string>("drop_output_topic", "/terrain/drop_grid");
    // terrain_global_node's crop of the drop memory (100 = confirmed): an edge stays lethal after its live band has gone
    // stale or the robot has turned away from it. '' = live drops only.
    drop_memory_topic_ = declare_parameter<std::string>("drop_memory_topic", "");
    // stairs_prior_publisher's flight footprints (>= 50). From the top a flight reads as a drop: from afar its treads
    // hide behind the nose, from close by they lie in the lidars' blind zone. Inside a lane a live drop is therefore
    // ignored, unless drop_lane_near > 0: then it counts within that distance of the robot (0 = never; 1.0 stopped the
    // robot at the top of a registered flight in Isaac, 2026-12-10). The open side of a flight is guarded by the band
    // cells beyond its width, outside the lane. '' = no lanes: every drop applies, the robot stops at the top of a flight.
    drop_lane_topic_ = declare_parameter<std::string>("drop_lane_topic", "");
    drop_lane_near_ = declare_parameter<double>("drop_lane_near", 0.0);
    // F = the Nav2 footprint (body polygon + padding, + front extension ahead) is never made lethal: the current pose is
    // then never in collision and MPPI can still back off or turn. E = F + ring: there only cells that were lethal in the
    // last drop_latch_frames frames stay lethal (the latch), so creeping forward gains at most one ring, not one ring
    // per frame.
    drop_clear_padding_ = declare_parameter<double>("drop_clear_padding", 0.03);
    drop_clear_front_ = declare_parameter<double>("drop_clear_front", 0.25);
    drop_clear_ring_ = declare_parameter<double>("drop_clear_ring", 0.04);
    // One edge cell makes a band of 10-11 cells: a real edge has at least two, a lone noisy edge cell is ignored.
    drop_min_cluster_ = declare_parameter<int>("drop_min_cluster", 15);
    drop_memory_stale_warn_ = declare_parameter<double>("drop_memory_stale_warn", 2.0);
    // No drop layer for this long (plugin missing or failing): unknown cells outside E become lethal, so only ground the
    // map has seen is driven (fail-safe). The unknown cells inside E stay free only until they were lethal once (latch):
    // the robot can turn where it stands, not creep on.
    drop_missing_timeout_ = declare_parameter<double>("drop_missing_timeout", 1.0);
    // The terrain map itself has stopped (mapper dead or hung, or messages that cannot be used: no grid; no point cloud
    // fused, lidar or TF gone: the mapper re-sends a frozen map with an old stamp). The local costmap is a static layer that keeps the last grid for ever and reads unknown as
    // free, so the robot would walk on over ground nobody looks at. After this long everything outside the footprint is
    // lethal: a wall-clock timer re-sends the last grid that way when no message comes at all. 0 = off.
    drop_input_timeout_ = declare_parameter<double>("drop_input_timeout", 1.0);
    // A cell in the ring E \ F stays lethal if its world cell, or a neighbour of it, was lethal within this many
    // frames. One frame (the 2026-12-10 design) lost the ring on a single frame without the band, and on every 5 cm
    // jump of the grid origin against the robot (the mapper publishes the map's position unsnapped).
    drop_latch_frames_ = declare_parameter<int>("drop_latch_frames", 5);
    // A lane topic is configured but its grid has not arrived (it is latched, so this is start-up): for this long live
    // drops are applied locally but sent as 50, so that the memory does not confirm a registered flight as a wall. After
    // it the lane is taken as absent (a map without registered stairs has no publisher at all).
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
    // Only the layers this node reads are converted. The terrain message can
    // carry half a dozen layers and the full conversion copied every one of
    // them into Eigen matrices to look at two.
    const bool soft = threshold_ >= 0.0 && veto_cost_ >= 0 && veto_cost_ < 100 &&
      base_layer_ != layer_;
    std::vector<std::string> wanted{layer_};
    if (soft) {
      wanted.push_back(base_layer_);
    }
    // The converter skips a wanted layer the message does not carry without a word: applyDrop checks map.exists.
    const bool drop_on = !drop_layer_.empty();
    if (drop_on) {
      wanted.push_back(drop_layer_);
      // The stamp is the time of the last point cloud the mapper fused (elevation_mapping_node): old means the map is
      // no longer being updated. A stamp that far in the future is a clock fault and says as little about the map.
      // A zero stamp is the mapper before its first fused cloud; a negative one cannot be made into a time at all.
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
    // One TF lookup per message, shared by the body clearing and the drop guard: both place the body polygon with the
    // same pose, so the cells clearBody frees and the footprint applyDrop spares cannot disagree within a frame.
    Pose2 pose{0.0, 0.0, 0.0, 0.0};
    const bool have_pose = tf_buffer_ != nullptr && (threshold_ >= 0.0 || drop_on) &&
      lookupPose(map.getFrameId(), pose);
    const Pose2 * body_pose = have_pose ? &pose : nullptr;
    nav_msgs::msg::OccupancyGrid grid;
    // Cells the chain never judged come out as -1, which is the one thing a
    // costmap must not confuse with open ground.
    if (threshold_ >= 0.0) {
      // Cut in place: 1 where the cell passes, 0 where it fails, NaN where
      // nothing was judged; the converter then maps 1 -> 0 (free) and
      // 0 -> 100 (lethal). A cell the geometry passes and only the camera
      // fails sits in between. The base layer is looked up once, not per cell.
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
          float score = (v - g_leth) / (g_free - g_leth);        // 1 = free, 0 = lethal
          score = std::min(1.0f, std::max(0.0f, score));
          if (base != nullptr && std::isfinite((*base)(i)) && (*base)(i) >= g_free && score < veto_value) {
            score = veto_value;                                 // camera-only fail: never worse than the veto cost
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
    if (drop_on) {                 // what the watchdog re-sends, blocked, when the map stops coming
      drop_rx_ = std::chrono::steady_clock::now();     // only a message that became a grid counts as input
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

  // Registered stair cells -> stairs_cost, and the stairs grid (70 = stairs, -1 elsewhere).
  // A prior value in kObstacleMin .. 49 is an obstacle standing on a registered flight (stairs_prior_publisher,
  // docs/design.md 17.27: the live elevation rises above the registered surface there): lethal instead of stairs_cost,
  // also where the live map holds nothing (the box beside the robot, in the lidars' blind zone), and not part of the
  // stairs grid, so the scan filter keeps the beams that end on it.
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
        cut((*it)(0), (*it)(1)) = stair;   // passable at a uniform low cost
        sb((*it)(0), (*it)(1)) = 0.7f;
        ++n;
      } else if (pv >= kObstacleMin) {
        cut((*it)(0), (*it)(1)) = 0.0f;    // an obstacle on the flight: lethal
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

  // Force the cells under the body polygon (grown by body_margin, extended body_tail behind) to free.
  // lethal (cut == 0) clusters of fewer than min_cells cells (8-connected) -> value (a graded cost, not a wall)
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

  // map -> body_frame at the latest TF (TimePointZero: returns at once, never waits). The exception text is kept for
  // the callers' warnings.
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

  // body_polygon placed at pose, grown on the body-frame vertices by sign: `front` on the vertices ahead of body_frame
  // (x >= 0), `back` on those behind, `side` on both sides. Map-frame vertices; empty without a body polygon.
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
    // grow the polygon: margin on every side, tail behind (-x): done on the body-frame vertices by sign
    const Polygon body = grow(*pose, body_margin_, body_margin_, body_margin_ + body_tail_);
    const bool keep_walls = body_wall_cells_ > 0;
    // the footprint itself, and the margin at the front and the sides without the part behind the footprint
    const Polygon core = keep_walls ? grow(*pose, 0.0, 0.0, 0.0) : Polygon{};
    const Polygon ahead = keep_walls ? grow(*pose, body_margin_, body_margin_, 0.0) : Polygon{};
    const int R = static_cast<int>(cut.rows()), C = static_cast<int>(cut.cols());
    std::vector<uint8_t> zone;                 // 1 = margin at the front / the sides, 2 = any other cell of the grown polygon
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
          ring_lethal.push_back(r * C + c);    // a wall or a leg return: decided below, by where its cluster ends
          continue;
        }
      }
      cut(r, c) = 1.0f;
      ++n;
    }
    if (!ring_lethal.empty()) {
      kept = keepWalls(map, cut, zone, ring_lethal, r0, r1, c0, c1, n);
    }
    // the line below is one cycle in 60: what happened in between is counted, or a wall kept for a second goes unseen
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

  // The lethal cells in the margin (ring_lethal, zone 1; clearBody): 8-connected clusters of lethal cells are followed
  // within body_wall_cells + 2 cells of the grown polygon's box [r0, r1] x [c0, c1]. A cluster with body_wall_cells or
  // more cells outside the grown polygon is a wall: its margin cells stay lethal, unless they lie within body_wall_stairs
  // of a registered stair cell and are not an obstacle on the flight. Every other margin cell is forced free (counted in
  // n_free). Returns the number of cells kept.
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

  // Validate the drop guard's numbers, then create its TF buffer, publisher and the two optional inputs.
  void setupDropGuard()
  {
    // A wrong number here weakens the guard without a sound (a negative ring puts E inside F), so the node refuses to
    // start: /terrain/local_grid then never comes and NAVI cancels the goals, as with the drop_filter's ValueError.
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
    if (!tf_buffer_) {             // F, E, the lane distance and the drop grid's z all need the pose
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

  // Drop guard, after clearBody and dropSpeckles (docs/design.md sections 6, 7). Candidates: the live drop cells
  // (speckle clusters removed; inside a registered flight's lane only within drop_lane_near) and the memory's
  // confirmed cells outside the lanes. A candidate becomes lethal outside E, inside E \ F only if its world cell was
  // lethal within the last drop_latch_frames frames (the latch, fed only by what was applied), and never inside F: the
  // current pose is then never in collision and MPPI can still back off or turn away. `lethal` is the layer value the
  // converter turns into 100. No pose (no TF): there is no footprint to spare, so every candidate is applied (the robot
  // stands in collision and stops, as Nav2 does without TF) and no drop grid is published (the memory needs the z).
  void applyDrop(grid_map::GridMap & map, grid_map::Matrix & cut, float lethal, const Pose2 * pose)
  {
    const double now_s = get_clock()->now().seconds();
    if (!drop_clock_started_) {      // the missing / silent timers run from the first grid, not from node start
      drop_clock_started_ = true;
      drop_start_s_ = now_s;
      drop_layer_seen_s_ = now_s;
    }
    // A layer of another size would be read out of bounds: treat it as missing.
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

    // (a) The detector has stopped (plugin missing, disabled or failing): only ground the map has seen is driven.
    bool blind = false;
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

    // (b) Live classification. Clusters are taken over every live drop cell, before the lane gate: a band that
    // straddles a lane boundary keeps its part outside the lane even when that part alone is under drop_min_cluster.
    const int rows = static_cast<int>(cut.rows()), cols = static_cast<int>(cut.cols());
    std::vector<uint8_t> cls(static_cast<size_t>(rows) * cols, kNone);
    size_t n_live = 0, n_level = 0, n_speckle = 0;
    if (has_layer) {
      const grid_map::Matrix & d = map.get(drop_layer_);
      for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
          const float v = d(r, c);
          if (v > 0.0f) {                 // drop height [m]; NaN compares false and is no information
            cls[static_cast<size_t>(r) * cols + c] = kDrop;
            ++n_live;
          } else if (v == 0.0f) {         // ground seen level again: the memory's release evidence
            cls[static_cast<size_t>(r) * cols + c] = kLevel;
            ++n_level;
          }                               // negative: not a value the filter writes, ignored
        }
      }
      n_speckle = clearSmallClusters(cls, rows, cols, drop_min_cluster_);
    }

    // (c) The last memory crop is applied whatever its age; staleness only raises a warning.
    const nav_msgs::msg::OccupancyGrid * memory = drop_memory_.get();
    const nav_msgs::msg::OccupancyGrid * lane = drop_lane_.get();
    // a configured lane that has not arrived: hold the memory off (50) for drop_lane_wait, then go on without lanes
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

    // (d) F / E / latch, and the drop grid (100 live drop outside the lanes: the memory may take it; 50 live drop in a
    // lane: local only; 0 level; NaN -> -1). The memory's own cells are never published back into it.
    map.add("drop_out", NAN);
    grid_map::Matrix & out = map.get("drop_out");
    const double res = map.getResolution();
    const double near2 = drop_lane_near_ * drop_lane_near_;
    std::unordered_map<int64_t, int> latch;      // world cells applied in this frame -> frames they stay latched
    // lethal within the last drop_latch_frames frames here or one cell away (the grid origin moves against the world
    // by up to a cell between frames)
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
      // E contains F for the body box; F is tested as well so that never-under-the-footprint does not rest on the
      // polygon's shape.
      const bool in_foot = inside(foot, x, y), in_excl = inside(excl, x, y);
      if (drop_input_stale_ && !in_foot) {
        cut(r, c) = lethal;                // the map is frozen: nothing outside the footprint is known to be ground now
      } else if (blind && !std::isfinite(cut(r, c)) && !in_foot && (!in_excl || latched(x, y))) {
        // unknown cells in the ring stay lethal once they were: the ring moves with the robot and would otherwise let
        // it creep into unknown ground one ring at a time
        cut(r, c) = lethal;
        latch[latchKey(x, y, res)] = drop_latch_frames_;
      }
      const uint8_t k = cls[static_cast<size_t>(r) * cols + c];
      const bool remembered = memory != nullptr && gridValueAt(*memory, x, y) >= 100;
      if (k == kLevel && !in_excl) {
        // release evidence, except under and right around the robot: there the body prior writes the height the robot
        // is assumed to stand on, measured or not, also over the air beside an edge the body overhangs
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
          candidate = true;                // no pose: nothing is spared, a lane cell neither (stop until TF is back)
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
        continue;                          // never lethal under the Nav2 footprint
      }
      if (in_excl) {
        // A cell this close may already touch the footprint: made lethal only if it (or its neighbour) was lethal
        // before the robot came this close, otherwise a drop appearing in the ring would put the current pose in
        // collision.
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
      // cells not applied in this frame stay latched for drop_latch_frames - 1 more frames, then expire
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

    // (e) the robot height of this very frame goes along: the memory's z-jump test compares consecutive grids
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

  // The terrain map has stopped coming (drop_input_timeout): re-send the last grid with everything outside the footprint
  // lethal, at the timer's rate, until a map arrives again. Wall clock: a stopped /clock must not stop the watchdog.
  void onDropWatch()
  {
    if (!drop_have_grid_) {
      return;                              // nothing was ever published: Nav2 has no costmap to drive on either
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
  int body_wall_cells_{0};                 // > 0: walls in the margin that go on outside it for this many cells are kept
  double body_wall_stairs_{0.30};          // ... except within this of a registered stair cell [m]
  std::vector<double> body_polygon_;
  bool body_ok_{false};                    // body_polygon_ holds >= 3 vertices
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string tf_error_;                   // last lookupPose failure, for the warnings
  int veto_cost_{70};
  size_t published_{0};
  size_t kept_cycles_{0};                  // cycles with a kept wall cell since the last body-polygon log line
  size_t kept_max_{0};                     // most wall cells kept in one cycle since that line
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr subscription_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr publisher_;
  // drop guard (empty drop_layer_ = off)
  std::string drop_layer_, drop_output_topic_, drop_memory_topic_, drop_lane_topic_;
  bool drop_apply_{true};
  double drop_lane_near_{0.0}, drop_clear_padding_{0.03}, drop_clear_front_{0.25}, drop_clear_ring_{0.04};
  double drop_memory_stale_warn_{2.0}, drop_missing_timeout_{1.0}, drop_input_timeout_{1.0}, drop_lane_wait_{5.0};
  int drop_min_cluster_{15}, drop_latch_frames_{5};
  bool drop_input_stale_{false}, drop_lane_warned_{false};
  std::chrono::steady_clock::time_point drop_rx_;      // reception of the last terrain map
  nav_msgs::msg::OccupancyGrid drop_last_grid_;        // last local grid published, for the watchdog
  Pose2 drop_last_pose_{0.0, 0.0, 0.0, 0.0};
  bool drop_have_grid_{false}, drop_have_pose_{false};
  rclcpp::TimerBase::SharedPtr drop_watch_timer_;
  nav_msgs::msg::OccupancyGrid::SharedPtr drop_memory_, drop_lane_;
  double drop_memory_rx_s_{0.0}, drop_start_s_{0.0}, drop_layer_seen_s_{0.0};
  bool drop_clock_started_{false};
  std::unordered_map<int64_t, int> drop_latch_;   // world cells applied recently -> frames left (drop_latch_frames)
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
