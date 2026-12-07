#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <utility>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "frontier_detection.hpp"
#include "frontier_vertices.hpp"
#include "global_planning.hpp"
#include "local_planning.hpp"
#include "mapping.hpp"
#include "occupancy_map.hpp"
#include "path_planning.hpp"
#include "planner/msg/planner_status.hpp"
#include "planner/msg/voxel_grid.hpp"
#include "terrain_analysis.hpp"

using nav_msgs::msg::OccupancyGrid;
using nav_msgs::msg::Odometry;
using nav_msgs::msg::Path;
using planner::msg::FrontierStatus;
using planner::msg::PlannerStatus;
using planner::msg::RobotStatus;
using planner::msg::VoxelGrid;
using sensor_msgs::msg::PointCloud2;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace
{

constexpr float kReached = 0.6f;
constexpr double kNoProgress = 15.0;
constexpr double kLook = 1.0;
constexpr double kStillThere = 0.5;
constexpr float kWaypointSpacing = 1.0f;
constexpr float kVertexDistance = 1.5f;

struct Goal
{
  Vec frontier;
  Vec vertex;
  std::vector<Vec> path;
  std::vector<Vec> onward;
  std::vector<Vec> cells;
  bool arrived = false;
  rclcpp::Time progress;
  float closest = INFINITY;
};

struct Visit
{
  Vec frontier;
  std::vector<Vec> cells;
  rclcpp::Time time;
};

struct Member
{
  Robot robot;
  int priority = 0;
  bool global = false;
  rclcpp::Time planned;
  std::vector<Vec> plan;
  std::deque<std::pair<rclcpp::Time, Vec>> poses;
  std::optional<Goal> goal;
  std::vector<Visit> visits;
  std::vector<Visit> avoided;
  std::string event;
  rclcpp::Subscription<Odometry>::SharedPtr odometry;
  rclcpp::Publisher<Path>::SharedPtr route;
  rclcpp::Publisher<PointCloud2>::SharedPtr roadmap;
  rclcpp::Publisher<OccupancyGrid>::SharedPtr map;
};

struct Perception
{
  rclcpp::Time stamp;
  Grid grid;
  Terrain terrain;
  std::vector<OccupancyMap> maps;
  std::vector<Frontier> frontiers;
  double milliseconds = 0.0;
};

using Colour = std::array<float, 3>;

Colour colour_of(size_t robot)
{
  static const Colour kColours[] = {{1, 0.3f, 0.3f}, {0.16f, 0.43f, 1}, {1, 0.75f, 0.15f}, {0.4f, 1, 0.4f}};
  return kColours[robot % 4];
}

constexpr Colour kLocalColour{0.15f, 0.85f, 0.75f}, kGlobalColour{0.6f, 0.45f, 1.0f};

Grid from_message(const VoxelGrid & msg)
{
  Grid grid;
  grid.origin = Vec(msg.origin.x, msg.origin.y, msg.origin.z);
  grid.resolution = msg.resolution;
  grid.size = Cell(msg.size_x, msg.size_y, msg.size_z);
  grid.voxels.resize(msg.voxels.size());
  grid.height.assign(msg.voxels.size(), 0.0f);
  grid.upward.assign(msg.voxels.size(), 0);
  size_t occupied = 0;
  for (size_t i = 0; i < msg.voxels.size(); ++i) {
    grid.voxels[i] = static_cast<Voxel>(msg.voxels[i]);
    if (grid.voxels[i] == Voxel::Occupied && occupied < msg.heights.size()) {
      grid.upward[i] = occupied < msg.upward.size() && msg.upward[occupied];
      grid.height[i] = msg.heights[occupied++];
    }
  }
  return grid;
}

PointCloud2 coloured_cloud(const std::vector<std::pair<Vec, Colour>> & points)
{
  PointCloud2 cloud;
  cloud.header.frame_id = "map";
  cloud.height = 1;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<uint8_t> b(cloud, "b");
  for (const auto & [p, c] : points) {
    x[0] = p.x();
    x[1] = p.y();
    x[2] = p.z();
    b[0] = 255 * c[2];
    b[1] = 255 * c[1];
    b[2] = 255 * c[0];
    ++x;
    ++b;
  }
  return cloud;
}

geometry_msgs::msg::Point point(const Vec & v)
{
  geometry_msgs::msg::Point p;
  p.x = v.x();
  p.y = v.y();
  p.z = v.z();
  return p;
}

std::string format(const char * text, const Vec & v)
{
  char buffer[160];
  std::snprintf(buffer, sizeof(buffer), text, v.x(), v.y(), v.z());
  return buffer;
}

size_t shared_cells(const std::vector<Vec> & of, const std::vector<Vec> & in, float max_step)
{
  size_t count = 0;
  for (const Vec & a : of) {
    count += std::any_of(in.begin(), in.end(), [&](const Vec & b) {
        return std::abs(a.x() - b.x()) < 0.05f && std::abs(a.y() - b.y()) < 0.05f &&
               std::abs(a.z() - b.z()) < max_step;
      });
  }
  return count;
}

int same_frontier(const std::vector<Frontier> & frontiers, const Vec & centre)
{
  int same = -1;
  float closest = kSameFrontier;
  for (size_t k = 0; k < frontiers.size(); ++k) {
    const float d = (frontiers[k].centre - centre).norm();
    if (d < closest) {
      closest = d;
      same = k;
    }
  }
  return same;
}

}

class Planner : public rclcpp::Node
{
public:
  Planner()
  : Node("planner_node")
  {
    number("terrain.radius", terrain_.radius);
    terrain_.min_points = declare_parameter("terrain.min_points", terrain_.min_points);
    number("terrain.min_spread", terrain_.min_spread);
    number("terrain.stairs_slope", terrain_.stairs_slope);
    number("terrain.max_slope", terrain_.max_slope);
    number("terrain.min_stairs_rise", terrain_.min_stairs_rise);
    number("terrain.max_step", terrain_.max_step);
    number("terrain.headroom", terrain_.headroom);
    number("terrain.obstacle_low", terrain_.obstacle_low);
    number("terrain.obstacle_high", terrain_.obstacle_high);
    frontier_.min_cells = declare_parameter("frontiers.min_cells", frontier_.min_cells);
    number("frontiers.max_size", frontier_.max_size);
    frontier_.max_step = terrain_.max_step;
    max_frontiers_ = declare_parameter("frontiers.max_number", 40);
    number("local.size", local_.size);
    number("local.height", local_.height);
    local_.period = declare_parameter("local.period", local_.period);
    number("local.alpha", local_.alpha);
    number("local.hetero_radius", local_.hetero_radius);
    number("local.hetero_count", local_.hetero_count);
    local_.max_frontiers = declare_parameter("local.max_frontiers", local_.max_frontiers);
    local_.min_frontiers = declare_parameter("local.min_frontiers", local_.min_frontiers);
    solver_time_ = declare_parameter("solver_time", 0.3);
    drive_ = declare_parameter("drive", true);

    sensors_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    mapping_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    planning_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sensors;
    sensors.callback_group = sensors_;
    const auto latched = rclcpp::QoS(1).transient_local();
    const auto names = declare_parameter("robots", std::vector<std::string>{});
    members_.resize(names.size());
    for (size_t i = 0; i < names.size(); ++i) {
      Member & m = members_[i];
      m.robot = read_robot(names[i]);
      m.priority = declare_parameter(names[i] + ".priority", 0);
      m.planned = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      m.odometry = create_subscription<Odometry>(
        "/" + names[i] + "/state_estimation", 50,
        [this, i](Odometry::ConstSharedPtr msg) {on_odometry(members_[i], *msg);}, sensors);
      m.route = create_publisher<Path>("/" + names[i] + "/route", 1);
      m.roadmap = create_publisher<PointCloud2>("/planner/" + names[i] + "/roadmap", latched);
      m.map = create_publisher<OccupancyGrid>("/planner/" + names[i] + "/map", latched);
    }
    terrain_pub_ = create_publisher<PointCloud2>("/planner/terrain", latched);
    frontiers_pub_ = create_publisher<PointCloud2>("/planner/frontiers", latched);
    clusters_pub_ = create_publisher<PointCloud2>("/planner/clusters", latched);
    routes_pub_ = create_publisher<MarkerArray>("/planner/routes", latched);
    graph_pub_ = create_publisher<MarkerArray>("/planner/graph", latched);
    status_pub_ = create_publisher<PlannerStatus>("/planner/status", latched);
    rclcpp::SubscriptionOptions mapping;
    mapping.callback_group = mapping_;
    map_sub_ = create_subscription<VoxelGrid>(
      "/planner/map", latched, [this](VoxelGrid::ConstSharedPtr msg) {perceive(*msg);}, mapping);
    plan_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {plan();}, planning_);
  }

private:
  void number(const std::string & name, float & value)
  {
    value = declare_parameter(name, static_cast<double>(value));
  }

  Robot read_robot(const std::string & name)
  {
    Robot r;
    r.name = name;
    r.stairs = declare_parameter(name + ".stairs", r.stairs);
    number(name + ".speed", r.speed);
    number(name + ".radius", r.radius);
    number(name + ".sensor_height", r.sensor_height);
    number(name + ".max_step", r.max_step);
    return r;
  }

  void on_odometry(Member & m, const Odometry & msg)
  {
    const auto & p = msg.pose.pose.position;
    std::lock_guard<std::mutex> lock(mutex_);
    m.poses.emplace_back(msg.header.stamp, Vec(p.x, p.y, p.z));
    while (m.poses.size() > 400) {
      m.poses.pop_front();
    }
    if (m.goal && (m.goal->vertex - m.poses.back().second).norm() < kReached) {
      m.goal->arrived = true;
    }
  }

  std::vector<Vec> ground_positions()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<Vec> positions;
    for (const Member & m : members_) {
      if (m.poses.empty()) {
        return {};
      }
      positions.push_back(m.poses.back().second - Vec(0, 0, m.robot.sensor_height));
    }
    return positions;
  }

  void perceive(const VoxelGrid & msg)
  {
    const std::vector<Vec> positions = ground_positions();
    if (positions.empty()) {
      return;
    }
    const auto begin = std::chrono::steady_clock::now();
    auto perception = std::make_shared<Perception>();
    perception->stamp = msg.header.stamp;
    perception->grid = from_message(msg);
    perception->terrain = analyse_terrain(perception->grid, terrain_);
    perception->maps.resize(members_.size());
#pragma omp parallel for
    for (size_t i = 0; i < members_.size(); ++i) {
      const Robot & r = members_[i].robot;
      perception->maps[i] = occupancy_map(
        perception->grid, perception->terrain, terrain_, {r.max_step, r.stairs}, positions[i]);
    }
    perception->frontiers = find_frontiers(perception->maps, frontier_);
    perception->milliseconds = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - begin).count();
    publish_map(perception->terrain, perception->maps);
    std::lock_guard<std::mutex> lock(perception_mutex_);
    perception_ = perception;
  }

  void plan()
  {
    const auto begin = std::chrono::steady_clock::now();
    const std::vector<Vec> positions = ground_positions();
    if (positions.empty()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for the robots");
      return;
    }
    std::shared_ptr<const Perception> perception;
    {
      std::lock_guard<std::mutex> lock(perception_mutex_);
      perception = perception_;
    }
    if (!perception) {
      return;
    }
    const Grid & grid = perception->grid;
    const std::vector<Frontier> & frontiers = perception->frontiers;
    const rclcpp::Time now = this->now();
    const int robots = members_.size();
    judge_visits(*perception);

    std::vector<Roadmap> roadmaps(robots);
    std::vector<Roadmap::Tree> from_robot(robots);
    std::vector<int> starts(robots, -1);
    std::vector<std::vector<int>> vertices(robots, std::vector<int>(frontiers.size(), -1));
    for (int i = 0; i < robots; ++i) {
      const Member & m = members_[i];
      roadmaps[i] = make_roadmap(m.robot, grid, perception->terrain, perception->maps[i].places);
      starts[i] = roadmaps[i].nearest(positions[i], 1.0f);
      if (starts[i] < 0) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "%s is not on its map: there is no ground it can stand "
          "on at (%.1f, %.1f, %.1f), %zu free cells", m.robot.name.c_str(), positions[i].x(),
          positions[i].y(), positions[i].z(), perception->maps[i].places.size());
        publish_roadmap(i, roadmaps[i], {});
        continue;
      }
      from_robot[i] = roadmaps[i].shortest_paths(starts[i]);
      publish_roadmap(i, roadmaps[i], from_robot[i]);
      std::vector<char> excluded(frontiers.size());
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t k = 0; k < frontiers.size(); ++k) {
          excluded[k] = !frontiers[k].robots[i] || is_excluded(m, frontiers[k]);
        }
      }
#pragma omp parallel for schedule(dynamic)
      for (size_t k = 0; k < frontiers.size(); ++k) {
        if (!excluded[k]) {
          vertices[i][k] = find_vertex(
            frontiers[k], roadmaps[i], from_robot[i], grid, m.robot.sensor_height,
            kVertexDistance);
        }
      }
    }

    std::vector<int> goals(robots, -1);
    for (int i = 0; i < robots; ++i) {
      goals[i] = keep_goal(members_[i], positions[i], frontiers, roadmaps[i], from_robot[i],
          vertices[i], now);
      for (int j = 0; j < i; ++j) {
        if (goals[i] >= 0 && goals[i] == goals[j]) {
          const int loser = members_[i].priority > members_[j].priority ? j : i;
          goals[loser] = -1;
          std::lock_guard<std::mutex> lock(mutex_);
          members_[loser].goal.reset();
        }
      }
    }

    std::vector<std::vector<int>> routes(robots);
    const std::vector<int> kept = goals;
    const PlanningGraph graph{frontiers, vertices, roadmaps, from_robot};
    std::vector<LocalRobot> local(robots);
    for (int i = 0; i < robots; ++i) {
      const Member & m = members_[i];
      local[i].position = positions[i];
      local[i].priority = m.priority;
      local[i].due = goals[i] < 0 || (now - m.planned).seconds() >= local_.period;
      local[i].global = m.global;
      local[i].plan = m.plan;
    }
    const std::vector<char> is_local = local_frontiers(local_, graph, positions);
    const std::vector<char> global = plan_locally(local_, graph, local, goals, routes);
    const rch::Plan plan = plan_globally(
      graph, global, is_local, max_frontiers_, solver_time_, goals, routes);

    std::vector<std::vector<Vec>> onward(robots);
#pragma omp parallel for
    for (int i = 0; i < robots; ++i) {
      if (routes[i].size() > 1) {
        const int from = vertices[i][routes[i][0]], to = vertices[i][routes[i][1]];
        onward[i] = roadmaps[i].waypoints(roadmaps[i].search(from, to), kWaypointSpacing);
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (int i = 0; i < robots; ++i) {
        Member & m = members_[i];
        if (local[i].global && !m.global) {
          RCLCPP_INFO(get_logger(), "%s has nothing to explore nearby", m.robot.name.c_str());
          m.event = "has nothing to explore nearby: global planning";
        }
        m.global = local[i].global;
        if (local[i].planned || (plan.found && global[i] && !routes[i].empty())) {
          m.planned = now;
        }
        if (routes[i].empty() || routes[i][0] != kept[i]) {
          if (routes[i].empty() && m.goal) {
            RCLCPP_INFO(get_logger(), "%s has no frontier to go to and stops", m.robot.name.c_str());
            m.event = "has no frontier to go to and stops";
          }
          m.goal.reset();
        }
        set_goal(m, routes[i], frontiers, vertices[i], roadmaps[i], starts[i], onward[i], now);
        m.plan.clear();
        for (size_t k = 1; k < routes[i].size(); ++k) {
          m.plan.push_back(frontiers[routes[i][k]].centre);
        }
        send_route(m);
      }
    }
    publish(frontiers, is_local, routes, roadmaps, starts);
    publish_graph(frontiers, vertices, roadmaps, positions, starts);
    log_frontiers(frontiers, vertices);
    publish_status(
      *perception, positions, vertices, roadmaps, from_robot, starts, is_local, local, global, plan,
      routes, std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - begin).count());
    RCLCPP_DEBUG(
      get_logger(), "%zu frontiers, perception %.0f ms, planning %.0f ms, makespan %.0f s",
      frontiers.size(), perception->milliseconds,
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count(),
      plan.makespan);
  }

  bool is_excluded(const Member & m, const Frontier & frontier) const
  {
    const auto same = [&](const Visit & v) {
        return shared_cells(frontier.cells, v.cells, frontier_.max_step) >=
               kStillThere * frontier.cells.size();
      };
    return std::any_of(m.avoided.begin(), m.avoided.end(), same) ||
           std::any_of(m.visits.begin(), m.visits.end(), same);
  }

  void avoid(Member & m, const Visit & frontier, const char * why)
  {
    const Vec & c = frontier.frontier;
    RCLCPP_INFO(
      get_logger(), "%s %s the frontier at (%.1f, %.1f, %.1f) and leaves it to the others",
      m.robot.name.c_str(), why, c.x(), c.y(), c.z());
    m.avoided.push_back(frontier);
    m.event = why + format(" the frontier at (%.1f, %.1f, %.1f): left to the others", c);
  }

  void judge_visits(const Perception & perception)
  {
    const float resolution = perception.grid.resolution;
    std::lock_guard<std::mutex> lock(mutex_);
    for (size_t i = 0; i < members_.size(); ++i) {
      Member & m = members_[i];
      if (m.visits.empty()) {
        continue;
      }
      std::map<std::pair<long, long>, std::vector<float>> frontier;
      const auto column = [&](const Vec & v) {
          return std::make_pair(std::lround(v.x() / resolution), std::lround(v.y() / resolution));
        };
      for (const Frontier & f : perception.frontiers) {
        for (const Vec & c : f.robots[i] ? f.cells : std::vector<Vec>()) {
          frontier[column(c)].push_back(c.z());
        }
      }
      for (auto v = m.visits.begin(); v != m.visits.end(); ) {
        if ((perception.stamp - v->time).seconds() < kLook) {
          ++v;
          continue;
        }
        size_t still = 0;
        for (const Vec & c : v->cells) {
          const auto found = frontier.find(column(c));
          still += found != frontier.end() && std::any_of(
            found->second.begin(), found->second.end(),
            [&](float z) {return std::abs(z - c.z()) < frontier_.max_step;});
        }
        if (!v->cells.empty() && still >= kStillThere * v->cells.size()) {
          avoid(m, *v, "does not see");
        }
        v = m.visits.erase(v);
      }
    }
  }

  int keep_goal(
    Member & m, const Vec & position, const std::vector<Frontier> & frontiers,
    const Roadmap & roadmap, const Roadmap::Tree & from_robot, std::vector<int> & vertices,
    const rclcpp::Time & now)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!m.goal) {
      return -1;
    }
    Goal & goal = *m.goal;
    const int same = same_frontier(frontiers, goal.frontier);
    if (drive_ && goal.arrived) {
      m.visits.push_back({goal.frontier, goal.cells, now});
      m.event = format("got to the frontier at (%.1f, %.1f, %.1f), looks at it", goal.frontier);
      if (same >= 0 && is_excluded(m, frontiers[same])) {
        vertices[same] = -1;
      }
      m.goal.reset();
      return -1;
    }
    if (same < 0 || vertices[same] < 0) {
      m.event = format("its frontier at (%.1f, %.1f, %.1f) is gone, or out of its reach",
          goal.frontier);
      m.goal.reset();
      return -1;
    }
    const Vec vertex = goal.vertex - Vec(0, 0, m.robot.sensor_height);
    const float left = (vertex - position).norm();
    if (left < goal.closest - 0.2f) {
      goal.closest = left;
      goal.progress = now;
    }
    if (drive_ && (now - goal.progress).seconds() > kNoProgress) {
      avoid(m, {goal.frontier, goal.cells, now}, "does not get to");
      vertices[same] = -1;
      m.goal.reset();
      return -1;
    }
    const int node = roadmap.nearest(vertex, 0.5f);
    if (node < 0 || !std::isfinite(from_robot.time[node])) {
      m.goal.reset();
      return -1;
    }
    vertices[same] = node;
    return same;
  }

  void set_goal(
    Member & m, const std::vector<int> & route, const std::vector<Frontier> & frontiers,
    const std::vector<int> & vertices, const Roadmap & roadmap, int start,
    const std::vector<Vec> & onward, const rclcpp::Time & now)
  {
    if (route.empty()) {
      return;
    }
    const bool is_new = !m.goal;
    if (is_new) {
      m.goal.emplace();
      m.goal->progress = now;
    }
    Goal & goal = *m.goal;
    goal.cells = frontiers[route[0]].cells;
    goal.frontier = frontiers[route[0]].centre;
    goal.path = roadmap.waypoints(roadmap.search(start, vertices[route[0]]), kWaypointSpacing);
    if (goal.path.empty()) {
      m.goal.reset();
      return;
    }
    goal.onward = onward;
    for (auto * path : {&goal.path, &goal.onward}) {
      for (Vec & p : *path) {
        p.z() += m.robot.sensor_height;
      }
    }
    goal.vertex = goal.path.back();
    if (is_new) {
      RCLCPP_INFO(
        get_logger(), "%s goes to (%.1f, %.1f, %.1f) for the frontier at (%.1f, %.1f, %.1f)",
        m.robot.name.c_str(), goal.vertex.x(), goal.vertex.y(), goal.vertex.z(),
        goal.frontier.x(), goal.frontier.y(), goal.frontier.z());
      m.event = format("goes to the frontier at (%.1f, %.1f, %.1f)", goal.frontier);
    }
  }

  void send_route(const Member & m)
  {
    Path msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();
    if (m.goal) {
      std::vector<Vec> points = m.goal->path;
      const size_t vertex = points.size() - 1;
      if (!m.goal->onward.empty()) {
        points.insert(points.end(), m.goal->onward.begin() + 1, m.goal->onward.end());
      }
      for (size_t i = 0; i < points.size(); ++i) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = msg.header;
        pose.pose.position.x = points[i].x();
        pose.pose.position.y = points[i].y();
        pose.pose.position.z = points[i].z();
        (i == vertex ? pose.pose.orientation.z : pose.pose.orientation.w) = 1.0;
        msg.poses.push_back(pose);
      }
    }
    m.route->publish(msg);
  }

  void log_frontiers(
    const std::vector<Frontier> & frontiers, const std::vector<std::vector<int>> & vertices)
  {
    std::string text, key;
    for (size_t k = 0; k < frontiers.size(); ++k) {
      const Vec & c = frontiers[k].centre;
      std::string who;
      for (size_t i = 0; i < members_.size(); ++i) {
        if (vertices[i][k] >= 0) {
          who += " " + members_[i].robot.name;
        }
      }
      char buffer[96];
      std::snprintf(buffer, sizeof(buffer), "\n  (%.1f, %.1f, %.1f)%s", c.x(), c.y(), c.z(),
        who.empty() ? " nobody" : who.c_str());
      text += buffer;
      std::snprintf(buffer, sizeof(buffer), "%ld %ld %ld%s;", std::lround(c.x()),
        std::lround(c.y()), std::lround(c.z()), who.c_str());
      key += buffer;
    }
    if (key != logged_frontiers_) {
      logged_frontiers_ = key;
      RCLCPP_INFO(get_logger(), "%zu frontiers, and who can go:%s", frontiers.size(), text.c_str());
    }
  }

  OccupancyGrid occupancy_grid(const OccupancyMap & map)
  {
    OccupancyGrid grid;
    grid.header.frame_id = "map";
    grid.header.stamp = now();
    grid.info.origin.orientation.w = 1.0;
    grid.info.resolution = map.resolution;
    grid.info.width = map.size_x;
    grid.info.height = map.size_y;
    grid.info.origin.position.x = map.origin.x();
    grid.info.origin.position.y = map.origin.y();
    grid.data = map.cells;
    return grid;
  }

  void publish_map(const Terrain & terrain, const std::vector<OccupancyMap> & maps)
  {
    static const Colour kColours[] = {
      {1.00f, 1.00f, 1.00f},
      {1.00f, 0.50f, 0.00f},
      {1.00f, 1.00f, 1.00f}};
    const Vec lift(0.0f, 0.0f, 0.5f * terrain.columns.resolution);
    std::vector<std::pair<Vec, Colour>> points;
    for (size_t i = 0; i < terrain.surfaces.size(); ++i) {
      const Ground kind = terrain.surfaces[i].kind;
      if (kind != Ground::Unknown) {
        points.emplace_back(terrain.position(i) + lift, kColours[static_cast<int>(kind)]);
      }
    }
    terrain_pub_->publish(coloured_cloud(points));
    for (size_t i = 0; i < members_.size(); ++i) {
      members_[i].map->publish(occupancy_grid(maps[i]));
    }
  }

  void publish_roadmap(size_t i, const Roadmap & roadmap, const Roadmap::Tree & from_robot)
  {
    std::vector<std::pair<Vec, Colour>> points;
    points.reserve(roadmap.nodes.size());
    for (size_t n = 0; n < roadmap.nodes.size(); ++n) {
      const bool reached = !from_robot.time.empty() && std::isfinite(from_robot.time[n]);
      points.emplace_back(
        roadmap.nodes[n] + Vec(0, 0, 0.05f), reached ? colour_of(i) : Colour{0.35f, 0.35f, 0.35f});
    }
    PointCloud2 cloud = coloured_cloud(points);
    cloud.header.stamp = now();
    members_[i].roadmap->publish(cloud);
  }

  void publish(
    const std::vector<Frontier> & frontiers, const std::vector<char> & local,
    const std::vector<std::vector<int>> & routes, const std::vector<Roadmap> & roadmaps,
    const std::vector<int> & starts)
  {
    const Vec up(0, 0, 0.1f);
    MarkerArray markers;
    for (size_t i = 0; i < routes.size(); ++i) {
      Marker line;
      line.header.frame_id = "map";
      line.ns = members_[i].robot.name;
      line.type = Marker::LINE_STRIP;
      line.pose.orientation.w = 1.0;
      line.scale.x = 0.06;
      line.color.r = colour_of(i)[0];
      line.color.g = colour_of(i)[1];
      line.color.b = colour_of(i)[2];
      line.color.a = 1.0;
      const auto add = [&](const Vec & p) {
          geometry_msgs::msg::Point q;
          q.x = p.x();
          q.y = p.y();
          q.z = p.z();
          line.points.push_back(q);
        };
      if (!routes[i].empty() && starts[i] >= 0) {
        add(roadmaps[i].nodes[starts[i]] + up);
      }
      for (const int k : routes[i]) {
        add(frontiers[k].centre + up);
      }
      if (line.points.size() < 2) {
        line.action = Marker::DELETE;
      }
      markers.markers.push_back(line);
    }
    routes_pub_->publish(markers);
    std::vector<std::pair<Vec, Colour>> points, centres;
    for (size_t k = 0; k < frontiers.size(); ++k) {
      const Colour & colour = local[k] ? kLocalColour : kGlobalColour;
      for (const Vec & p : frontiers[k].cells) {
        points.emplace_back(p + up, colour);
      }
      centres.emplace_back(frontiers[k].centre + up, colour);
    }
    frontiers_pub_->publish(coloured_cloud(points));
    clusters_pub_->publish(coloured_cloud(centres));
  }

  void publish_graph(
    const std::vector<Frontier> & frontiers, const std::vector<std::vector<int>> & vertices,
    const std::vector<Roadmap> & roadmaps, const std::vector<Vec> & positions,
    const std::vector<int> & starts)
  {
    const Vec up(0, 0, 0.1f);
    MarkerArray markers;
    markers.markers.emplace_back().action = Marker::DELETEALL;
    const auto marker = [&](const std::string & ns, int id, int type, const Colour & c, float alpha,
        float scale) {
        Marker m;
        m.header.frame_id = "map";
        m.header.stamp = now();
        m.ns = ns;
        m.id = id;
        m.type = type;
        m.pose.orientation.w = 1.0;
        m.scale.x = m.scale.y = m.scale.z = scale;
        m.color.r = c[0];
        m.color.g = c[1];
        m.color.b = c[2];
        m.color.a = alpha;
        return m;
      };
    const auto add = [&](const Marker & m) {
        if (m.type == Marker::TEXT_VIEW_FACING || !m.points.empty()) {
          markers.markers.push_back(m);
        }
      };
    for (size_t k = 0; k < frontiers.size(); ++k) {
      Marker label = marker("frontiers", k, Marker::TEXT_VIEW_FACING, {1, 1, 1}, 1.0f, 0.3f);
      label.pose.position = point(frontiers[k].centre + Vec(0, 0, 0.45f));
      label.text = "F" + std::to_string(k);
      add(label);
    }
    for (size_t i = 0; i < members_.size(); ++i) {
      const std::string & name = members_[i].robot.name;
      const Colour colour = colour_of(i);
      Marker area = marker(name + "/local area", 0, Marker::LINE_STRIP, colour, 0.8f, 0.03f);
      const float half = 0.5f * local_.size;
      for (const auto & [dx, dy] : {std::pair{-1, -1}, {1, -1}, {1, 1}, {-1, 1}, {-1, -1}}) {
        area.points.push_back(point(positions[i] + Vec(dx * half, dy * half, 0.05f)));
      }
      add(area);
      if (starts[i] < 0) {
        continue;
      }
      Marker links = marker(name + "/vertices", 0, Marker::LINE_LIST, colour, 0.9f, 0.02f);
      Marker spheres = marker(name + "/vertices", 1, Marker::SPHERE_LIST, colour, 0.9f, 0.15f);
      Marker edges = marker(name + "/edges", 0, Marker::LINE_LIST, colour, 0.25f, 0.02f);
      const Vec from = roadmaps[i].nodes[starts[i]] + up;
      for (size_t k = 0; k < frontiers.size(); ++k) {
        if (vertices[i][k] < 0) {
          continue;
        }
        const Vec vertex = roadmaps[i].nodes[vertices[i][k]] + up;
        links.points.push_back(point(frontiers[k].centre + up));
        links.points.push_back(point(vertex));
        spheres.points.push_back(point(vertex));
        edges.points.push_back(point(from));
        edges.points.push_back(point(vertex));
      }
      add(links);
      add(spheres);
      add(edges);
    }
    graph_pub_->publish(markers);
  }

  void publish_status(
    const Perception & perception, const std::vector<Vec> & positions,
    const std::vector<std::vector<int>> & vertices, const std::vector<Roadmap> & roadmaps,
    const std::vector<Roadmap::Tree> & from_robot, const std::vector<int> & starts,
    const std::vector<char> & is_local, const std::vector<LocalRobot> & local,
    const std::vector<char> & global, const rch::Plan & plan,
    const std::vector<std::vector<int>> & routes, double milliseconds)
  {
    const rclcpp::Time now = this->now();
    PlannerStatus msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now;
    msg.perception_ms = perception.milliseconds;
    msg.planning_ms = milliseconds;
    msg.map_age = (now - perception.stamp).seconds();
    char text[200];
    if (std::none_of(global.begin(), global.end(), [](char g) {return g;})) {
      msg.global_plan = "not needed: no robot is without frontiers nearby";
    } else if (plan.found) {
      size_t count = 0;
      for (const auto & path : plan.paths) {
        count += path.size();
      }
      std::snprintf(text, sizeof(text), "RCH: %zu frontiers outside the local areas, makespan "
        "%.1f s", count, plan.makespan);
      msg.global_plan = text;
    } else {
      msg.global_plan = "RCH has no plan: no frontier outside the local areas that they reach";
    }
    for (size_t k = 0; k < perception.frontiers.size(); ++k) {
      FrontierStatus & f = msg.frontiers.emplace_back();
      f.centre = point(perception.frontiers[k].centre);
      f.cells = perception.frontiers[k].cells.size();
      f.local = is_local[k];
      f.robot = -1;
      for (size_t i = 0; i < members_.size(); ++i) {
        f.time.push_back(vertices[i][k] >= 0 ? from_robot[i].time[vertices[i][k]] : -1.0f);
        if (std::find(routes[i].begin(), routes[i].end(), k) != routes[i].end()) {
          f.robot = i;
        }
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    for (size_t i = 0; i < members_.size(); ++i) {
      const Member & m = members_[i];
      RobotStatus & r = msg.robots.emplace_back();
      r.name = m.robot.name;
      r.position = point(positions[i]);
      r.goal = -1;
      r.roadmap_nodes = roadmaps[i].nodes.size();
      r.plan_age = m.planned.nanoseconds() > 0 ? (now - m.planned).seconds() : -1.0;
      r.looking = m.visits.size();
      r.event = m.event;
      for (const Visit & v : m.avoided) {
        r.avoided.push_back(point(v.frontier));
      }
      for (size_t k = 0; k < perception.frontiers.size(); ++k) {
        if (vertices[i][k] < 0) {
          continue;
        }
        ++r.reachable;
        const Vec d = perception.frontiers[k].centre - positions[i];
        r.nearby += std::abs(d.x()) <= 0.5f * local_.size &&
          std::abs(d.y()) <= 0.5f * local_.size && std::abs(d.z()) <= local_.height;
      }
      r.route.assign(routes[i].begin(), routes[i].end());
      if (starts[i] < 0) {
        r.state = "not on its map";
        r.planning = "none: it stands on no ground of its map";
        continue;
      }
      if (m.goal && !routes[i].empty()) {
        r.state = "going";
        r.goal = routes[i][0];
        r.vertex = point(m.goal->vertex - Vec(0, 0, m.robot.sensor_height));
        r.time_to_goal = vertices[i][r.goal] >= 0 ? from_robot[i].time[vertices[i][r.goal]] : -1;
        r.since_progress = (now - m.goal->progress).seconds();
      } else {
        r.state = m.visits.empty() ? "idle" : "arrived, looking";
      }
      if (local[i].planned) {
        r.planning = "local: a new tour (TSP) through the frontiers nearby";
      } else if (global[i] && plan.found && !routes[i].empty()) {
        r.planning = "global: a new RCH plan, nothing to explore nearby";
      } else if (global[i]) {
        r.planning = "global: nothing nearby, and no frontier from the global planning";
      } else if (!routes[i].empty()) {
        std::snprintf(text, sizeof(text), "%s: keeps its plan, plans again in %.1f s",
          m.global ? "global" : "local", std::max(0.0, local_.period - r.plan_age));
        r.planning = m.global ? "global: keeps going where the global plan sent it" : text;
      } else {
        r.planning = "none: no frontier for it";
      }
    }
    status_pub_->publish(msg);
  }

  std::mutex mutex_;
  std::vector<Member> members_;
  TerrainParameters terrain_;
  FrontierParameters frontier_;
  LocalParameters local_;
  std::string logged_frontiers_;
  int max_frontiers_;
  double solver_time_;
  bool drive_;
  rclcpp::CallbackGroup::SharedPtr sensors_, mapping_, planning_;
  std::mutex perception_mutex_;
  std::shared_ptr<const Perception> perception_;
  rclcpp::Publisher<PointCloud2>::SharedPtr terrain_pub_, frontiers_pub_, clusters_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr routes_pub_, graph_pub_;
  rclcpp::Publisher<PlannerStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<VoxelGrid>::SharedPtr map_sub_;
  rclcpp::TimerBase::SharedPtr plan_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  const auto node = std::make_shared<Planner>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
