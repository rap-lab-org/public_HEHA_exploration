#include "path_planning.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace
{

constexpr float kInfinity = std::numeric_limits<float>::infinity();
constexpr float kComfort = 0.3f;

}

int Roadmap::nearest(const Vec & position, float max_distance) const
{
  int best = -1;
  float distance = max_distance;
  for (size_t i = 0; i < nodes.size(); ++i) {
    const float d = (nodes[i] - position).norm();
    if (d < distance) {
      distance = d;
      best = i;
    }
  }
  return best;
}

Roadmap::Tree Roadmap::shortest_paths(int from) const
{
  Tree tree{std::vector<float>(nodes.size(), kInfinity), std::vector<int>(nodes.size(), -1)};
  using Entry = std::pair<float, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  tree.time[from] = 0.0f;
  queue.emplace(0.0f, from);
  while (!queue.empty()) {
    const auto [time, node] = queue.top();
    queue.pop();
    if (time > tree.time[node]) {
      continue;
    }
    for (const Edge & e : edges[node]) {
      if (time + e.time < tree.time[e.to]) {
        tree.time[e.to] = time + e.time;
        tree.parent[e.to] = node;
        queue.emplace(tree.time[e.to], e.to);
      }
    }
  }
  return tree;
}

int Roadmap::find(float x, float y, float z, float tolerance) const
{
  const int cx = std::floor((x - origin_.x()) / spacing_);
  const int cy = std::floor((y - origin_.y()) / spacing_);
  if (cx < 0 || cy < 0 || cx >= size_x_ || cy >= size_y_) {
    return -1;
  }
  int best = -1;
  for (int i : columns_[cx * size_y_ + cy]) {
    if (std::abs(nodes[i].z() - z) <= tolerance) {
      tolerance = std::abs(nodes[i].z() - z);
      best = i;
    }
  }
  return best;
}

std::vector<int> Roadmap::search(int from, int to) const
{
  if (from < 0 || to < 0) {
    return {};
  }
  const auto heuristic = [&](int node) {return pace_ * (nodes[to] - nodes[node]).norm();};
  std::vector<float> time(nodes.size(), kInfinity);
  std::vector<int> parent(nodes.size(), -1);
  using Entry = std::pair<float, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  time[from] = 0.0f;
  queue.emplace(heuristic(from), from);
  while (!queue.empty()) {
    const auto [estimate, node] = queue.top();
    queue.pop();
    if (node == to) {
      break;
    }
    if (estimate > time[node] + heuristic(node) + 1e-4f) {
      continue;
    }
    for (const Edge & e : edges[node]) {
      if (time[node] + e.time < time[e.to]) {
        time[e.to] = time[node] + e.time;
        parent[e.to] = node;
        queue.emplace(time[e.to] + heuristic(e.to), e.to);
      }
    }
  }
  if (!std::isfinite(time[to])) {
    return {};
  }
  std::vector<int> path;
  for (int i = to; i >= 0; i = parent[i]) {
    path.push_back(i);
  }
  std::reverse(path.begin(), path.end());
  return path;
}

std::vector<Vec> Roadmap::waypoints(const std::vector<int> & path, float spacing) const
{
  std::vector<Vec> out;
  if (path.empty()) {
    return out;
  }
  out.push_back(nodes[path[0]]);
  float travelled = 0.0f;
  for (size_t i = 1; i < path.size(); ++i) {
    travelled += (nodes[path[i]] - nodes[path[i - 1]]).norm();
    if (travelled >= spacing || i + 1 == path.size()) {
      out.push_back(nodes[path[i]]);
      travelled = 0.0f;
    }
  }
  return out;
}

namespace
{

class Clearance
{
public:
  Clearance(const Grid & grid, float distance)
  : grid_(grid), size_(grid.size.z() + 1), occupied_(
      static_cast<size_t>(grid.size.x()) * grid.size.y() * size_, 0)
  {
#pragma omp parallel for
    for (int x = 0; x < grid.size.x(); ++x) {
      for (int y = 0; y < grid.size.y(); ++y) {
        for (int z = 0; z < grid.size.z(); ++z) {
          occupied_[at(x, y) + z + 1] =
            occupied_[at(x, y) + z] + (grid.voxels[grid.index({x, y, z})] == Voxel::Occupied);
        }
      }
    }
    const int reach = std::ceil(distance / grid.resolution);
    for (int dx = -reach; dx <= reach; ++dx) {
      for (int dy = -reach; dy <= reach; ++dy) {
        disc_.push_back({dx, dy, grid.resolution * std::sqrt(float(dx * dx + dy * dy))});
      }
    }
    std::sort(disc_.begin(), disc_.end(), [](auto & a, auto & b) {return a.distance < b.distance;});
  }

  float operator()(const Surface & s, float low, float high) const
  {
    const int a = std::clamp<int>(
      std::ceil((s.z + low - grid_.origin.z()) / grid_.resolution), 0, size_ - 1);
    const int b = std::clamp<int>(
      std::ceil((s.z + high - grid_.origin.z()) / grid_.resolution), a, size_ - 1);
    for (const auto & o : disc_) {
      const int x = s.x + o.dx, y = s.y + o.dy;
      if (x >= 0 && y >= 0 && x < grid_.size.x() && y < grid_.size.y() &&
        occupied_[at(x, y) + b] > occupied_[at(x, y) + a])
      {
        return o.distance;
      }
    }
    return kInfinity;
  }

private:
  size_t at(int x, int y) const {return (static_cast<size_t>(x) * grid_.size.y() + y) * size_;}

  struct Offset {int dx, dy; float distance;};
  const Grid & grid_;
  const int size_;
  std::vector<int> occupied_;
  std::vector<Offset> disc_;
};

}

namespace {
constexpr float kSameNode = 0.15f;
}

Roadmap make_roadmap(
  const Robot & robot, const Grid & grid, const Terrain & terrain, const std::vector<Surface> & places)
{
  Roadmap map;
  map.origin_ = grid.origin;
  map.pace_ = 1.0f / robot.speed;
  const auto cost_factor = [&](float clearance) {
      return 1.0f + 2.0f * std::clamp((robot.radius + kComfort - clearance) / kComfort, 0.0f, 1.0f);
    };

  map.spacing_ = grid.resolution;
  map.size_x_ = grid.size.x();
  map.size_y_ = grid.size.y();
  map.columns_.resize(map.size_x_ * map.size_y_);
  const Clearance clearance(grid, robot.radius + kComfort);
  std::vector<float> distance(places.size());
#pragma omp parallel for schedule(dynamic, 256)
  for (size_t i = 0; i < places.size(); ++i) {
    const float low = robot.stairs ? 2.0f * robot.max_step : robot.max_step + 0.05f;
    distance[i] = clearance(places[i], low, robot.sensor_height + 0.1f);
  }
  for (size_t i = 0; i < places.size(); ++i) {
    const Surface & s = places[i];
    Vec position = terrain.columns.centre({s.x, s.y, 0});
    position.z() = s.z;
    if (distance[i] >= robot.radius &&
      map.find(position.x(), position.y(), position.z(), kSameNode) < 0)
    {
      map.columns_[s.x * map.size_y_ + s.y].push_back(map.nodes.size());
      map.nodes.push_back(position);
      map.penalty_.push_back(
        cost_factor(distance[i]) * (s.kind == Ground::Stairs ? 1.5f : 1.0f));
    }
  }

  map.edges.resize(map.nodes.size());
#pragma omp parallel for schedule(dynamic, 256)
  for (size_t i = 0; i < map.nodes.size(); ++i) {
    const Vec & p = map.nodes[i];
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        if (!dx && !dy) {
          continue;
        }
        const int j = map.find(p.x() + dx * map.spacing_, p.y() + dy * map.spacing_, p.z(),
            robot.max_step);
        if (j >= 0) {
          const float factor = 0.5f * (map.penalty_[i] + map.penalty_[j]);
          map.edges[i].push_back({j, factor * (map.nodes[j] - p).norm() / robot.speed});
        }
      }
    }
  }
  return map;
}
