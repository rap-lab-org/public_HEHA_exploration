#include "frontier_vertices.hpp"

#include <algorithm>
#include <cmath>

namespace
{

bool unblocked(const Grid & grid, const Vec & from, const Vec & to)
{
  const Vec d = to - from;
  const int steps = std::ceil(d.norm() / (0.5f * grid.resolution));
  for (int i = 1; i < steps; ++i) {
    const Cell c = grid.cell(from + d * (static_cast<float>(i) / steps));
    if (grid.inside(c) && grid.at(c) == Voxel::Occupied) {
      return false;
    }
  }
  return true;
}

}

int find_vertex(
  const Frontier & frontier, const Roadmap & roadmap, const Roadmap::Tree & from_robot,
  const Grid & grid, float sensor_height, float max_distance)
{
  std::vector<std::pair<float, int>> candidates;
  for (size_t i = 0; i < roadmap.nodes.size(); ++i) {
    const Vec & node = roadmap.nodes[i];
    const float distance = (node - frontier.centre).norm();
    const Vec away(node.x() - frontier.centre.x(), node.y() - frontier.centre.y(), 0);
    const bool behind = frontier.outward.dot(away) <= -0.5f * away.norm() && !away.isZero();
    if (distance < max_distance && std::isfinite(from_robot.time[i]) &&
      (behind || frontier.outward.isZero()))
    {
      candidates.emplace_back(distance, i);
    }
  }
  std::sort(candidates.begin(), candidates.end());
  const Vec lidar(0, 0, sensor_height);
  const Vec target = frontier.centre + lidar;
  for (const auto & [distance, i] : candidates) {
    if (unblocked(grid, roadmap.nodes[i] + lidar, target)) {
      return i;
    }
  }
  return -1;
}
