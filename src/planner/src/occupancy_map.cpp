#include "occupancy_map.hpp"

#include <cmath>

namespace
{

constexpr std::pair<int, int> kSides[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
constexpr float kStartRadius = 0.3f;
constexpr float kStartHeight = 0.2f;

bool walks_on(const Surface & s, const Mobility & m)
{
  return s.kind == Ground::Flat || (m.stairs && s.kind == Ground::Stairs);
}

struct Neighbour
{
  int8_t state;
  int surface;
};

Neighbour look_at(
  const Grid & grid, const Terrain & terrain, const TerrainParameters & p, const Mobility & m,
  int x, int y, float height)
{
  const int c = terrain.column(x, y);
  int best = -1;
  bool something = false;
  for (int i = terrain.first[c]; i < terrain.first[c + 1]; ++i) {
    const Surface & s = terrain.surfaces[i];
    const bool step = std::abs(s.z - height) <= m.max_step;
    if (step && walks_on(s, m) &&
      (best < 0 || std::abs(s.z - height) < std::abs(terrain.surfaces[best].z - height)))
    {
      best = i;
    }
    something |= s.z <= height + p.obstacle_high && !(step && s.kind == Ground::Unknown) &&
      !(step && walks_on(s, m));
  }
  if (best >= 0) {
    return {OccupancyMap::kFree, best};
  }
  if (something || highest_above(grid, p, x, y, height) > height + m.max_step) {
    return {OccupancyMap::kOccupied, -1};
  }
  return {OccupancyMap::kUnknown, -1};
}

}

OccupancyMap occupancy_map(
  const Grid & grid, const Terrain & terrain, const TerrainParameters & p, const Mobility & m,
  const Vec & start)
{
  OccupancyMap map;
  map.origin = terrain.columns.origin.head<2>();
  map.resolution = terrain.columns.resolution;
  map.size_x = terrain.columns.size.x();
  map.size_y = terrain.columns.size.y();
  map.cells.assign(map.size_x * map.size_y, OccupancyMap::kUnknown);

  std::vector<char> reached(map.cells.size());
  std::vector<int> queue;
  const Cell centre = terrain.columns.cell(start);
  const int reach = std::floor(kStartRadius / map.resolution);
  for (int dx = -reach; dx <= reach; ++dx) {
    for (int dy = -reach; dy <= reach; ++dy) {
      const int x = centre.x() + dx, y = centre.y() + dy;
      const int i = terrain.find(x, y, start.z(), kStartHeight);
      if (dx * dx + dy * dy <= reach * reach && i >= 0 &&
        terrain.surfaces[i].kind != Ground::Obstacle && !reached[map.index(x, y)])
      {
        reached[map.index(x, y)] = true;
        queue.push_back(i);
      }
    }
  }

  for (size_t q = 0; q < queue.size(); ++q) {
    const Surface & here = terrain.surfaces[queue[q]];
    map.cells[map.index(here.x, here.y)] = OccupancyMap::kFree;
    map.places.push_back(here);
    Vec outward = Vec::Zero();
    for (const auto & [dx, dy] : kSides) {
      const int x = here.x + dx, y = here.y + dy;
      if (!map.inside(x, y) || reached[map.index(x, y)]) {
        continue;
      }
      const Neighbour n = look_at(grid, terrain, p, m, x, y, here.z);
      if (n.state == OccupancyMap::kFree) {
        reached[map.index(x, y)] = true;
        queue.push_back(n.surface);
      } else if (n.state == OccupancyMap::kOccupied) {
        map.cells[map.index(x, y)] = OccupancyMap::kOccupied;
      }
      if (n.state == OccupancyMap::kUnknown) {
        outward += Vec(dx, dy, 0);
      }
    }
    if (!outward.isZero()) {
      map.frontier.push_back(terrain.position(queue[q]));
      map.outward.push_back(outward.normalized());
    }
  }
  return map;
}
