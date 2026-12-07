#include "mapping.hpp"

#include <algorithm>
#include <cmath>

SharedMap::SharedMap(double resolution, const Vec & low, const Vec & high, double max_range)
: max_range_(max_range)
{
  bounds_.resolution = resolution;
  bounds_.origin = low;
  bounds_.size = ((high - low) / resolution).array().round().cast<int>();
  const size_t n = static_cast<size_t>(bounds_.size.x()) * bounds_.size.y() * bounds_.size.z();
  height_sum_.assign(n, 0.0f);
  count_.assign(n, 0);
  upward_.assign(n, 0);
}

void SharedMap::add(size_t i, float z, bool from_above)
{
  height_sum_[i] += z;
  ++count_[i];
  upward_[i] |= from_above;
}

void SharedMap::insert(const std::vector<Vec> & points, const Vec & origin)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const Vec & p : points) {
    const Cell c = bounds_.cell(p);
    if ((p - origin).norm() >= max_range_ || !bounds_.inside(c)) {
      continue;
    }
    add(bounds_.index(c), p.z() - bounds_.centre(c).z(), p.z() < origin.z() - bounds_.resolution);
  }
}

void SharedMap::stand(const Vec & ground, float radius)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const Cell c = bounds_.cell(ground);
  const int reach = std::floor(radius / bounds_.resolution);
  const int near = 2;
  for (int dx = -reach; dx <= reach; ++dx) {
    for (int dy = -reach; dy <= reach; ++dy) {
      const Cell d = c + Cell(dx, dy, 0);
      if (dx * dx + dy * dy > reach * reach || !bounds_.inside(d)) {
        continue;
      }
      bool seen = false;
      for (int dz = -near; dz <= near; ++dz) {
        const Cell e = d + Cell(0, 0, dz);
        seen |= bounds_.inside(e) && count_[bounds_.index(e)] > 0;
      }
      if (!seen) {
        add(bounds_.index(d), ground.z() - bounds_.centre(d).z(), true);
      }
    }
  }
}

Grid SharedMap::grid() const
{
  Grid g = bounds_;
  g.voxels.assign(count_.size(), Voxel::Unknown);
  g.height.assign(count_.size(), 0.0f);
  g.upward.assign(count_.size(), 0);
  std::lock_guard<std::mutex> lock(mutex_);
#pragma omp parallel for schedule(static)
  for (int x = 0; x < g.size.x(); ++x) {
    for (int y = 0; y < g.size.y(); ++y) {
      for (int z = 0; z < g.size.z(); ++z) {
        const size_t i = g.index({x, y, z});
        if (count_[i]) {
          g.voxels[i] = Voxel::Occupied;
          g.height[i] = g.centre({x, y, z}).z() + height_sum_[i] / count_[i];
          g.upward[i] = upward_[i];
        }
      }
    }
  }
  return g;
}
