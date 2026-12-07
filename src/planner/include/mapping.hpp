#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

using Vec = Eigen::Vector3f;
using Cell = Eigen::Vector3i;

enum class Voxel : uint8_t {Unknown = 0, Occupied = 2};

struct Grid
{
  Vec origin = Vec::Zero();
  float resolution = 0.1f;
  Cell size = Cell::Zero();
  std::vector<Voxel> voxels;
  std::vector<float> height;
  std::vector<uint8_t> upward;

  bool inside(const Cell & c) const
  {
    return (c.array() >= 0).all() && (c.array() < size.array()).all();
  }
  size_t index(const Cell & c) const
  {
    return (static_cast<size_t>(c.x()) * size.y() + c.y()) * size.z() + c.z();
  }
  Voxel at(const Cell & c) const {return inside(c) ? voxels[index(c)] : Voxel::Unknown;}
  Cell cell(const Vec & p) const
  {
    return ((p - origin) / resolution).array().floor().cast<int>();
  }
  Vec centre(const Cell & c) const
  {
    return origin + resolution * (c.cast<float>() + Vec::Constant(0.5f));
  }
};

class SharedMap
{
public:
  SharedMap(double resolution, const Vec & low, const Vec & high, double max_range);

  void insert(const std::vector<Vec> & points, const Vec & origin);
  void stand(const Vec & ground, float radius);
  Grid grid() const;
  float resolution() const {return bounds_.resolution;}

private:
  void add(size_t i, float z, bool from_above);

  mutable std::mutex mutex_;
  Grid bounds_;
  float max_range_;
  std::vector<float> height_sum_;
  std::vector<uint32_t> count_;
  std::vector<uint8_t> upward_;
};
