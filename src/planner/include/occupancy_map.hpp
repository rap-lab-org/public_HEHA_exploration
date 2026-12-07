#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <vector>

#include "mapping.hpp"
#include "terrain_analysis.hpp"

struct Mobility
{
  float max_step = 0.1f;
  bool stairs = false;
};

struct OccupancyMap
{
  static constexpr int8_t kFree = 0, kOccupied = 100, kUnknown = -1;

  Eigen::Vector2f origin = Eigen::Vector2f::Zero();
  float resolution = 0.1f;
  int size_x = 0, size_y = 0;
  std::vector<int8_t> cells;
  std::vector<Surface> places;
  std::vector<Vec> frontier;
  std::vector<Vec> outward;

  bool inside(int x, int y) const {return x >= 0 && y >= 0 && x < size_x && y < size_y;}
  int index(int x, int y) const {return y * size_x + x;}
  int8_t at(int x, int y) const {return cells[index(x, y)];}
};

OccupancyMap occupancy_map(
  const Grid & grid, const Terrain & terrain, const TerrainParameters & parameters,
  const Mobility & mobility, const Vec & start);
