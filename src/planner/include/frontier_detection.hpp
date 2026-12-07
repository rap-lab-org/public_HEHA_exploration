#pragma once

#include <vector>

#include "mapping.hpp"
#include "occupancy_map.hpp"

constexpr float kSameFrontier = 1.0f;

struct Frontier
{
  std::vector<Vec> cells;
  Vec centre;
  Vec outward;
  std::vector<char> robots;
};

struct FrontierParameters
{
  int min_cells = 4;
  float max_size = 2.5f;
  float max_step = 0.2f;
};

std::vector<Frontier> find_frontiers(
  const std::vector<OccupancyMap> & maps, const FrontierParameters & parameters);
