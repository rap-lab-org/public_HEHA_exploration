#pragma once

#include <vector>

#include "frontier_detection.hpp"
#include "mapping.hpp"
#include "path_planning.hpp"

int find_vertex(
  const Frontier & frontier, const Roadmap & roadmap, const Roadmap::Tree & from_robot,
  const Grid & grid, float sensor_height, float max_distance);

struct PlanningGraph
{
  const std::vector<Frontier> & frontiers;
  const std::vector<std::vector<int>> & vertices;
  const std::vector<Roadmap> & roadmaps;
  const std::vector<Roadmap::Tree> & from_robot;
};
