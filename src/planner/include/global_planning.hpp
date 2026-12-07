#pragma once

#include <limits>
#include <vector>

#include "frontier_vertices.hpp"

namespace rch
{

constexpr double kForbidden = std::numeric_limits<double>::infinity();

struct Instance
{
  std::vector<std::vector<double>> start;
  std::vector<std::vector<std::vector<double>>> travel;
};

struct Plan
{
  bool found = false;
  std::vector<std::vector<int>> paths;
  std::vector<double> costs;
  double makespan = 0.0;
};

Plan solve(const Instance & instance, double time_limit);

}

rch::Plan plan_globally(
  const PlanningGraph & graph, const std::vector<char> & global, const std::vector<char> & local,
  size_t max_frontiers, double time_limit, std::vector<int> & goals,
  std::vector<std::vector<int>> & routes);
