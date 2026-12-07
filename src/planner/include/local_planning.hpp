#pragma once

#include <vector>

#include "mapping.hpp"
#include "frontier_vertices.hpp"

namespace tsp
{

std::vector<int> solve(const std::vector<std::vector<double>> & cost);

}

struct LocalParameters
{
  float size = 7.0f;
  float height = 1.5f;
  double period = 2.5;
  float alpha = 0.6f;
  float hetero_radius = 2.0f;
  float hetero_count = 25.0f;
  int max_frontiers = 12;
  int min_frontiers = 1;
};

struct LocalRobot
{
  Vec position;
  int priority = 0;
  bool due = true;
  bool global = false;
  std::vector<Vec> plan;
  bool planned = false;
};

std::vector<char> local_frontiers(
  const LocalParameters & parameters, const PlanningGraph & graph,
  const std::vector<Vec> & positions);

std::vector<char> plan_locally(
  const LocalParameters & parameters, const PlanningGraph & graph, std::vector<LocalRobot> & robots,
  std::vector<int> & goals, std::vector<std::vector<int>> & routes);
