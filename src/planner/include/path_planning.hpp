#pragma once

#include <string>
#include <vector>

#include "mapping.hpp"
#include "terrain_analysis.hpp"

struct Robot
{
  std::string name;
  bool stairs = false;
  float speed = 1.0f;
  float radius = 0.35f;
  float sensor_height = 0.4f;
  float max_step = 0.1f;
};

struct Roadmap
{
  struct Edge {int to; float time;};

  std::vector<Vec> nodes;
  std::vector<std::vector<Edge>> edges;

  int nearest(const Vec & position, float max_distance) const;

  struct Tree {std::vector<float> time; std::vector<int> parent;};
  Tree shortest_paths(int from) const;
  std::vector<int> search(int from, int to) const;
  std::vector<Vec> waypoints(const std::vector<int> & path, float spacing) const;

private:
  friend Roadmap make_roadmap(
    const Robot &, const Grid &, const Terrain &, const std::vector<Surface> &);
  int find(float x, float y, float z, float tolerance) const;

  Vec origin_;
  float spacing_ = 0.1f;
  float pace_ = 1.0f;
  int size_x_ = 0, size_y_ = 0;
  std::vector<std::vector<int>> columns_;
  std::vector<float> penalty_;
};

Roadmap make_roadmap(
  const Robot & robot, const Grid & grid, const Terrain & terrain, const std::vector<Surface> & places);
