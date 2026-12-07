#pragma once

#include <vector>

#include "mapping.hpp"

enum class Ground : uint8_t {
  Flat,
  Stairs,
  Obstacle,
  Unknown,
};

struct Surface
{
  int x, y;
  float z;
  float slope;
  Ground kind;
};

struct TerrainParameters
{
  float radius = 0.5f;
  int min_points = 10;
  float min_spread = 0.05f;
  float stairs_slope = 0.17f;
  float max_slope = 0.8f;
  float min_stairs_rise = 0.3f;
  float max_step = 0.2f;
  float headroom = 0.5f;
  float obstacle_low = 0.1f, obstacle_high = 0.6f;
};

struct Terrain
{
  Grid columns;
  std::vector<int> first;
  std::vector<Surface> surfaces;

  int column(int x, int y) const {return x * columns.size.y() + y;}
  bool inside(int x, int y) const
  {
    return x >= 0 && y >= 0 && x < columns.size.x() && y < columns.size.y();
  }
  int find(int x, int y, float z, float tolerance) const;
  Vec position(int surface) const;
};

Terrain analyse_terrain(const Grid & grid, const TerrainParameters & parameters);

float highest_above(const Grid & grid, const TerrainParameters & p, int x, int y, float ground);
