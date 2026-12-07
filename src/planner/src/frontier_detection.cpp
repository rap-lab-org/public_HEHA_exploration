#include "frontier_detection.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>
#include <utility>

namespace
{

struct Item
{
  Vec position;
  Vec outward;
  std::vector<char> robots;
};

std::vector<std::vector<Item>> cluster(
  const std::vector<Item> & items, float resolution, const FrontierParameters & p)
{
  constexpr int kReach = 2;
  const auto key = [&](const Vec & v) {
      return std::make_pair(
        static_cast<int>(std::lround(v.x() / resolution)),
        static_cast<int>(std::lround(v.y() / resolution)));
    };
  std::map<std::pair<int, int>, std::vector<int>> index;
  for (size_t i = 0; i < items.size(); ++i) {
    index[key(items[i].position)].push_back(i);
  }
  std::vector<char> done(items.size());
  std::vector<std::vector<Item>> out;
  for (size_t seed = 0; seed < items.size(); ++seed) {
    if (done[seed]) {
      continue;
    }
    done[seed] = true;
    std::vector<Item> members{items[seed]};
    for (size_t m = 0; m < members.size(); ++m) {
      const auto [x, y] = key(members[m].position);
      for (int dx = -kReach; dx <= kReach; ++dx) {
        for (int dy = -kReach; dy <= kReach; ++dy) {
          const auto found = index.find({x + dx, y + dy});
          if (found == index.end()) {
            continue;
          }
          for (int next : found->second) {
            if (!done[next] &&
              std::abs(items[next].position.z() - members[m].position.z()) < 2.0f * p.max_step)
            {
              done[next] = true;
              members.push_back(items[next]);
            }
          }
        }
      }
    }
    out.push_back(std::move(members));
  }
  return out;
}

void split(std::vector<Item> items, const FrontierParameters & p, std::vector<Frontier> & out)
{
  if (static_cast<int>(items.size()) < p.min_cells) {
    return;
  }
  Vec mean = Vec::Zero();
  for (const Item & c : items) {
    mean += c.position / items.size();
  }
  Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
  for (const Item & c : items) {
    covariance += (c.position - mean) * (c.position - mean).transpose();
  }
  const Eigen::JacobiSVD<Eigen::Matrix3f> svd(covariance, Eigen::ComputeFullU);
  const Vec axis = svd.matrixU().col(0);
  float from = 0.0f, to = 0.0f;
  for (const Item & c : items) {
    from = std::min(from, axis.dot(c.position - mean));
    to = std::max(to, axis.dot(c.position - mean));
  }
  if (to - from > p.max_size) {
    const float middle = 0.5f * (from + to);
    const auto second = std::partition(items.begin(), items.end(), [&](const Item & c) {
          return axis.dot(c.position - mean) < middle;
        });
    split({items.begin(), second}, p, out);
    split({second, items.end()}, p, out);
    return;
  }
  Frontier f;
  f.robots.assign(items[0].robots.size(), false);
  float closest = INFINITY;
  Vec outward = Vec::Zero();
  for (const Item & c : items) {
    f.cells.push_back(c.position);
    outward += c.outward;
    for (size_t r = 0; r < c.robots.size(); ++r) {
      f.robots[r] |= c.robots[r];
    }
    if ((c.position - mean).squaredNorm() < closest) {
      closest = (c.position - mean).squaredNorm();
      f.centre = c.position;
    }
  }
  f.outward = outward.norm() > 0.25f * items.size() ? outward.normalized() : Vec::Zero();
  out.push_back(std::move(f));
}

}

std::vector<Frontier> find_frontiers(
  const std::vector<OccupancyMap> & maps, const FrontierParameters & p)
{
  if (maps.empty()) {
    return {};
  }
  const float resolution = maps[0].resolution;
  std::map<std::tuple<int, int, int>, Item> cells;
  for (size_t r = 0; r < maps.size(); ++r) {
    for (size_t i = 0; i < maps[r].frontier.size(); ++i) {
      const Vec & v = maps[r].frontier[i];
      const auto key = std::make_tuple(
        static_cast<int>(std::lround(v.x() / resolution)),
        static_cast<int>(std::lround(v.y() / resolution)),
        static_cast<int>(std::lround(v.z() / (2.0f * p.max_step))));
      auto [it, added] =
        cells.try_emplace(key, Item{v, Vec::Zero(), std::vector<char>(maps.size())});
      it->second.outward += maps[r].outward[i];
      it->second.robots[r] = true;
    }
  }
  std::vector<Item> items;
  for (auto & [key, item] : cells) {
    items.push_back(std::move(item));
  }
  std::vector<Frontier> out;
  for (std::vector<Item> & c : cluster(items, resolution, p)) {
    split(std::move(c), p, out);
  }
  return out;
}
