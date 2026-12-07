#include "local_planning.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace tsp
{

namespace
{

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr int kExact = 13;

double length(const std::vector<std::vector<double>> & cost, const std::vector<int> & order)
{
  double sum = 0.0;
  int last = 0;
  for (int v : order) {
    sum += cost[last][v];
    last = v;
  }
  return sum + cost[last][0];
}

std::vector<int> exact(const std::vector<std::vector<double>> & cost)
{
  const int n = cost.size() - 1;
  const int sets = 1 << n;
  std::vector<double> best(sets * n, kInfinity);
  std::vector<int> before(sets * n, -1);
  for (int v = 0; v < n; ++v) {
    best[(1 << v) * n + v] = cost[0][v + 1];
  }
  for (int set = 1; set < sets; ++set) {
    for (int v = 0; v < n; ++v) {
      const double here = best[set * n + v];
      if (!(set & (1 << v)) || !std::isfinite(here)) {
        continue;
      }
      for (int u = 0; u < n; ++u) {
        if (set & (1 << u)) {
          continue;
        }
        const int next = (set | (1 << u)) * n + u;
        const double value = here + cost[v + 1][u + 1];
        if (value < best[next]) {
          best[next] = value;
          before[next] = v;
        }
      }
    }
  }
  const int all = sets - 1;
  int last = -1;
  double shortest = kInfinity;
  for (int v = 0; v < n; ++v) {
    const double value = best[all * n + v] + cost[v + 1][0];
    if (value < shortest) {
      shortest = value;
      last = v;
    }
  }
  if (last < 0) {
    return {};
  }
  std::vector<int> order;
  for (int set = all, v = last; v >= 0; ) {
    order.push_back(v + 1);
    const int previous = before[set * n + v];
    set &= ~(1 << v);
    v = previous;
  }
  std::reverse(order.begin(), order.end());
  return order;
}

std::vector<int> approximate(const std::vector<std::vector<double>> & cost)
{
  const int n = cost.size();
  std::vector<int> order;
  std::vector<char> done(n);
  done[0] = true;
  for (int last = 0; static_cast<int>(order.size()) < n - 1; ) {
    int next = -1;
    for (int v = 1; v < n; ++v) {
      if (!done[v] && (next < 0 || cost[last][v] < cost[last][next])) {
        next = v;
      }
    }
    done[next] = true;
    order.push_back(next);
    last = next;
  }
  for (bool better = true; better; ) {
    better = false;
    for (size_t i = 0; i < order.size(); ++i) {
      for (size_t j = 0; j < order.size(); ++j) {
        std::vector<int> moved = order;
        const int v = moved[i];
        moved.erase(moved.begin() + i);
        moved.insert(moved.begin() + j, v);
        if (length(cost, moved) < length(cost, order) - 1e-9) {
          order = moved;
          better = true;
        }
      }
    }
  }
  return std::isfinite(length(cost, order)) ? order : std::vector<int>();
}

}

std::vector<int> solve(const std::vector<std::vector<double>> & cost)
{
  if (cost.size() < 2) {
    return {};
  }
  return static_cast<int>(cost.size()) <= kExact ? exact(cost) : approximate(cost);
}

}

namespace
{

std::vector<int> tour(
  const LocalParameters & p, int i, const std::vector<int> & nearby, const PlanningGraph & graph,
  const std::vector<std::vector<char>> & capable, const std::vector<int> & visitors, int active)
{
  const auto & [frontiers, vertices, roadmaps, from_robot] = graph;
  const int n = nearby.size() + 1;
  std::vector<std::vector<double>> cost(n, std::vector<double>(n, 0.0));
#pragma omp parallel for
  for (int u = 1; u < n; ++u) {
    const Roadmap::Tree tree = roadmaps[i].shortest_paths(vertices[i][nearby[u - 1]]);
    for (int v = 1; v < n; ++v) {
      cost[u][v] = tree.time[vertices[i][nearby[v - 1]]];
    }
  }
  for (int v = 1; v < n; ++v) {
    const int k = nearby[v - 1];
    const double c = from_robot[i].time[vertices[i][k]];
    int hetero = 0;
    for (size_t h = 0; h < frontiers.size(); ++h) {
      if (visitors[h] < active && capable[i][h]) {
        for (const Vec & cell : frontiers[h].cells) {
          hetero += (cell - frontiers[k].centre).norm() <= p.hetero_radius;
        }
      }
    }
    cost[0][v] = std::max(c - p.alpha * hetero / p.hetero_count, 0.0);
    cost[v][0] = c;
  }
  return tsp::solve(cost);
}

void keep_plan(
  int i, const std::vector<Vec> & plan, const std::vector<Frontier> & frontiers,
  const std::vector<std::vector<int>> & vertices, const std::vector<int> & goals,
  std::vector<std::vector<int>> & routes)
{
  if (goals[i] < 0) {
    return;
  }
  routes[i] = {goals[i]};
  for (const Vec & centre : plan) {
    for (size_t k = 0; k < frontiers.size(); ++k) {
      const int f = k;
      const bool used = std::find(goals.begin(), goals.end(), f) != goals.end() ||
        std::find(routes[i].begin(), routes[i].end(), f) != routes[i].end();
      if (!used && vertices[i][k] >= 0 &&
        (frontiers[k].centre - centre).norm() < kSameFrontier)
      {
        routes[i].push_back(k);
        break;
      }
    }
  }
}

}

namespace
{

bool in_local_area(
  const LocalParameters & p, const PlanningGraph & graph, const Vec & position, int i, int k)
{
  const Vec d = graph.frontiers[k].centre - position;
  return !graph.from_robot[i].time.empty() && std::abs(d.x()) <= 0.5f * p.size &&
         std::abs(d.y()) <= 0.5f * p.size && std::abs(d.z()) <= p.height;
}

}

std::vector<char> local_frontiers(
  const LocalParameters & p, const PlanningGraph & graph, const std::vector<Vec> & positions)
{
  std::vector<char> local(graph.frontiers.size());
  for (size_t k = 0; k < local.size(); ++k) {
    for (size_t i = 0; i < positions.size(); ++i) {
      local[k] |= graph.vertices[i][k] >= 0 && in_local_area(p, graph, positions[i], i, k);
    }
  }
  return local;
}

std::vector<char> plan_locally(
  const LocalParameters & p, const PlanningGraph & graph, std::vector<LocalRobot> & members,
  std::vector<int> & goals, std::vector<std::vector<int>> & routes)
{
  const auto & [frontiers, vertices, roadmaps, from_robot] = graph;
  const int robots = members.size(), count = frontiers.size();
  std::vector<std::vector<char>> capable(robots, std::vector<char>(count));
  std::vector<int> visitors(count);
#pragma omp parallel for collapse(2)
  for (int i = 0; i < robots; ++i) {
    for (int k = 0; k < count; ++k) {
      capable[i][k] = frontiers[k].robots[i] && !from_robot[i].time.empty();
    }
  }
  int active = 0;
  for (int i = 0; i < robots; ++i) {
    active += !from_robot[i].time.empty();
    for (int k = 0; k < count; ++k) {
      visitors[k] += capable[i][k];
    }
  }
  const auto is_local = [&](int i, int k) {
      return in_local_area(p, graph, members[i].position, i, k);
    };
  const auto time = [&](int i, int k) {return from_robot[i].time[vertices[i][k]];};

  std::vector<char> global(robots);
  for (int i = 0; i < robots; ++i) {
    if (!from_robot[i].time.empty() && !members[i].due) {
      keep_plan(i, members[i].plan, frontiers, vertices, goals, routes);
      global[i] = members[i].global;
    }
  }

  std::vector<int> owner(count, -1);
  for (int k = 0; k < count; ++k) {
    for (int i = 0; i < robots; ++i) {
      if (from_robot[i].time.empty() || vertices[i][k] < 0 || !is_local(i, k)) {
        continue;
      }
      const int o = owner[k];
      const bool first = o < 0 || time(i, k) < time(o, k);
      if (visitors[k] < active ?
        o < 0 || members[i].priority > members[o].priority ||
        (members[i].priority == members[o].priority && first) : first)
      {
        owner[k] = i;
      }
    }
  }

  std::vector<int> by_priority(robots);
  std::iota(by_priority.begin(), by_priority.end(), 0);
  std::stable_sort(by_priority.begin(), by_priority.end(), [&](int a, int b) {
      return members[a].priority > members[b].priority;
    });
  for (int i : by_priority) {
    LocalRobot & m = members[i];
    if (from_robot[i].time.empty() || !m.due) {
      continue;
    }
    std::vector<int> nearby;
    for (int k = 0; k < count; ++k) {
      bool taken = owner[k] != i && goals[i] != k;
      for (int j = 0; j < robots && !taken; ++j) {
        taken = j != i && (goals[j] == k ||
          std::find(routes[j].begin(), routes[j].end(), k) != routes[j].end());
      }
      if (!taken) {
        nearby.push_back(k);
      }
    }
    std::sort(nearby.begin(), nearby.end(), [&](int a, int b) {return time(i, a) < time(i, b);});
    if (static_cast<int>(nearby.size()) > p.max_frontiers) {
      nearby.resize(p.max_frontiers);
    }
    std::vector<int> order;
    if (static_cast<int>(nearby.size()) >= p.min_frontiers) {
      order = tour(p, i, nearby, graph, capable, visitors, active);
    }
    const bool was_global = m.global;
    m.global = order.empty();
    if (m.global) {
      global[i] = true;
      if (was_global && goals[i] >= 0) {
        keep_plan(i, m.plan, frontiers, vertices, goals, routes);
        global[i] = false;
      }
      continue;
    }
    routes[i].clear();
    for (int v : order) {
      routes[i].push_back(nearby[v - 1]);
    }
    goals[i] = routes[i][0];
    m.planned = true;
  }
  return global;
}
