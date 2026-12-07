#include "global_planning.hpp"

#include <pybind11/embed.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>

namespace py = pybind11;

namespace rch
{

namespace
{

constexpr double kUnreachable = 1e9;

void start_python()
{
  static std::once_flag once;
  std::call_once(once, [] {
      py::initialize_interpreter();
      PyEval_SaveThread();
    });
}

}

Plan solve(const Instance & instance, double time_limit)
{
  start_python();
  py::gil_scoped_acquire gil;
  const int robots = instance.start.size();
  const int targets = robots ? instance.start[0].size() : 0;
  const auto type = [](int i) {return "robot" + std::to_string(i);};

  std::vector<int> agents;
  for (int i = 0; i < robots; ++i) {
    if (std::any_of(instance.start[i].begin(), instance.start[i].end(),
      [](double c) {return std::isfinite(c);}))
    {
      agents.push_back(i);
    }
  }
  Plan plan;
  if (agents.empty() || targets == 0) {
    return plan;
  }
  const int depots = agents.size(), nodes = depots + targets;

  py::object planner = py::module_::import("pyrch").attr("Planner")();
  for (int d = 0; d < depots; ++d) {
    planner.attr("add_depot")(d, py::arg("x") = 0.0, py::arg("y") = 0.0);
    py::list own;
    own.append(type(agents[d]));
    planner.attr("add_assignment")(d, own);
  }
  for (int v = 0; v < targets; ++v) {
    planner.attr("add_target")(depots + v, py::arg("x") = 0.0, py::arg("y") = 0.0);
    py::list types;
    for (int i : agents) {
      if (std::isfinite(instance.start[i][v])) {
        types.append(type(i));
      }
    }
    planner.attr("add_assignment")(depots + v, types);
  }
  for (int d = 0; d < depots; ++d) {
    const int i = agents[d];
    planner.attr("add_agent")(
      py::arg("agent_id") = d, py::arg("agent_type") = type(i), py::arg("start_node") = d,
      py::arg("end_node") = d);
    std::vector<std::vector<double>> cost(nodes, std::vector<double>(nodes, kUnreachable));
    for (int a = 0; a < nodes; ++a) {
      cost[a][a] = 0.0;
    }
    for (int v = 0; v < targets; ++v) {
      cost[d][depots + v] = instance.start[i][v];
      cost[depots + v][d] = 0.0;
      for (int u = 0; u < targets; ++u) {
        if (u != v) {
          cost[depots + u][depots + v] = instance.travel[i][u][v];
        }
      }
    }
    for (auto & row : cost) {
      for (double & c : row) {
        c = std::isfinite(c) ? c : kUnreachable;
      }
    }
    planner.attr("set_cost_matrix")(type(i), cost);
  }
  planner.attr("set_options")(
    py::arg("return_to_end") = false, py::arg("objective") = "min_max",
    py::arg("time_limit") = time_limit);

  const py::dict result = planner.attr("solve")();
  if (result["status"].cast<std::string>() != "success") {
    return plan;
  }
  plan.paths.assign(robots, {});
  plan.costs.assign(robots, 0.0);
  for (const py::handle route : result["routes"]) {
    const int i = agents[route["agent_id"].cast<int>()];
    for (const py::handle node : route["path"]) {
      const int n = node.cast<int>();
      if (n >= depots) {
        plan.paths[i].push_back(n - depots);
      }
    }
    plan.costs[i] = route["cost"].cast<double>();
  }
  plan.makespan = *std::max_element(plan.costs.begin(), plan.costs.end());
  plan.found = plan.makespan < kUnreachable;
  return plan;
}

}

namespace
{

rch::Plan solve(
  const std::vector<std::pair<float, int>> & order, const std::vector<int> & goals,
  const PlanningGraph & graph, const std::vector<char> & taking_part, double time_limit)
{
  const auto & vertices = graph.vertices;
  const auto & roadmaps = graph.roadmaps;
  const auto & from_robot = graph.from_robot;
  const int robots = taking_part.size(), nodes = order.size();
  rch::Instance in;
  in.start.assign(robots, std::vector<double>(nodes, rch::kForbidden));
  in.travel.assign(
    robots, std::vector<std::vector<double>>(nodes, std::vector<double>(nodes, rch::kForbidden)));
#pragma omp parallel for collapse(2) schedule(dynamic)
  for (int i = 0; i < robots; ++i) {
    for (int u = -1; u < nodes; ++u) {
      const int from = u < 0 ? goals[i] : order[u].second;
      Roadmap::Tree tree;
      double before = 0.0;
      if (u < 0 && from < 0) {
        tree = from_robot[i];
      } else if (vertices[i][from] >= 0) {
        tree = roadmaps[i].shortest_paths(vertices[i][from]);
        before = u < 0 ? from_robot[i].time[vertices[i][from]] : 0.0;
      }
      if (tree.time.empty() || !taking_part[i]) {
        continue;
      }
      auto & costs = u < 0 ? in.start[i] : in.travel[i][u];
      for (int v = 0; v < nodes; ++v) {
        const int to = vertices[i][order[v].second];
        if (to >= 0) {
          costs[v] = before + tree.time[to];
        }
      }
    }
  }
  return rch::solve(in, time_limit);
}

}

rch::Plan plan_globally(
  const PlanningGraph & graph, const std::vector<char> & global, const std::vector<char> & local,
  size_t max_frontiers, double time_limit, std::vector<int> & goals,
  std::vector<std::vector<int>> & routes)
{
  const auto & [frontiers, vertices, roadmaps, from_robot] = graph;
  const int robots = global.size();
  if (std::none_of(global.begin(), global.end(), [](char g) {return g;})) {
    return {};
  }
  std::vector<char> planned(frontiers.size());
  for (int i = 0; i < robots; ++i) {
    for (int k : routes[i]) {
      planned[k] = true;
    }
  }
  std::vector<std::pair<float, int>> order;
  for (size_t k = 0; k < frontiers.size(); ++k) {
    float time = INFINITY;
    for (int i = 0; i < robots; ++i) {
      if (global[i] && vertices[i][k] >= 0) {
        time = std::min(time, from_robot[i].time[vertices[i][k]]);
      }
    }
    if (std::isfinite(time) && !planned[k] && !local[k]) {
      order.emplace_back(time, k);
    }
  }
  std::sort(order.begin(), order.end());
  order.resize(std::min(order.size(), max_frontiers));
  std::vector<int> starts(robots, -1);
  const rch::Plan plan = solve(order, starts, graph, global, time_limit);
  if (plan.found) {
    for (int i = 0; i < robots; ++i) {
      if (!global[i]) {
        continue;
      }
      for (int node : plan.paths[i]) {
        routes[i].push_back(order[node].second);
      }
      if (!routes[i].empty()) {
        goals[i] = routes[i][0];
      }
    }
  }
  return plan;
}
