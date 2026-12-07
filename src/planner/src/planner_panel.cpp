#include "planner_panel.hpp"

#include <QScrollBar>
#include <QVBoxLayout>
#include <cstdio>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <string>

namespace planner
{

namespace
{

const char * const kColours[] = {"#ff4d4d", "#286eff", "#ffbf26", "#66ff66"};

const char kCycle[] =
  "<p><b>One planning cycle</b> (every second, on the latest map):</p><ol>"
  "<li><b>Perception</b>, for each voxel map: terrain analysis (flat, stairs, obstacle) &rarr; "
  "the occupancy map of each robot, spread from where it stands over the ground it can walk on "
  "&rarr; frontier cells (free next to unknown) of all maps &rarr; clusters, the frontiers.</li>"
  "<li><b>Roadmap</b> of each robot: its free cells with room for it, 8-connected, edges in "
  "seconds (slower near obstacles and on stairs).</li>"
  "<li><b>Vertices</b>: for each frontier, the closest roadmap node within 1.5 m on its known "
  "side, from which the lidar sees it. Frontiers it got to but still sees, or does not get "
  "closer to in 15 s, it leaves to the others (avoided).</li>"
  "<li><b>Goals kept</b>: a robot keeps its frontier until it gets there (then it looks for 1 "
  "s) or the frontier is gone.</li>"
  "<li><b>Local planning</b>, by priority: every 2.5 s, or at once without a goal, a tour (TSP) "
  "through its frontiers in its local square (F nearby), with the hetero-frontier cost. A "
  "frontier in several local squares is one robot's: a hetero-frontier (not all robots can go "
  "there) the one's with the highest priority, any other the one's that gets there first.</li>"
  "<li><b>Global planning</b> (RCH) for robots with nothing nearby: min-max paths through the "
  "frontiers outside all local areas.</li>"
  "<li><b>Route</b>: along the roadmap to the vertex of the first frontier, and on to the next; "
  "waypoint_converter turns it into way points for the navigation stack.</li></ol>";

std::string html(const std::string & text)
{
  std::string out;
  for (char c : text) {
    out += c == '<' ? "&lt;" : c == '>' ? "&gt;" : c == '&' ? "&amp;" : std::string(1, c);
  }
  return out;
}

std::string where(const geometry_msgs::msg::Point & p)
{
  char text[64];
  std::snprintf(text, sizeof(text), "(%.1f, %.1f, %.1f)", p.x, p.y, p.z);
  return text;
}

std::string seconds(double s)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.1f s", s);
  return text;
}

std::string page(const msg::PlannerStatus & status)
{
  char text[256];
  std::string out;
  std::snprintf(text, sizeof(text), "<p>Map %.1f s old &middot; perception %.0f ms &middot; "
    "planning %.0f ms &middot; %zu frontiers</p>", status.map_age, status.perception_ms,
    status.planning_ms, status.frontiers.size());
  out += text;
  out += "<p><b>Global planning:</b> " + html(status.global_plan) + "</p>";

  for (size_t i = 0; i < status.robots.size(); ++i) {
    const msg::RobotStatus & r = status.robots[i];
    out += std::string("<h3 style=\"color:") + kColours[i % 4] + "\">" + html(r.name) + " &mdash; " +
      html(r.state) + "</h3><table cellspacing=\"2\">";
    const auto row = [&](const std::string & name, const std::string & value) {
        out += "<tr><td><i>" + name + "</i></td><td>" + value + "</td></tr>";
      };
    row("at", where(r.position));
    row("planning", html(r.planning));
    if (r.goal >= 0) {
      row("goal", "<b>F" + std::to_string(r.goal) + "</b>, vertex " + where(r.vertex) + ", " +
        seconds(r.time_to_goal) + " away; closer " + seconds(r.since_progress) +
        " ago (15 s: avoided)");
    }
    std::string route;
    for (int k : r.route) {
      route += (route.empty() ? "F" : " &rarr; F") + std::to_string(k);
    }
    row("route", route.empty() ? "&mdash;" : route);
    std::snprintf(text, sizeof(text), "%u nodes; %u frontiers within reach, %u nearby; "
      "looking at %u", r.roadmap_nodes, r.reachable, r.nearby, r.looking);
    row("graph", text);
    if (r.plan_age >= 0) {
      row("last plan", seconds(r.plan_age) + " ago");
    }
    std::string avoided;
    for (const auto & p : r.avoided) {
      avoided += (avoided.empty() ? "" : ", ") + where(p);
    }
    row("avoided", avoided.empty() ? "&mdash;" : avoided);
    row("last", r.event.empty() ? "&mdash;" : html(r.event));
    out += "</table>";
  }

  out += "<h3>Frontiers</h3><table border=\"1\" cellspacing=\"0\" cellpadding=\"3\"><tr>"
    "<th></th><th>centre</th><th>cells</th><th>area</th>";
  for (size_t i = 0; i < status.robots.size(); ++i) {
    out += std::string("<th style=\"color:") + kColours[i % 4] + "\">" +
      html(status.robots[i].name) + "</th>";
  }
  out += "<th>route of</th></tr>";
  for (size_t k = 0; k < status.frontiers.size(); ++k) {
    const msg::FrontierStatus & f = status.frontiers[k];
    out += "<tr><td><b>F" + std::to_string(k) + "</b></td><td>" + where(f.centre) + "</td><td>" +
      std::to_string(f.cells) + "</td><td>" + (f.local ? "local" : "global") + "</td>";
    for (float t : f.time) {
      out += "<td>" + (t < 0 ? std::string("&mdash;") : seconds(t)) + "</td>";
    }
    out += "<td>" + (f.robot < 0 || f.robot >= static_cast<int>(status.robots.size()) ?
      std::string("&mdash;") : html(status.robots[f.robot].name)) + "</td></tr>";
  }
  out += "</table><p><small>&mdash;: no vertex, the robot cannot get to the frontier or see it "
    "from where it can stand. In the 3D view (/planner/graph): F labels, the vertices of each "
    "robot joined to their frontiers, the edges from the robot to them (the travel times above "
    "are along its roadmap), and its local area.</small></p>";
  out += kCycle;
  return out;
}

}

PlannerPanel::PlannerPanel(QWidget * parent)
: rviz_common::Panel(parent), view_(new QTextBrowser), timer_(new QTimer(this))
{
  auto * layout = new QVBoxLayout;
  layout->setContentsMargins(0, 0, 0, 0);
  layout->addWidget(view_);
  setLayout(layout);
  view_->setHtml("<p>Waiting for /planner/status</p>" + QString(kCycle));
  connect(timer_, &QTimer::timeout, this, &PlannerPanel::refresh);
  timer_->start(250);
}

void PlannerPanel::onInitialize()
{
  const auto node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  status_ = node->create_subscription<msg::PlannerStatus>(
    "/planner/status", rclcpp::QoS(1).transient_local(),
    [this](msg::PlannerStatus::ConstSharedPtr status) {
      std::lock_guard<std::mutex> lock(mutex_);
      last_ = status;
      changed_ = true;
    });
}

void PlannerPanel::refresh()
{
  msg::PlannerStatus::ConstSharedPtr status;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!changed_) {
      return;
    }
    changed_ = false;
    status = last_;
  }
  const int scroll = view_->verticalScrollBar()->value();
  view_->setHtml(QString::fromStdString(page(*status)));
  view_->verticalScrollBar()->setValue(scroll);
}

}

PLUGINLIB_EXPORT_CLASS(planner::PlannerPanel, rviz_common::Panel)
