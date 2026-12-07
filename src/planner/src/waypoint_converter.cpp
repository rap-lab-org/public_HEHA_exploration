#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

using geometry_msgs::msg::PointStamped;
using nav_msgs::msg::Odometry;
using nav_msgs::msg::Path;
using Vec = Eigen::Vector3d;

class WaypointConverter : public rclcpp::Node
{
public:
  WaypointConverter()
  : Node("waypoint_converter"),
    reached_(declare_parameter("reached", 0.5)),
    lookahead_(declare_parameter("lookahead", 1.5)),
    renew_(declare_parameter("renew", 1.0)),
    moved_(declare_parameter("moved", 0.5))
  {
    const auto names = declare_parameter("robots", std::vector<std::string>{});
    robots_.resize(names.size());
    for (size_t i = 0; i < names.size(); ++i) {
      Robot & r = robots_[i];
      r.route_sub = create_subscription<Path>(
        "/" + names[i] + "/route", 1, [&r](Path::ConstSharedPtr msg) {on_route(r, *msg);});
      r.odometry_sub = create_subscription<Odometry>(
        "/" + names[i] + "/state_estimation", 5, [&r](Odometry::ConstSharedPtr msg) {
          const auto & p = msg->pose.pose.position;
          r.position = Vec(p.x, p.y, p.z);
          r.located = true;
        });
      r.waypoint_pub = create_publisher<PointStamped>("/" + names[i] + "/way_point", 5);
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] {send();});
  }

private:
  struct Robot
  {
    std::vector<Vec> route;
    std::vector<char> hold;
    std::deque<Vec> passed;
    size_t next = 0;
    Vec position = Vec::Zero();
    bool located = false;
    bool stop = false;
    bool has_waypoint = false;
    Vec waypoint = Vec::Zero();
    rclcpp::Subscription<Path>::SharedPtr route_sub;
    rclcpp::Subscription<Odometry>::SharedPtr odometry_sub;
    rclcpp::Publisher<PointStamped>::SharedPtr waypoint_pub;
  };

  static bool turns_back(const Robot & r, size_t i)
  {
    return i > 0 && i + 1 < r.route.size() &&
           (r.route[i + 1] - r.route[i]).dot(r.route[i] - r.route[i - 1]) < 0.0;
  }

  static void locate(Robot & r, size_t from)
  {
    constexpr double kAhead = 3.0;
    double closest = INFINITY, length = 0.0;
    for (size_t i = std::max<size_t>(from, 1) - 1; i + 1 < r.route.size() && length < kAhead; ++i) {
      const Vec d = r.route[i + 1] - r.route[i];
      const double t = std::clamp(
        (r.position - r.route[i]).dot(d) / std::max(d.squaredNorm(), 1e-6), 0.0, 1.0);
      const double distance = (r.route[i] + t * d - r.position).norm();
      if (distance < closest) {
        closest = distance;
        r.next = i + 1;
      }
      length += d.norm();
      if (r.hold[i + 1] || turns_back(r, i + 1)) {
        break;
      }
    }
  }

  static void on_route(Robot & r, const Path & msg)
  {
    r.stop = msg.poses.empty() && (r.stop || !r.route.empty());
    r.route.clear();
    r.hold.clear();
    for (const auto & pose : msg.poses) {
      const auto & p = pose.pose.position;
      const auto & q = pose.pose.orientation;
      const Vec point(p.x, p.y, p.z);
      const bool done = std::any_of(r.passed.begin(), r.passed.end(), [&](const Vec & v) {
          return (v - point).norm() < 0.3;
        });
      r.route.push_back(point);
      r.hold.push_back(q.w == 0.0 && q.z == 1.0 && !done);
    }
    if (r.route.empty()) {
      r.has_waypoint = false;
      return;
    }
    r.next = 0;
    locate(r, 0);
  }

  Vec ahead(Robot & r) const
  {
    if (r.route.size() == 1) {
      return r.route[0];
    }
    const Vec a = r.route[r.next - 1], d = r.route[r.next] - a;
    const double t = std::clamp(
      (r.position - a).dot(d) / std::max(d.squaredNorm(), 1e-6), 0.0, 1.0);
    Vec point = a + t * d;
    double left = lookahead_;
    for (size_t j = r.next; j < r.route.size(); ++j) {
      const double step = (r.route[j] - point).norm();
      if (step >= left) {
        return point + (r.route[j] - point) * (left / step);
      }
      left -= step;
      point = r.route[j];
      if (r.hold[j] || turns_back(r, j)) {
        break;
      }
    }
    return point;
  }

  void publish(Robot & r, const Vec & p)
  {
    PointStamped msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();
    msg.point.x = p.x();
    msg.point.y = p.y();
    msg.point.z = p.z();
    r.waypoint_pub->publish(msg);
  }

  void send()
  {
    for (Robot & r : robots_) {
      if (!r.located) {
        continue;
      }
      if (r.stop) {
        r.stop = false;
        publish(r, r.position);
      }
      if (r.route.empty()) {
        continue;
      }
      for (size_t i = 0; i < r.route.size(); ++i) {
        if (r.hold[i] && (r.route[i] - r.position).norm() < reached_) {
          r.hold[i] = false;
          r.passed.push_back(r.route[i]);
          if (r.passed.size() > 5) {
            r.passed.pop_front();
          }
        }
      }
      locate(r, r.next);
      const Vec target = ahead(r);
      if (!r.has_waypoint || (r.waypoint - r.position).norm() < renew_ ||
        (target - r.waypoint).norm() > moved_)
      {
        r.waypoint = target;
        r.has_waypoint = true;
      }
      publish(r, r.waypoint);
    }
  }

  const double reached_;
  const double lookahead_;
  const double renew_;
  const double moved_;
  std::vector<Robot> robots_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WaypointConverter>());
  rclcpp::shutdown();
  return 0;
}
