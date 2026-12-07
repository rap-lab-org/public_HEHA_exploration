// Kinematic simulation of a ground robot in the hall, and of its lidar: the same for every robot,
// with parameters of its own.
//
//   in:  cmd_vel (geometry_msgs/TwistStamped, in the vehicle frame: forward, left, yaw rate)
//   out: state_estimation (nav_msgs/Odometry, map -> sensor, the true pose of the lidar),
//        registered_scan (PointCloud2, map frame, stamped with the pose it was taken at),
//        /tf (map -> sensor)
// The names are relative, so that the simulation runs in the namespace of the robot.
//
// The hall is the boxes of its Gazebo model, the parameter `boxes`. The body follows the commands
// within the speed limits and keeps the lidar body_height above the ground under it: the tops of
// the boxes under its footprint, within max_step of the ground it stands on, so a robot with a
// small max_step stays on the floor. It does not collide with anything, as the robot has to keep
// away from obstacles by itself (collision_log tells when it does not). The lidar casts its rays at the boxes from the true pose, apart from the motion, which does not wait for
// them.

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <mutex>
#include <optional>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <stdexcept>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <vector>

using geometry_msgs::msg::TwistStamped;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::PointCloud2;
using Vec = Eigen::Vector3f;

namespace
{

// An axis-aligned box of the hall
struct Box
{
  Vec low, high;

  bool covers(float x, float y) const
  {
    return x >= low.x() && x <= high.x() && y >= low.y() && y <= high.y();
  }

  // Distance along the ray from `from` in direction `d` (unit) to where it goes into the box, or
  // a negative number if it misses the box or starts in it
  float enter(const Vec & from, const Vec & d) const
  {
    float t_in = -INFINITY, t_out = INFINITY;
    for (int i = 0; i < 3; ++i) {
      if (std::abs(d[i]) < 1e-9f) {
        if (from[i] < low[i] || from[i] > high[i]) {
          return -1.0f;
        }
        continue;
      }
      float t0 = (low[i] - from[i]) / d[i], t1 = (high[i] - from[i]) / d[i];
      if (t0 > t1) {
        std::swap(t0, t1);
      }
      t_in = std::max(t_in, t0);
      t_out = std::min(t_out, t1);
    }
    return t_in <= t_out && t_in > 0.0f ? t_in : -1.0f;
  }
};

// Boxes from centres and sizes: x y z, then length width height, for each
inline std::vector<Box> read_boxes(const std::vector<double> & values)
{
  if (values.empty() || values.size() % 6 != 0) {
    throw std::runtime_error("boxes needs centre and size of each box, 6 numbers each");
  }
  std::vector<Box> boxes;
  for (size_t i = 0; i < values.size(); i += 6) {
    const Vec centre(values[i], values[i + 1], values[i + 2]);
    const Vec half = Vec(values[i + 3], values[i + 4], values[i + 5]) / 2;
    boxes.push_back({centre - half, centre + half});
  }
  return boxes;
}

// A spinning lidar that takes a whole turn at once, at one pose. Its parameters are those of the
// node: boxes, lines, samples (per turn), vertical_fov (degrees, centred on the horizon),
// min_range and max_range. The rays are cast in parallel.
class Lidar
{
public:
  explicit Lidar(rclcpp::Node & node)
  : boxes_(read_boxes(node.declare_parameter("boxes", std::vector<double>{}))),
    min_range_(node.declare_parameter("min_range", 0.1)),
    max_range_(node.declare_parameter("max_range", 30.0))
  {
    const int samples = int(node.declare_parameter("samples", 350));
    const int lines = int(node.declare_parameter("lines", 64));
    const double fov = node.declare_parameter("vertical_fov", 90.0) * M_PI / 180.0;
    for (int j = 0; j < lines; ++j) {
      const double pitch = -fov / 2 + fov * j / std::max(lines - 1, 1);
      for (int k = 0; k < samples; ++k) {
        const double yaw = 2 * M_PI * k / samples;
        rays_.emplace_back(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw),
          std::sin(pitch));
      }
    }
  }

  const std::vector<Box> & boxes() const {return boxes_;}
  size_t rays() const {return rays_.size();}

  // The points that the rays hit, in the map frame, from a lidar at `origin` turned by `rotation`
  sensor_msgs::msg::PointCloud2 scan(const Vec & origin, const Eigen::Matrix3f & rotation) const
  {
    std::vector<float> range(rays_.size());
#pragma omp parallel for schedule(dynamic, 256)
    for (size_t i = 0; i < rays_.size(); ++i) {
      const Vec d = rotation * rays_[i];
      // The closest box that the ray goes into, within the range
      float closest = max_range_;
      for (const Box & box : boxes_) {
        const float t = box.enter(origin, d);
        if (t >= min_range_ && t < closest) {
          closest = t;
        }
      }
      range[i] = closest < max_range_ ? closest : -1.0f;
    }
    std::vector<float> points;
    points.reserve(rays_.size() * 4);
    for (size_t i = 0; i < rays_.size(); ++i) {
      if (range[i] >= 0.0f) {
        const Vec p = origin + range[i] * (rotation * rays_[i]);
        points.insert(points.end(), {p.x(), p.y(), p.z(), 0.0f});
      }
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "map";
    cloud.height = 1;
    cloud.width = uint32_t(points.size() / 4);
    const char * names[] = {"x", "y", "z", "intensity"};
    for (uint32_t i = 0; i < 4; ++i) {
      sensor_msgs::msg::PointField field;
      field.name = names[i];
      field.offset = 4 * i;
      field.datatype = sensor_msgs::msg::PointField::FLOAT32;
      field.count = 1;
      cloud.fields.push_back(field);
    }
    cloud.is_bigendian = false;
    cloud.point_step = 16;
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.is_dense = true;
    cloud.data.resize(points.size() * sizeof(float));
    std::memcpy(cloud.data.data(), points.data(), cloud.data.size());
    return cloud;
  }

private:
  std::vector<Box> boxes_;
  float min_range_, max_range_;
  std::vector<Vec> rays_;  // in the frame of the lidar
};

}  // namespace

class RobotSim : public rclcpp::Node
{
public:
  RobotSim()
  : Node("robot_sim"),
    max_vx_(declare_parameter("max_vx", 1.0)),
    max_vy_(declare_parameter("max_vy", 0.35)),
    max_vyaw_(declare_parameter("max_vyaw", 1.5)),
    cmd_timeout_(declare_parameter("cmd_timeout", 0.3)),
    body_height_(declare_parameter("body_height", 0.4)),
    max_step_(declare_parameter("max_step", 0.2)),
    length_(declare_parameter("length", 0.6)),
    width_(declare_parameter("width", 0.3)),
    x_(declare_parameter("x", 0.0)),
    y_(declare_parameter("y", 0.0)),
    yaw_(declare_parameter("yaw", 0.0)),
    lidar_(*this)
  {
    // The ground under the start, about at z
    ground_ = float(declare_parameter("z", 0.0));
    ground_ = support(ground_).value_or(ground_);

    cmd_sub_ = create_subscription<TwistStamped>(
      "cmd_vel", 5, [this](TwistStamped::ConstSharedPtr msg) {
        cmd_ = msg->twist;
        cmd_time_ = now();
      });
    odometry_pub_ = create_publisher<Odometry>("state_estimation", 5);
    scan_pub_ = create_publisher<PointCloud2>("registered_scan", 2);
    tf_pub_ = create_publisher<tf2_msgs::msg::TFMessage>("/tf", 100);
    last_ = now();
    cmd_time_ = last_ - rclcpp::Duration::from_seconds(1e3);
    move_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this] {move();});
    // In a group of its own, so that the motion goes on while the rays are cast
    scanning_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    scan_timer_ = create_wall_timer(
      std::chrono::microseconds(int(1e6 / declare_parameter("scan_rate", 6.3))),
      [this] {scan();}, scanning_);
    RCLCPP_INFO(
      get_logger(), "%zu boxes in the hall, %zu rays, start on the ground at %.2f m",
      lidar_.boxes().size(), lidar_.rays(), ground_);
  }

private:
  // The top of a box is no ground where another box stands on it or around it, as the floor under
  // the steps of the stairs
  bool buried(const Box & box, float x, float y) const
  {
    const float h = box.high.z();
    for (const Box & other : lidar_.boxes()) {
      if (&other != &box && other.covers(x, y) && other.low.z() <= h + 1e-4f &&
        other.high.z() > h + 1e-4f)
      {
        return true;
      }
    }
    return false;
  }

  // The ground under the body when it stands at `ground`: the mean of the highest tops of boxes
  // under it that are at most a step higher or lower
  std::optional<float> support(float ground) const
  {
    constexpr float spacing = 0.1f;  // of the points of the footprint
    const float c = std::cos(yaw_), s = std::sin(yaw_);
    double sum = 0.0;
    int n = 0;
    for (float a = -length_ / 2; a <= length_ / 2 + 1e-4f; a += spacing) {
      for (float b = -width_ / 2; b <= width_ / 2 + 1e-4f; b += spacing) {
        const float x = x_ + c * a - s * b, y = y_ + s * a + c * b;
        float top = -INFINITY;
        for (const Box & box : lidar_.boxes()) {
          const float h = box.high.z();
          if (box.covers(x, y) && h <= ground + max_step_ && h >= ground - max_step_ &&
            !buried(box, x, y))
          {
            top = std::max(top, h);
          }
        }
        if (std::isfinite(top)) {
          sum += top;
          ++n;
        }
      }
    }
    if (n == 0) {
      return std::nullopt;
    }
    return float(sum / n);
  }

  void move()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const rclcpp::Time t = now();
    const double dt = std::clamp((t - last_).seconds(), 0.0, 0.1);
    last_ = t;
    double vx = 0.0, vy = 0.0, vyaw = 0.0;
    if ((t - cmd_time_).seconds() < cmd_timeout_) {
      vx = std::clamp(cmd_.linear.x, -max_vx_, max_vx_);
      vy = std::clamp(cmd_.linear.y, -max_vy_, max_vy_);
      vyaw = std::clamp(cmd_.angular.z, -max_vyaw_, max_vyaw_);
    }
    yaw_ += vyaw * dt;
    x_ += (std::cos(yaw_) * vx - std::sin(yaw_) * vy) * dt;
    y_ += (std::sin(yaw_) * vx + std::cos(yaw_) * vy) * dt;
    // The body takes a step up or down over a fifth of a second
    if (const auto ground = support(ground_)) {
      ground_ += float((*ground - ground_) * std::min(1.0, dt / 0.2));
    }

    Odometry odometry;
    odometry.header.stamp = t;
    odometry.header.frame_id = "map";
    odometry.child_frame_id = "sensor";
    odometry.pose.pose.position.x = x_;
    odometry.pose.pose.position.y = y_;
    odometry.pose.pose.position.z = ground_ + body_height_;
    odometry.pose.pose.orientation.z = std::sin(yaw_ / 2);
    odometry.pose.pose.orientation.w = std::cos(yaw_ / 2);
    odometry.twist.twist.linear.x = vx;
    odometry.twist.twist.linear.y = vy;
    odometry.twist.twist.angular.z = vyaw;
    odometry_pub_->publish(odometry);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odometry.header;
    transform.child_frame_id = odometry.child_frame_id;
    transform.transform.translation.x = x_;
    transform.transform.translation.y = y_;
    transform.transform.translation.z = odometry.pose.pose.position.z;
    transform.transform.rotation = odometry.pose.pose.orientation;
    tf2_msgs::msg::TFMessage tf;
    tf.transforms.push_back(transform);
    tf_pub_->publish(tf);
  }

  void scan()
  {
    // The pose at the time of the scan
    Vec origin;
    float c, s;
    rclcpp::Time stamp;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      origin = Vec(float(x_), float(y_), ground_ + float(body_height_));
      c = std::cos(yaw_);
      s = std::sin(yaw_);
      stamp = last_;
    }
    auto cloud = lidar_.scan(
      origin, Eigen::AngleAxisf(std::atan2(s, c), Vec::UnitZ()).toRotationMatrix());
    cloud.header.stamp = stamp;
    scan_pub_->publish(cloud);
  }

  const double max_vx_, max_vy_, max_vyaw_, cmd_timeout_;
  const double body_height_, max_step_;  // m
  const float length_, width_;           // of the footprint that stands on the ground
  std::mutex mutex_;  // of the pose
  double x_, y_, yaw_;
  float ground_ = 0.0f;
  Lidar lidar_;
  geometry_msgs::msg::Twist cmd_;
  rclcpp::Time cmd_time_, last_;
  rclcpp::Subscription<TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Publisher<Odometry>::SharedPtr odometry_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr scan_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
  rclcpp::CallbackGroup::SharedPtr scanning_;
  rclcpp::TimerBase::SharedPtr move_timer_, scan_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  const auto node = std::make_shared<RobotSim>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
