#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <utility>
#include <vector>

#include "mapping.hpp"
#include "planner/msg/voxel_grid.hpp"

using nav_msgs::msg::Odometry;
using planner::msg::VoxelGrid;
using sensor_msgs::msg::PointCloud2;

namespace
{

constexpr float kFootprint = 0.1f;

struct Robot
{
  std::string name;
  float sensor_height = 0.5f;
  std::deque<std::pair<rclcpp::Time, Vec>> poses;
  Vec stood = Vec::Constant(NAN);
  bool started = false;
  rclcpp::Subscription<Odometry>::SharedPtr odometry;
  rclcpp::Subscription<PointCloud2>::SharedPtr scan;
};

VoxelGrid to_message(const Grid & grid)
{
  VoxelGrid msg;
  msg.origin.x = grid.origin.x();
  msg.origin.y = grid.origin.y();
  msg.origin.z = grid.origin.z();
  msg.resolution = grid.resolution;
  msg.size_x = grid.size.x();
  msg.size_y = grid.size.y();
  msg.size_z = grid.size.z();
  msg.voxels.resize(grid.voxels.size());
  for (size_t i = 0; i < grid.voxels.size(); ++i) {
    msg.voxels[i] = static_cast<uint8_t>(grid.voxels[i]);
    if (grid.voxels[i] == Voxel::Occupied) {
      msg.heights.push_back(grid.height[i]);
      msg.upward.push_back(grid.upward[i]);
    }
  }
  return msg;
}

PointCloud2 voxel_cloud(const Grid & grid)
{
  std::vector<std::pair<Vec, std::array<float, 3>>> points;
  const float top = grid.origin.z() + grid.size.z() * grid.resolution;
  for (int x = 0; x < grid.size.x(); ++x) {
    for (int y = 0; y < grid.size.y(); ++y) {
      for (int z = 0; z < grid.size.z(); ++z) {
        if (grid.voxels[grid.index({x, y, z})] == Voxel::Occupied) {
          const Vec c = grid.centre({x, y, z});
          const float h = std::clamp((c.z() - grid.origin.z()) / (top - grid.origin.z()), 0.0f, 1.0f);
          points.push_back({c, {h, 0.4f + 0.4f * (1.0f - std::abs(2.0f * h - 1.0f)), 1.0f - h}});
        }
      }
    }
  }
  PointCloud2 cloud;
  cloud.header.frame_id = "map";
  cloud.height = 1;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<uint8_t> b(cloud, "b");
  for (const auto & [p, c] : points) {
    x[0] = p.x();
    x[1] = p.y();
    x[2] = p.z();
    b[0] = 255 * c[2];
    b[1] = 255 * c[1];
    b[2] = 255 * c[0];
    ++x;
    ++b;
  }
  return cloud;
}

}

class Mapping : public rclcpp::Node
{
public:
  Mapping()
  : Node("mapping_node")
  {
    const auto low = declare_parameter("bounds.min", std::vector<double>{-10.0, -10.0, -0.5});
    const auto high = declare_parameter("bounds.max", std::vector<double>{10.0, 10.0, 2.5});
    map_ = std::make_unique<SharedMap>(
      declare_parameter("resolution", 0.1), Vec(low[0], low[1], low[2]),
      Vec(high[0], high[1], high[2]), declare_parameter("max_range", 10.0));
    const auto names = declare_parameter("robots", std::vector<std::string>{});
    robots_.resize(names.size());
    for (size_t i = 0; i < names.size(); ++i) {
      Robot & r = robots_[i];
      r.name = names[i];
      r.sensor_height = declare_parameter(r.name + ".sensor_height", double(r.sensor_height));
      r.odometry = create_subscription<Odometry>(
        "/" + r.name + "/state_estimation", 50,
        [this, i](Odometry::ConstSharedPtr msg) {on_odometry(robots_[i], *msg);});
      r.scan = create_subscription<PointCloud2>(
        "/" + r.name + "/registered_scan", 10,
        [this, i](PointCloud2::ConstSharedPtr msg) {on_scan(robots_[i], *msg);});
    }
    const auto latched = rclcpp::QoS(1).transient_local();
    map_pub_ = create_publisher<VoxelGrid>("/planner/map", latched);
    voxels_pub_ = create_publisher<PointCloud2>("/planner/voxels", latched);
    timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] {publish();});
  }

private:
  void on_odometry(Robot & r, const Odometry & msg)
  {
    const auto & p = msg.pose.pose.position;
    const Vec lidar(p.x, p.y, p.z);
    r.poses.emplace_back(msg.header.stamp, lidar);
    while (r.poses.size() > 400) {
      r.poses.pop_front();
    }
    if (!((lidar - r.stood).norm() < 0.5f * map_->resolution())) {
      map_->stand(lidar - Vec(0, 0, r.sensor_height), kFootprint);
      r.stood = lidar;
    }
  }

  void on_scan(Robot & r, const PointCloud2 & msg)
  {
    if (r.poses.empty()) {
      return;
    }
    std::vector<Vec> points;
    points.reserve(msg.width * msg.height);
    for (sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"); x != x.end(); ++x) {
      if (std::isfinite(x[0]) && std::isfinite(x[1]) && std::isfinite(x[2])) {
        points.emplace_back(x[0], x[1], x[2]);
      }
    }
    const rclcpp::Time stamp(msg.header.stamp);
    const Vec origin = std::min_element(
      r.poses.begin(), r.poses.end(), [&](const auto & a, const auto & b) {
        return std::abs((a.first - stamp).seconds()) < std::abs((b.first - stamp).seconds());
      })->second;
    map_->insert(points, origin);
    r.started = true;
  }

  void publish()
  {
    if (std::none_of(robots_.begin(), robots_.end(), [](const Robot & r) {return r.started;})) {
      return;
    }
    const Grid grid = map_->grid();
    VoxelGrid msg = to_message(grid);
    msg.header.frame_id = "map";
    msg.header.stamp = now();
    map_pub_->publish(msg);
    if (voxels_pub_->get_subscription_count()) {
      PointCloud2 cloud = voxel_cloud(grid);
      cloud.header.stamp = msg.header.stamp;
      voxels_pub_->publish(cloud);
    }
  }

  std::unique_ptr<SharedMap> map_;
  std::vector<Robot> robots_;
  rclcpp::Publisher<VoxelGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr voxels_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Mapping>());
  rclcpp::shutdown();
  return 0;
}
