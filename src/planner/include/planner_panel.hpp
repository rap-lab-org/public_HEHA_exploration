#pragma once

#include <QTextBrowser>
#include <QTimer>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>

#include "planner/msg/planner_status.hpp"

namespace planner
{

class PlannerPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit PlannerPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void refresh();

private:
  QTextBrowser * view_;
  QTimer * timer_;
  rclcpp::Subscription<msg::PlannerStatus>::SharedPtr status_;
  std::mutex mutex_;
  msg::PlannerStatus::ConstSharedPtr last_;
  bool changed_ = false;
};

}
