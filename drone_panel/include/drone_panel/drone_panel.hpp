// The buttons in RViz: take off, explore, land and add glass.
//
// Each button calls the service with the same name as the command would, and the line under the
// buttons shows the answer. RViz panels have to be written in C++, so this is the only package
// here that is not in Python.
//
// Out:  takeoff, explore, land and add_glass (std_srvs/Trigger)
// In:   flying (std_msgs/Bool), so that Explore can only be pressed in flight, and Take off
//       only on the ground
#pragma once

#include <map>
#include <memory>
#include <string>

#include <QLabel>
#include <QPushButton>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace drone_panel
{

class DronePanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit DronePanel(QWidget * parent = nullptr);

  // RViz calls this once the panel is ready. It connects to RViz's own ROS node.
  void onInitialize() override;
  void connect_to(rclcpp::Node::SharedPtr node);

private:
  using Trigger = std_srvs::srv::Trigger;

  QPushButton * add_button(const QString & text, const std::string & service);
  void call(const std::string & service);
  void set_flying(bool flying);

  rclcpp::Node::SharedPtr node_;
  std::map<std::string, rclcpp::Client<Trigger>::SharedPtr> clients_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr flying_sub_;
  QPushButton * takeoff_;
  QPushButton * explore_;
  QPushButton * land_;
  QPushButton * glass_;
  QLabel * answer_;
};

}  // namespace drone_panel
