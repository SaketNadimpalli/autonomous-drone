// Press the buttons without a window or a drone, and check what they do.
#include <gtest/gtest.h>

#include <QApplication>

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "drone_panel/drone_panel.hpp"

using std_srvs::srv::Trigger;

class PanelTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_panel");
    flying = node->create_publisher<std_msgs::msg::Bool>(
      "flying", rclcpp::QoS(1).transient_local());
    panel.connect_to(node);
  }

  void start_services()
  {
    for (const std::string name : {"takeoff", "explore", "land", "add_glass", "use_stairs", "add_stairs"}) {
      services.push_back(
        node->create_service<Trigger>(
          name, [this, name](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr answer) {
            called.push_back(name);
            answer->message = "answer to " + name;
          }));
    }
  }

  void spin()
  {
    auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node);
    }
  }

  void press(const char * name)
  {
    panel.findChild<QPushButton *>(name)->click();
    spin();
  }

  bool enabled(const char * name) {return panel.findChild<QPushButton *>(name)->isEnabled();}

  std::string answer() {return panel.findChild<QLabel *>("answer")->text().toStdString();}

  void say_flying(bool value)
  {
    std_msgs::msg::Bool msg;
    msg.data = value;
    flying->publish(msg);
    spin();
  }

  drone_panel::DronePanel panel;
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr flying;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services;
  std::vector<std::string> called;
};

TEST_F(PanelTest, SaysWhenTheDroneIsNotRunning)
{
  press("takeoff");
  EXPECT_EQ(answer(), "The drone is not running yet.");
}

TEST_F(PanelTest, EachButtonCallsItsOwnService)
{
  start_services();
  spin();
  press("takeoff");
  EXPECT_EQ(answer(), "answer to takeoff");
  say_flying(true);
  press("explore");
  EXPECT_EQ(answer(), "answer to explore");
  press("land");
  press("add_glass");
  press("use_stairs");
  press("add_stairs");
  EXPECT_EQ(called, (std::vector<std::string>{"takeoff", "explore", "land", "add_glass",
      "use_stairs", "add_stairs"}));
}

TEST_F(PanelTest, ButtonsFollowTheDrone)
{
  EXPECT_TRUE(enabled("takeoff"));
  EXPECT_FALSE(enabled("explore"));
  say_flying(true);
  EXPECT_FALSE(enabled("takeoff"));
  EXPECT_TRUE(enabled("explore"));
  EXPECT_TRUE(enabled("land"));
  say_flying(false);
  EXPECT_TRUE(enabled("takeoff"));
  EXPECT_FALSE(enabled("explore"));
}

int main(int argc, char ** argv)
{
  qputenv("QT_QPA_PLATFORM", "offscreen");
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
