#include "drone_panel/drone_panel.hpp"

#include <QHBoxLayout>
#include <QVBoxLayout>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"

namespace drone_panel
{

DronePanel::DronePanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto fly = new QHBoxLayout;
  auto mark = new QHBoxLayout;
  takeoff_ = add_button("Take off", "takeoff");
  explore_ = add_button("Explore", "explore");
  use_stairs_ = add_button("Use stairs", "use_stairs");
  land_ = add_button("Land", "land");
  for (auto button : {takeoff_, explore_, use_stairs_, land_}) {
    fly->addWidget(button);
  }
  mark->addWidget(add_button("Add glass", "add_glass"));
  mark->addWidget(add_button("Add stairs", "add_stairs"));
  answer_ = new QLabel("Waiting for the drone.");
  answer_->setObjectName("answer");
  answer_->setWordWrap(true);

  auto column = new QVBoxLayout(this);
  column->addLayout(fly);
  column->addLayout(mark);
  column->addWidget(answer_);
  set_flying(false);
}

QPushButton * DronePanel::add_button(const QString & text, const std::string & service)
{
  auto button = new QPushButton(text);
  button->setObjectName(QString::fromStdString(service));
  button->setMinimumHeight(36);
  connect(button, &QPushButton::clicked, this, [this, service]() {call(service);});
  return button;
}

void DronePanel::onInitialize()
{
  connect_to(getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node());
}

void DronePanel::connect_to(rclcpp::Node::SharedPtr node)
{
  node_ = node;
  for (const std::string service :
    {"takeoff", "explore", "use_stairs", "land", "add_glass", "add_stairs"})
  {
    clients_[service] = node_->create_client<Trigger>(service);
  }
  // Transient local: RViz may start after the drone last said if it is flying.
  flying_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    "flying", rclcpp::QoS(1).transient_local(),
    [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
      set_flying(msg->data);
      answer_->setText(msg->data ? "Flying." : "Not flying.");
    });
}

void DronePanel::set_flying(bool flying)
{
  // Land always works, because "flying" only starts once the takeoff is finished.
  takeoff_->setEnabled(!flying);
  explore_->setEnabled(flying);
  use_stairs_->setEnabled(flying);
}

void DronePanel::call(const std::string & service)
{
  auto client = clients_.count(service) ? clients_[service] : nullptr;
  if (!client || !client->service_is_ready()) {
    answer_->setText("The drone is not running yet.");
    return;
  }
  answer_->setText("...");
  // RViz runs this answer in the same thread as the window, so it may change the text.
  client->async_send_request(
    std::make_shared<Trigger::Request>(),
    [this](rclcpp::Client<Trigger>::SharedFuture answer) {
      answer_->setText(QString::fromStdString(answer.get()->message));
    });
}

}  // namespace drone_panel

PLUGINLIB_EXPORT_CLASS(drone_panel::DronePanel, rviz_common::Panel)
