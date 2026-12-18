// Relay the installed Nav2 Goal tool's Qt signal without a second action sender.
#include <cmath>
#include <QLabel>
#include <QVBoxLayout>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_rviz_plugins/goal_common.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <std_msgs/msg/string.hpp>

namespace edges {
class GoalPanel : public rviz_common::Panel
{
  using Goal = geometry_msgs::msg::PoseStamped;
  using Status = std_msgs::msg::String;
  rclcpp::Publisher<Goal>::SharedPtr publisher_;
  rclcpp::Subscription<Status>::SharedPtr status_;
public:
  void onInitialize() override
  {
    auto node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
    publisher_ = node->create_publisher<Goal>("/edges/rviz_goal", 1);
    auto label = new QLabel("Waiting for map and laser...", this);
    label->setWordWrap(true);
    (new QVBoxLayout(this))->addWidget(label);
    status_ = node->create_subscription<Status>(
      "/edges/instructions", rclcpp::QoS(1).transient_local(),
      [label](Status::ConstSharedPtr msg) {
        QMetaObject::invokeMethod(label, "setText", Qt::QueuedConnection,
          Q_ARG(QString, QString::fromStdString(msg->data)));
      });
    connect(&nav2_rviz_plugins::GoalUpdater, &nav2_rviz_plugins::GoalPoseUpdater::updateGoal,
      this, [this, node](double x, double y, double yaw, QString frame) {
        Goal goal;
        goal.header.frame_id = frame.toStdString();
        goal.header.stamp = node->now();
        goal.pose.position.x = x;
        goal.pose.position.y = y;
        goal.pose.orientation.z = std::sin(yaw / 2);
        goal.pose.orientation.w = std::cos(yaw / 2);
        publisher_->publish(goal);
      });
  }
};
}
PLUGINLIB_EXPORT_CLASS(edges::GoalPanel, rviz_common::Panel)
