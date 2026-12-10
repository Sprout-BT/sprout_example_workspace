#include "nodes/navigate_to_pose.hpp"

#include <chrono>
#include <cmath>
#include <thread>

#include <rclcpp_action/exceptions.hpp>

BT::PortsList NavigateToPose::providedPorts()
{
  return providedBasicPorts({
      BT::InputPort<double>("x", "Goal x in metres"),
      BT::InputPort<double>("y", "Goal y in metres"),
      BT::InputPort<double>("yaw", 0.0, "Goal heading in radians"),
    });
}

bool NavigateToPose::setGoal(Goal & goal)
{
  const auto x = getInput<double>("x");
  const auto y = getInput<double>("y");
  if (!x || !y) {return false;}
  const double yaw = getInput<double>("yaw").value_or(0.0);
  goal.pose.header.frame_id = "map";
  goal.pose.pose.position.x = x.value();
  goal.pose.pose.position.y = y.value();
  goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
  goal.pose.pose.orientation.w = std::cos(yaw / 2.0);
  return true;
}

BT::NodeStatus NavigateToPose::onResultReceived(const WrappedResult & result)
{
  return result.code == rclcpp_action::ResultCode::SUCCEEDED ?
         BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// RosActionNode can throw "Goal handle is not known to this client" when it
// is halted twice, or before its goal was accepted. Stopping a behavior in
// Sprout halts the tree, so this catches both.
void NavigateToPose::halt()
{
  if (status() != BT::NodeStatus::RUNNING) {return;}
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (true) {
    try {
      RosActionNode::halt();
      break;
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      if (!rclcpp::ok() || std::chrono::steady_clock::now() >= give_up ||
        RosActionNode::tick() != BT::NodeStatus::RUNNING)
      {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  resetStatus();
}
