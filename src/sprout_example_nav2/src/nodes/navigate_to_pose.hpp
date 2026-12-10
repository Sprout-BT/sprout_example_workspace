// NavigateToPose: sends a goal to Nav2 and waits for the robot to get there.

#pragma once

#include <behaviortree_ros2/bt_action_node.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

class NavigateToPose : public BT::RosActionNode<nav2_msgs::action::NavigateToPose>
{
public:
  using RosActionNode::RosActionNode;

  static BT::PortsList providedPorts();
  bool setGoal(Goal & goal) override;
  BT::NodeStatus onResultReceived(const WrappedResult & result) override;
  void halt() override;
};
