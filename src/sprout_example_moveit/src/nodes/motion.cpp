#include "nodes/motion.hpp"

#include <cmath>
#include <utility>

#include <tf2/LinearMath/Quaternion.h>

Groups::Groups(rclcpp::Node::SharedPtr node)
: node_(std::move(node)) {}

std::shared_ptr<MoveGroupInterface> Groups::get(const std::string & name)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto & group = groups_[name];
  if (!group) {group = std::make_shared<MoveGroupInterface>(node_, name);}
  return group;
}

std::shared_ptr<MoveGroupInterface> Groups::find(const std::string & name)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = groups_.find(name);
  return it == groups_.end() ? nullptr : it->second;
}

Motion::Motion(
  const std::string & name, const BT::NodeConfig & config, std::shared_ptr<Groups> groups)
: BT::ThreadedAction(name, config), groups_(std::move(groups)) {}

BT::NodeStatus Motion::tick()
{
  const auto name = getInput<std::string>("group");
  if (!name) {return BT::NodeStatus::FAILURE;}
  auto group = groups_->get(name.value());
  if (!setTarget(*group)) {return BT::NodeStatus::FAILURE;}
  return group->move() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

void Motion::halt()
{
  const auto name = getInput<std::string>("group");
  if (name) {
    if (auto group = groups_->find(name.value())) {group->stop();}
  }
  BT::ThreadedAction::halt();
}

BT::PortsList MoveToState::providedPorts()
{
  return {
    BT::InputPort<std::string>("group", "panda_arm", "Planning group"),
    BT::InputPort<std::string>("state", "Named state"),
  };
}

bool MoveToState::setTarget(MoveGroupInterface & group)
{
  const auto state = getInput<std::string>("state");
  return state && group.setNamedTarget(state.value());
}

BT::PortsList MoveToPose::providedPorts()
{
  return {
    BT::InputPort<std::string>("group", "panda_arm", "Planning group"),
    BT::InputPort<double>("x"),
    BT::InputPort<double>("y"),
    BT::InputPort<double>("z"),
  };
}

bool MoveToPose::setTarget(MoveGroupInterface & group)
{
  const auto x = getInput<double>("x");
  const auto y = getInput<double>("y");
  const auto z = getInput<double>("z");
  if (!x || !y || !z) {return false;}
  geometry_msgs::msg::Pose pose;
  pose.position.x = x.value();
  pose.position.y = y.value();
  pose.position.z = z.value();
  tf2::Quaternion down;
  down.setRPY(M_PI, 0.0, -M_PI / 4.0);
  pose.orientation.x = down.x();
  pose.orientation.y = down.y();
  pose.orientation.z = down.z();
  pose.orientation.w = down.w();
  return group.setPoseTarget(pose);
}
