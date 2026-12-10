// Nodes that move the Panda through MoveGroupInterface.

#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>

using moveit::planning_interface::MoveGroupInterface;

/// One MoveGroupInterface per planning group, made on first use.
class Groups
{
public:
  explicit Groups(rclcpp::Node::SharedPtr node);

  std::shared_ptr<MoveGroupInterface> get(const std::string & name);
  std::shared_ptr<MoveGroupInterface> find(const std::string & name);

private:
  rclcpp::Node::SharedPtr node_;
  std::mutex mutex_;
  std::map<std::string, std::shared_ptr<MoveGroupInterface>> groups_;
};

/// Plans and executes one motion. Halting it stops the motion.
class Motion : public BT::ThreadedAction
{
public:
  Motion(const std::string & name, const BT::NodeConfig & config, std::shared_ptr<Groups> groups);

  BT::NodeStatus tick() override;
  void halt() override;

protected:
  virtual bool setTarget(MoveGroupInterface & group) = 0;

private:
  std::shared_ptr<Groups> groups_;
};

/// Moves a group to a named state of the robot ("ready", "open", ...).
class MoveToState : public Motion
{
public:
  using Motion::Motion;
  static BT::PortsList providedPorts();

protected:
  bool setTarget(MoveGroupInterface & group) override;
};

/// Moves the hand to (x, y, z) in metres, pointing down.
class MoveToPose : public Motion
{
public:
  using Motion::Motion;
  static BT::PortsList providedPorts();

protected:
  bool setTarget(MoveGroupInterface & group) override;
};
