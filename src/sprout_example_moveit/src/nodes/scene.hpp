// Nodes that change MoveIt's planning scene.

#pragma once

#include <memory>
#include <mutex>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>

using moveit::planning_interface::PlanningSceneInterface;

/// The planning scene, made on first use.
class Scene
{
public:
  std::shared_ptr<PlanningSceneInterface> get();

private:
  std::mutex mutex_;
  std::shared_ptr<PlanningSceneInterface> scene_;
};

/// Base of the scene nodes: an action that finishes in one tick.
class SceneNode : public BT::SyncActionNode
{
public:
  SceneNode(const std::string & name, const BT::NodeConfig & config, std::shared_ptr<Scene> scene);

protected:
  std::shared_ptr<Scene> scene_;
};

/// Puts a box into the scene (x, y, z is its centre).
class AddBox : public SceneNode
{
public:
  using SceneNode::SceneNode;
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

/// Takes an object out of the scene, also when it is in the hand.
class RemoveObject : public SceneNode
{
public:
  using SceneNode::SceneNode;
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

/// Attaches an object to the hand: it moves with the hand from then on.
class AttachObject : public SceneNode
{
public:
  using SceneNode::SceneNode;
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

/// Lets go of an object: it stays in the scene where it is.
class DetachObject : public SceneNode
{
public:
  using SceneNode::SceneNode;
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};
