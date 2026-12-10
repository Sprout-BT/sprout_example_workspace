#include "nodes/scene.hpp"

#include <utility>

using moveit_msgs::msg::AttachedCollisionObject;
using moveit_msgs::msg::CollisionObject;

namespace
{
BT::NodeStatus result(bool ok)
{
  return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}
}  // namespace

std::shared_ptr<PlanningSceneInterface> Scene::get()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!scene_) {scene_ = std::make_shared<PlanningSceneInterface>();}
  return scene_;
}

SceneNode::SceneNode(
  const std::string & name, const BT::NodeConfig & config, std::shared_ptr<Scene> scene)
: BT::SyncActionNode(name, config), scene_(std::move(scene)) {}

BT::PortsList AddBox::providedPorts()
{
  return {
    BT::InputPort<std::string>("id"),
    BT::InputPort<double>("x"), BT::InputPort<double>("y"), BT::InputPort<double>("z"),
    BT::InputPort<double>("size_x"), BT::InputPort<double>("size_y"),
    BT::InputPort<double>("size_z"),
  };
}

BT::NodeStatus AddBox::tick()
{
  const auto id = getInput<std::string>("id");
  const auto x = getInput<double>("x");
  const auto y = getInput<double>("y");
  const auto z = getInput<double>("z");
  const auto sx = getInput<double>("size_x");
  const auto sy = getInput<double>("size_y");
  const auto sz = getInput<double>("size_z");
  if (!id || !x || !y || !z || !sx || !sy || !sz) {return BT::NodeStatus::FAILURE;}
  CollisionObject box;
  box.id = id.value();
  box.header.frame_id = "panda_link0";
  box.primitives.resize(1);
  box.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
  box.primitives[0].dimensions = {sx.value(), sy.value(), sz.value()};
  box.pose.position.x = x.value();
  box.pose.position.y = y.value();
  box.pose.position.z = z.value();
  box.pose.orientation.w = 1.0;
  box.operation = CollisionObject::ADD;
  return result(scene_->get()->applyCollisionObject(box));
}

BT::PortsList RemoveObject::providedPorts()
{
  return {BT::InputPort<std::string>("id")};
}

BT::NodeStatus RemoveObject::tick()
{
  const auto id = getInput<std::string>("id");
  if (!id) {return BT::NodeStatus::FAILURE;}
  auto scene = scene_->get();
  if (!scene->getAttachedObjects({id.value()}).empty()) {
    AttachedCollisionObject detach;
    detach.object.id = id.value();
    detach.object.operation = CollisionObject::REMOVE;
    scene->applyAttachedCollisionObject(detach);
  }
  if (!scene->getObjects({id.value()}).empty()) {
    CollisionObject object;
    object.id = id.value();
    object.operation = CollisionObject::REMOVE;
    scene->applyCollisionObject(object);
  }
  return BT::NodeStatus::SUCCESS;
}

BT::PortsList AttachObject::providedPorts()
{
  return {BT::InputPort<std::string>("id")};
}

BT::NodeStatus AttachObject::tick()
{
  const auto id = getInput<std::string>("id");
  if (!id) {return BT::NodeStatus::FAILURE;}
  AttachedCollisionObject object;
  object.link_name = "panda_hand";
  object.object.id = id.value();
  object.object.operation = CollisionObject::ADD;
  // The fingers may touch what they hold.
  object.touch_links = {"panda_hand", "panda_leftfinger", "panda_rightfinger"};
  return result(scene_->get()->applyAttachedCollisionObject(object));
}

BT::PortsList DetachObject::providedPorts()
{
  return {BT::InputPort<std::string>("id")};
}

BT::NodeStatus DetachObject::tick()
{
  const auto id = getInput<std::string>("id");
  if (!id) {return BT::NodeStatus::FAILURE;}
  AttachedCollisionObject object;
  object.link_name = "panda_hand";
  object.object.id = id.value();
  object.object.operation = CollisionObject::REMOVE;
  return result(scene_->get()->applyAttachedCollisionObject(object));
}
