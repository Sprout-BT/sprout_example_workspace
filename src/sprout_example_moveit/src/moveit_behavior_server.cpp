// Behavior server for the MoveIt example: a sprout::TreeServer with the
// motion nodes (nodes/motion.hpp) and planning scene nodes (nodes/scene.hpp).

#include <chrono>
#include <memory>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <sprout/tree_server.hpp>

#include "nodes/motion.hpp"
#include "nodes/scene.hpp"

class MoveItBehaviorServer : public sprout::TreeServer
{
public:
  explicit MoveItBehaviorServer(const rclcpp::NodeOptions & options)
  : sprout::TreeServer(options), groups_(std::make_shared<Groups>(node())),
    scene_(std::make_shared<Scene>()) {}

protected:
  void registerNodesIntoFactory(BT::BehaviorTreeFactory & factory) override
  {
    // Called again when the server reloads; register each node once.
    if (factory.builders().count("MoveToState") != 0) {return;}
    factory.registerNodeType<MoveToState>("MoveToState", groups_);
    factory.registerNodeType<MoveToPose>("MoveToPose", groups_);
    factory.registerNodeType<AddBox>("AddBox", scene_);
    factory.registerNodeType<RemoveObject>("RemoveObject", scene_);
    factory.registerNodeType<AttachObject>("AttachObject", scene_);
    factory.registerNodeType<DetachObject>("DetachObject", scene_);
  }

private:
  std::shared_ptr<Groups> groups_;
  std::shared_ptr<Scene> scene_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto server = std::make_shared<MoveItBehaviorServer>(rclcpp::NodeOptions());
  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(), 0, false, std::chrono::milliseconds(250));
  executor.add_node(server->node());
  executor.spin();
  executor.remove_node(server->node());
  rclcpp::shutdown();
  sprout::TreeServer::dispose(std::move(server));
  return 0;
}
