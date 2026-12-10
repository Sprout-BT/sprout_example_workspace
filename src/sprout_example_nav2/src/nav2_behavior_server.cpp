// Behavior server for the Nav2 example: a sprout::TreeServer with the
// NavigateToPose node (nodes/navigate_to_pose.hpp).

#include <chrono>
#include <memory>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <sprout/tree_server.hpp>

#include "nodes/navigate_to_pose.hpp"

class Nav2BehaviorServer : public sprout::TreeServer
{
public:
  using sprout::TreeServer::TreeServer;

protected:
  void registerNodesIntoFactory(BT::BehaviorTreeFactory & factory) override
  {
    // Called again when the server reloads; register each node once.
    if (factory.builders().count("NavigateToPose") != 0) {return;}
    BT::RosNodeParams params(node(), "navigate_to_pose");
    params.server_timeout = std::chrono::seconds(5);
    factory.registerNodeType<NavigateToPose>("NavigateToPose", params);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto server = std::make_shared<Nav2BehaviorServer>(rclcpp::NodeOptions());
  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(), 0, false, std::chrono::milliseconds(250));
  executor.add_node(server->node());
  executor.spin();
  executor.remove_node(server->node());
  rclcpp::shutdown();
  sprout::TreeServer::dispose(std::move(server));
  return 0;
}
