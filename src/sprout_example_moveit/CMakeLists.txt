cmake_minimum_required(VERSION 3.16)
project(sprout_example_moveit LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sprout_bridge REQUIRED)
find_package(tf2 REQUIRED)

add_executable(moveit_behavior_server
  src/moveit_behavior_server.cpp
  src/nodes/motion.cpp
  src/nodes/scene.cpp
)
target_include_directories(moveit_behavior_server PRIVATE src ${sprout_bridge_INCLUDE_DIRS})
target_link_libraries(moveit_behavior_server
  behaviortree_cpp::behaviortree_cpp
  behaviortree_ros2::behaviortree_ros2
  moveit_ros_planning_interface::moveit_move_group_interface
  moveit_ros_planning_interface::moveit_planning_scene_interface
  rclcpp::rclcpp
  tf2::tf2
  ${sprout_bridge_LIBRARIES}
)

install(TARGETS moveit_behavior_server DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY behavior_trees config launch DESTINATION share/${PROJECT_NAME})

ament_package()
