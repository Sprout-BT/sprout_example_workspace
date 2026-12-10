cmake_minimum_required(VERSION 3.16)
project(sprout_example_nav2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sprout_bridge REQUIRED)

add_executable(nav2_behavior_server
  src/nav2_behavior_server.cpp
  src/nodes/navigate_to_pose.cpp
)
target_include_directories(nav2_behavior_server PRIVATE src ${sprout_bridge_INCLUDE_DIRS})
target_link_libraries(nav2_behavior_server
  behaviortree_cpp::behaviortree_cpp
  behaviortree_ros2::behaviortree_ros2
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${nav2_msgs_TARGETS}
  ${sprout_bridge_LIBRARIES}
)

install(TARGETS nav2_behavior_server DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY behavior_trees config launch DESTINATION share/${PROJECT_NAME})

ament_package()
