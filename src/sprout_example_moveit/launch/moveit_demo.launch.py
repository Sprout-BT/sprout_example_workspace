"""Panda arm with MoveIt 2 on mock hardware, the behavior server and sprout_bridge."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    share = get_package_share_directory('sprout_example_moveit')
    panda = get_package_share_directory('moveit_resources_panda_moveit_config')
    moveit = (
        MoveItConfigsBuilder('moveit_resources_panda')
        .robot_description(file_path='config/panda.urdf.xacro')
        .trajectory_execution(file_path='config/gripper_moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs())

    return LaunchDescription([
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--frame-id', 'world', '--child-frame-id', 'panda_link0']),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[moveit.robot_description]),
        Node(
            package='controller_manager', executable='ros2_control_node',
            parameters=[os.path.join(panda, 'config', 'ros2_controllers.yaml')],
            remappings=[('/controller_manager/robot_description', '/robot_description')]),
        Node(
            package='controller_manager', executable='spawner',
            arguments=['joint_state_broadcaster', 'panda_arm_controller', 'panda_hand_controller']),
        Node(
            package='moveit_ros_move_group', executable='move_group', output='screen',
            parameters=[moveit.to_dict()]),
        Node(
            package='sprout_example_moveit', executable='moveit_behavior_server',
            name='arm_behaviors', output='screen',
            parameters=[os.path.join(share, 'config', 'behavior_server.yaml'), moveit.to_dict()]),
        Node(package='sprout_bridge', executable='sprout_bridge', output='screen'),
    ])
