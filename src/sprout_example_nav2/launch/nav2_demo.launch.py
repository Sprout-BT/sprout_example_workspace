"""TurtleBot3 in Gazebo with Nav2, the behavior server and sprout_bridge."""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def robot_description(sim):
    """Return the TurtleBot3 URDF with mesh paths that exist."""
    with open(os.path.join(sim, 'urdf', 'turtlebot3_waffle.urdf'), encoding='utf-8') as f:
        urdf = f.read()
    wrong = 'package://nav2_minimal_tb3_sim/models/'
    right = wrong + 'turtlebot3_model/meshes/'
    return urdf.replace(right, wrong).replace(wrong, right)


def generate_launch_description():
    share = get_package_share_directory('sprout_example_nav2')
    bringup = get_package_share_directory('nav2_bringup')
    sim = get_package_share_directory('nav2_minimal_tb3_sim')

    # Gazebo without a window. The stock launch starts Gazebo and xacro (which
    # writes the world file) together; here Gazebo waits for xacro.
    world = os.path.join(tempfile.mkdtemp(prefix='sprout_nav2_'), 'world.sdf')
    xacro = ExecuteProcess(cmd=[
        'xacro', '-o', world, 'headless:=true',
        os.path.join(sim, 'worlds', 'tb3_sandbox.sdf.xacro')])
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', '--headless-rendering', world], output='screen')

    # Nav2 with AMCL localized where the robot spawns.
    params = RewrittenYaml(
        source_file=os.path.join(bringup, 'params', 'nav2_params.yaml'),
        param_rewrites={
            'amcl.ros__parameters.set_initial_pose': 'True',
            'amcl.ros__parameters.initial_pose.x': '-2.0',
            'amcl.ros__parameters.initial_pose.y': '-0.5',
        },
        convert_types=True)
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'tb3_simulation_launch.py')),
        launch_arguments={
            'use_simulator': 'False',
            'use_rviz': 'False',
            'use_robot_state_pub': 'False',
            'params_file': params,
        }.items())

    return LaunchDescription([
        xacro,
        RegisterEventHandler(OnProcessExit(target_action=xacro, on_exit=[gazebo])),
        nav2,
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'use_sim_time': True, 'robot_description': robot_description(sim)}]),
        Node(
            package='sprout_example_nav2', executable='nav2_behavior_server',
            name='nav_behaviors', output='screen',
            parameters=[os.path.join(share, 'config', 'behavior_server.yaml'),
                        {'use_sim_time': True}]),
        Node(package='sprout_bridge', executable='sprout_bridge', output='screen'),
    ])
