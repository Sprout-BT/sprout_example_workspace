# Sprout example workspace

Two simulated robots to try [Sprout](https://sproutbt.com) with.

- `sprout_example_nav2`: TurtleBot3 with Nav2 in Gazebo. Behaviors: `GoToPose`, `Patrol`.
- `sprout_example_moveit`: Panda arm with MoveIt 2. Behaviors: `Home`, `PickAndPlace`.

## Requirements

Ubuntu 24.04, ROS 2 Jazzy and `python3-vcstool`.

Install the Sprout app and the Sprout bridge from [sproutbt.com](https://sproutbt.com/#download).

## Build

```bash
git clone https://github.com/Sprout-BT/sprout_example_workspace.git
cd sprout_example_workspace
vcs import src < deps.repos
rosdep install --from-paths src --ignore-src -y --skip-keys sprout_bridge
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

## Run

Run one example at a time.

```bash
source install/setup.bash
ros2 launch sprout_example_nav2 nav2_demo.launch.py
```

```bash
source install/setup.bash
ros2 launch sprout_example_moveit moveit_demo.launch.py
```

In Sprout, connect to `localhost` and start a behavior.

Behaviors you make in Sprout are saved in the package's `behavior_trees` folder.
