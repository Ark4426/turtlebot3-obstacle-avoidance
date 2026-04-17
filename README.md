# Autonomous Bot (ROS2 Humble)

A TurtleBot3 simulation with FSM-based obstacle avoidance and color-goal seeking.

## Requirements
- ROS2 Humble
- TurtleBot3 packages: `sudo apt install ros-humble-turtlebot3*`
- Gazebo Classic: `sudo apt install ros-humble-gazebo-ros-pkgs`

## Build & Run
```bash
cd ~/your_ws
colcon build
source install/setup.bash
export TURTLEBOT3_MODEL=burger

# Empty world
ros2 launch autonomous_bot empty_world.launch.py

# Custom world
ros2 launch autonomous_bot New_world.launch.py

# Run obstacle avoider
ros2 run autonomous_bot obstacle_avoider
