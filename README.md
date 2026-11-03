# FSM-Based Autonomous TurtleBot3: Obstacle Avoidance + Color-Goal Seeking (ROS 2)

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-blue) ![Gazebo](https://img.shields.io/badge/Gazebo-Classic%2011-orange) ![OpenCV](https://img.shields.io/badge/OpenCV-HSV-green)

A ROS 2 Humble package (`autonomous_bot`) where a TurtleBot3 Waffle Pi runs **finite-state machines** that combine **LiDAR** (obstacle avoidance) and the **camera** (OpenCV HSV colour detection) to move autonomously in Gazebo, with a **manual keyboard override**.

## Nodes

### `behavior_controller`: seek a blue goal (5-state FSM, 10 Hz)

```
                 keyboard input on /keyboard_vel
   IDLE ◄──────────────────────────────────────► MANUAL_CONTROL   (back to IDLE after 2 s without input)
    │ blue object visible
    ▼                       obstacle < 0.4 m
 AUTONOMOUS_SEEKING ◄─────────────────────────► OBSTACLE_AVOIDANCE (turn in place until clear)
    │ goal centred and < 0.4 m
    ▼
 GOAL_FOUND (stop)
```

- Blue detection: HSV mask (`H 100–140`) → largest contour > 500 px² → centroid left / centre / right of the image → steer or drive.
- Obstacle check uses the front ±30° of the LiDAR scan. Priority: obstacle > manual > autonomous.

### `obstacle_avoider`: roam and avoid (10 Hz)

`IDLE → MOVING_FORWARD`; if something is within **0.8 m** ahead it turns toward the more open side (`TURN_LEFT` / `TURN_RIGHT`), and within **0.6 m** it first **reverses** for 1 s. It also shows the camera feed in an OpenCV window and accepts the same keyboard override.

| Topic | Type | Used by |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | both |
| `/camera/image_raw` | `sensor_msgs/Image` | both |
| `/keyboard_vel` | `geometry_msgs/Twist` | both (manual override) |
| `/cmd_vel` | `geometry_msgs/Twist` | output |

## Run it (Ubuntu 22.04 / WSL2 + ROS 2 Humble)

```bash
sudo apt install ros-humble-turtlebot3* ros-humble-gazebo-ros-pkgs ros-humble-cv-bridge \
  ros-humble-teleop-twist-keyboard python3-opencv

# New_world uses a few classic Gazebo library models (brick_box_3x1x3, number1..9).
# Install them once if Gazebo hangs while loading the world:
git clone --depth 1 --filter=blob:none --sparse https://github.com/osrf/gazebo_models /tmp/gazebo_models
cd /tmp/gazebo_models && git sparse-checkout set brick_box_3x1x3 number1 number2 number4 number6 number8 number9
cp -r brick_box_3x1x3 number* ~/.gazebo/models/

mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Ark4426/turtlebot3-obstacle-avoidance.git autonomous_bot
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi

ros2 launch autonomous_bot New_world.launch.py      # custom world (robot included), or empty_world.launch.py
ros2 run autonomous_bot obstacle_avoider            # or: behavior_controller

# Optional manual override (either node)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=keyboard_vel
```

## Tested

Verified on ROS 2 Humble + Gazebo 11 under WSL2 (Nov 2026):
- `obstacle_avoider` in `New_world`: drove about 16 m in 45 s, repeatedly cycling `MOVING_FORWARD → TURN_LEFT → MOVING_FORWARD` around obstacles. It also runs in `empty_world`.
- `behavior_controller`: keyboard override took control (`IDLE → MANUAL_CONTROL`), drove the robot about 1 m, then timed out back to `IDLE`.

## Skills demonstrated

ROS 2 nodes, topics and QoS · finite-state-machine robot behaviour · LiDAR-based reactive navigation · OpenCV colour segmentation · Gazebo world creation · teleoperation override
