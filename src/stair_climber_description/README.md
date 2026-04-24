# Stair Climber Description

This package provides a ROS 2 Humble and Gazebo Classic baseline for a stair-climbing robot.

## Features

- Four-wheel differential drive base
- Four articulated flippers to assist with stair approach and body pitch control
- Gazebo Classic world with a simple stair set and landing
- `ros2_control` configuration for wheel velocity and flipper position control

## Build

```bash
cd /home/bhargav/stair_robot_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

## Run

```bash
ros2 launch stair_climber_description sim.launch.py
```

Start the combined keyboard teleop from a second terminal after the simulator is up:

```bash
ros2 run stair_climber_description teleop_keyboard.py
```

## Teleop Keys

```text
w / s  increase / decrease forward speed
a / d  increase / decrease turning rate
x      stop base motion

r / f  raise / lower front flippers
t / g  raise / lower rear flippers
v      reset both flipper pairs to neutral

h      print help
q      quit
```

## Example Commands

Drive the base:

```bash
ros2 topic pub /diff_drive_base_controller/cmd_vel_unstamped geometry_msgs/msg/Twist \
  "{linear: {x: 0.35}, angular: {z: 0.0}}" -r 10
```

Raise front flippers for stair approach:

```bash
ros2 topic pub /front_flippers_controller/commands std_msgs/msg/Float64MultiArray \
  "{data: [0.85, 0.85]}" --once
```

Raise rear flippers to push over a stair edge:

```bash
ros2 topic pub /rear_flippers_controller/commands std_msgs/msg/Float64MultiArray \
  "{data: [-0.65, -0.65]}" --once
```

## Suggested Stair-Climbing Sequence

1. Set both front flippers to about `0.7` to `0.9` rad before contacting the first step.
2. Drive slowly, around `0.2` to `0.35 m/s`, to keep contact forces stable.
3. Once the front wheels crest a step, rotate the rear flippers down to support the body pitch.
4. Reduce flipper angles on the landing to return to neutral.

```
  Run it like this:

  cd /home/bhargav/stair_robot_ws
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ros2 launch stair_climber_description sim.launch.py

  In a second terminal:

  cd /home/bhargav/stair_robot_ws
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ros2 run stair_climber_description teleop_keyboard.py
```
