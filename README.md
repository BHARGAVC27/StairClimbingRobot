# Project Guide: Autonomous Stair-Climbing Robot

This guide provides instructions on how to set up, build, and run the autonomous stair-climbing mission.

---

## 1. Prerequisites
Ensure you have ROS 2 Humble installed on Ubuntu 22.04. The following packages are required:
```bash
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-ros2-control ros-humble-gazebo-ros2-control ros-humble-xacro
```

## 2. Workspace Setup & Build
From the root of your workspace (`stair_robot_ws`):
```bash
# Build the package
colcon build --packages-select stair_climber_description

# Source the setup script
source install/setup.bash
```

## 3. Launching the Autonomous Mission
The mission is fully automated. Launching this file will start the Gazebo simulation, open RViz for visualization, and initiate the autonomy logic.

```bash
ros2 launch stair_climber_description advanced_autonomy.launch.py
```
*Note: There is a 15-second delay built into the launch to allow Gazebo to initialize before the robot starts moving.*

## 4. Visualization (RViz)
RViz opens automatically. Key displays to monitor:
*   **RobotModel**: Real-time 3D visualization of the robot and flippers.
*   **LaserScan**: Red points showing the front LiDAR detecting the stairs.
*   **Odometry**: The path the robot has traveled.
*   **TF**: Coordinate frames showing the robot's pitch (tilt) in real-time.

## 5. Manual Teleoperation (Optional)
If you want to control the robot manually for testing:
1.  Close the autonomy terminal.
2.  Run the teleop node:
    ```bash
    ros2 run stair_climber_description teleop_keyboard.py
    ```
    *   `w/s`: Drive forward/back.
    *   `r/f`: Front Flippers (Up/Down).
    *   `t/g`: Rear Flippers (Up/Down).

## 6. Troubleshooting
*   **Robot not moving**: Ensure you have sourced `install/setup.bash` in every new terminal.
*   **Gazebo Crash**: If Gazebo hangs, run `pkill -9 gzserver` and `pkill -9 gzclient` and restart the launch.

```bash
gemini --resume ad013944-6590-498b-97b0-c94ebbc6eb83
```
