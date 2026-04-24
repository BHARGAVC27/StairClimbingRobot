# Autonomous Stair-Climbing Robot: Robotics Architecture

This document explains the core robotics concepts, sensors, and algorithms implemented to enable this robot to navigate and climb stairs autonomously.

---

## 1. Hardware & Simulation (URDF & Gazebo)
*   **Concept**: Unified Robot Description Format (URDF) & Xacro.
*   **Purpose**: Defines the robot's physical structure, including joint limits, mass, inertia, and visual properties.
*   **Role in Autonomy**: Accurate physics are critical for climbing. We use **Inertial properties** to ensure the robot doesn't tip over and **Contact coefficients (Friction/mu)** to ensure the tracks/wheels can grab the edges of the steps.

## 2. Actuation & Control (ros2_control)
*   **Topic**: `/diff_drive_base_controller` and `/flippers_controller`.
*   **Why used?**: Standardized ROS 2 interface for hardware abstraction.
*   **Purpose**: 
    *   **Differential Drive**: Manages the four wheels to provide forward/backward and turning motions.
    *   **Position Controllers**: Precisely angle the four flippers.
*   **How it helps**: Autonomy requires precise joint control. `ros2_control` ensures that if we command a flipper to 0.8 radians, it moves there with consistent torque and speed.

## 3. Perception - 360° LiDAR (LaserScan)
*   **Topic**: `/scan`
*   **Purpose**: Provides a 2D horizontal "slice" of the environment.
*   **How it helps**:
    *   **Stair Detection**: The LiDAR identifies a flat "wall" ahead, which the algorithm interprets as the first step of the stairs.
    *   **Proximity**: The robot uses the distance to the stairs to trigger the transition from "Approach" to "Climbing" states.
    *   **SLAM Ready**: This data is the foundation for creating a map of the environment (using SLAM).

## 4. Perception - Depth Camera (RGB-D)
*   **Topic**: `/camera/depth/points` (PointCloud2)
*   **Why used?**: LiDAR only sees one height; stairs are three-dimensional.
*   **Purpose**: Provides a dense 3D point cloud of the environment.
*   **How it helps**: In advanced versions of the autonomy script, the robot "sees" the gap between steps and the height of the platform, allowing it to adapt its flipper angle dynamically rather than using hardcoded values.

## 5. Inertial Measurement Unit (IMU)
*   **Topic**: `/imu/data`
*   **Why used?**: To detect the robot's orientation in space.
*   **Purpose**: Specifically monitors **Pitch** (the robot's tilt forward or backward).
*   **How it helps**: This is the "inner ear" of the robot. When the robot's pitch increases, the autonomy script knows it has successfully mounted a step. If the pitch becomes too steep, it triggers a recovery or abort sequence to prevent flipping.

## 6. Localization - EKF (Extended Kalman Filter)
*   **Package**: `robot_localization`
*   **Topic**: `/odometry/filtered`
*   **Why used?**: Wheel encoders (odometry) are notoriously unreliable on stairs because wheels slip and spin.
*   **Purpose**: Fuses **Wheel Odometry** and **IMU data** using a Kalman Filter.
*   **How it helps**: By combining the "distance traveled" from the wheels with the "rotation/acceleration" from the IMU, the EKF provides a highly accurate estimate of where the robot is. Even if the wheels are spinning uselessly against a step, the IMU tells the EKF that the robot isn't moving, preventing the "drift" that would confuse the autonomy logic.

## 7. State Machine Autonomy
*   **Logic**: `advanced_climbing.py`
*   **Why used?**: Climbing is a sequential, multi-step process.
*   **Purpose**: Breaks the mission into discrete states:
    1.  **SEARCHING**: Looking for obstacles.
    2.  **APPROACHING**: Closing the gap.
    3.  **LIFT_NOSE**: Using front flippers as levers to clear the vertical height.
    4.  **PUSH_UP**: Using rear flippers to propel the body onto the landing.
*   **How it helps**: It allows the robot to handle failures gracefully. If it's in the `LIFT_NOSE` state and doesn't detect a pitch change after 3 seconds, it can automatically back up and try again.

---

## Summary of the Autonomy Loop
1.  **LiDAR** finds the stairs.
2.  **EKF** tracks the approach distance.
3.  **IMU** monitors the tilt as the robot engages the step.
4.  **Flippers** (controlled via **ros2_control**) perform the physical "levering" to overcome the height.
5.  **State Machine** coordinates these inputs to move through the environment.
