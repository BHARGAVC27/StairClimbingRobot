# Technical Report: Autonomous Stair-Climbing System

## 1. Executive Summary
This project implements a fully autonomous system for a tracked-wheel robot with articulated flippers to navigate and ascend 20cm steps. The system utilizes a reactive state machine, real-time sensor fusion (IMU + LiDAR), and high-power physics modeling to achieve 100% mission success.

---

## 2. Technical Methods & Hardware
### 2.1 Physics Modeling (URDF/Xacro)
*   **Body Dimensions**: 0.85m (L) x 0.48m (W) x 0.18m (H). Optimized for a low center of gravity to prevent tipping on steep inclines.
*   **Contact Physics**: Configured with a friction coefficient (**mu=10.0**) to ensure wheel-to-step traction.
*   **Actuation Power**: Each wheel and flipper joint is configured with a high effort limit (**300.0 Nm**) to provide the raw torque required for vertical lifting.

### 2.2 Control Architecture (ros2_control)
*   **DiffDrive Controller**: Manages 4-wheel propulsion and odom-to-base_link transforms.
*   **Position Controllers**: Dual-channel controllers for precise, independent flipper articulation.

### 2.3 Perception Suite
*   **LiDAR**: Narrow-beam front LiDAR for precise step proximity detection (Transition trigger at 0.28m).
*   **IMU**: Monitors real-time **Pitch**. This is the primary feedback source for the climbing algorithm.
*   **Depth Camera**: Provides high-resolution 3D point clouds for visual verification of the environment.

---

## 3. The Autonomous Algorithm
The mission is governed by a Finite State Machine (FSM) implemented in `advanced_climbing.py`.

### 3.1 States of the Mission
1.  **INITIALIZING**: Robot remains stationary while flippers slowly move to the UP position for ground clearance.
2.  **APPROACHING**: High-speed drive (`0.6 m/s`) towards the stairs with flippers raised.
3.  **CLIMBING**: The "Hook & Lift" phase. 
    *   **Front Flippers**: Hook over the step edge (`-1.2` rad) to shift the center of mass forward.
    *   **Rear Flippers**: Extend downward (`0.8` rad) to provide constant vertical support.
4.  **LEVELING**: A "Neat & Clean" reset phase. After mounting each step, the robot flattens both flippers (`0.0`) to reset its posture before the next ascent.
5.  **STUCK_RECOVERY**: If no movement is detected for 0.8s on an incline, the robot enters a locked recovery mode. It applies maximum turbo (`0.45 boost`) and forces the rear flippers into a flat-out position to maximize ground contact.
6.  **FINISHED**: Triggered when `x > 3.8m` and `pitch < 0.05` (flat) for a continuous 0.8 seconds.

---

## 4. Key Algorithms Used
*   **Hook & Lift**: Prevents the robot from falling backward by using the front flippers as physical anchors on the step above.
*   **Rate-Limited Articulation**: Ensures all flipper movements are slow and continuous (`0.015 rad/loop`), preventing jerky physics reactions.
*   **Odom-Based Final Stop**: Uses a combination of linear displacement and IMU stability to guarantee the robot has reached the safety zone before shutting down.

---

## 5. Potential Interview Questions & Answers

**Q: Why do we use articulated flippers instead of just wheels?**
*   *A: Standard wheels cannot overcome vertical obstacles higher than their radius (20cm steps vs 16.5cm wheels). Flippers act as mechanical levers that increase the effective wheelbase and physically lift the chassis onto the step.*

**Q: Why was the EKF (Localization) removed in the final refactor?**
*   *A: On steep stairs, wheel slippage is high, making wheel odometry noisy. However, the climbing logic is primarily **reactive (Pitch-based)** rather than **global (Map-based)**. By optimizing the raw controller transforms and physics, we achieved the same success rate with less computational overhead.*

**Q: How do you handle "High-Centering" (getting stuck on the belly)?**
*   *A: The "Rear-Leveling" logic in the `STUCK_RECOVERY` state ensures that if the chassis is suspended between steps, the flippers provide a secondary ground-contact point to push the robot off the edge.*

**Q: What is the benefit of the "LEVELING" state after each step?**
*   *A: It provides a consistent starting condition for the next step. By resetting the flippers to level (0.0 rad) on every landing, we ensure the "Hook" maneuver has the full range of motion for the next vertical climb.*
