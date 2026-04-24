#!/usr/bin/env python3

import math
from enum import Enum, auto

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float64MultiArray


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


class StairState(Enum):
    WAIT_FOR_SENSORS = auto()
    ALIGN = auto()
    APPROACH = auto()
    PRELOAD = auto()
    CLIMB = auto()
    RECOVERY = auto()
    LANDING = auto()
    STOP = auto()
    ABORT = auto()


class StairAutonomy(Node):
    def __init__(self) -> None:
        super().__init__("stair_autonomy")

        # Known world geometry from stairs.world. We use it directly to make the
        # controller deterministic in the fixed Gazebo scenario.
        self.stair_front_x = 1.45
        self.landing_front_x = 3.49
        self.stop_x = 4.45
        self.target_y = 0.0

        self.max_pitch_abort = 1.0
        self.progress_timeout = 4.0
        self.max_recovery_attempts = 3

        self.have_odom = False
        self.have_imu = False
        self.have_scan = False

        self.x_position = 0.0
        self.y_position = 0.0
        self.yaw = 0.0
        self.pitch = 0.0
        self.forward_velocity = 0.0
        self.front_range = float("inf")

        self.front_position = 0.0
        self.rear_position = 0.0
        self.commanded_linear = 0.0
        self.commanded_angular = 0.0

        self.state = StairState.WAIT_FOR_SENSORS
        self.state_start_time = self.get_clock().now()
        self.last_progress_time = self.get_clock().now()
        self.last_progress_x = 0.0
        self.recovery_attempts = 0

        self.cmd_pub = self.create_publisher(
            Twist, "/diff_drive_base_controller/cmd_vel_unstamped", 10
        )
        self.front_pub = self.create_publisher(
            Float64MultiArray, "/front_flippers_controller/commands", 10
        )
        self.rear_pub = self.create_publisher(
            Float64MultiArray, "/rear_flippers_controller/commands", 10
        )

        self.create_subscription(Odometry, "/odometry/filtered", self.odom_callback, 10)
        self.create_subscription(Imu, "/imu/data", self.imu_callback, 10)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)

        self.create_timer(0.05, self.control_loop)
        self.get_logger().info("stair autonomy ready")

    def odom_callback(self, msg: Odometry) -> None:
        self.have_odom = True
        pose = msg.pose.pose
        self.x_position = pose.position.x
        self.y_position = pose.position.y
        self.yaw = self.quaternion_to_yaw(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        self.forward_velocity = msg.twist.twist.linear.x

    def imu_callback(self, msg: Imu) -> None:
        self.have_imu = True
        self.pitch = self.quaternion_to_pitch(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )

    def scan_callback(self, msg: LaserScan) -> None:
        self.have_scan = True

        valid_ranges = []
        for i, distance in enumerate(msg.ranges):
            if not math.isfinite(distance):
                continue
            angle = msg.angle_min + i * msg.angle_increment
            if abs(angle) <= 0.18:
                valid_ranges.append(distance)

        if valid_ranges:
            self.front_range = min(valid_ranges)
        else:
            self.front_range = float("inf")

    def quaternion_to_pitch(self, x: float, y: float, z: float, w: float) -> float:
        sinp = 2.0 * (w * y - z * x)
        sinp = clamp(sinp, -1.0, 1.0)
        return math.asin(sinp)

    def quaternion_to_yaw(self, x: float, y: float, z: float, w: float) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def elapsed_state_time(self) -> float:
        return (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9

    def elapsed_progress_time(self) -> float:
        return (self.get_clock().now() - self.last_progress_time).nanoseconds / 1e9

    def set_state(self, new_state: StairState) -> None:
        if new_state == self.state:
            return
        self.state = new_state
        self.state_start_time = self.get_clock().now()
        self.get_logger().info(
            f"state -> {self.state.name} | x={self.x_position:.2f} "
            f"y={self.y_position:.2f} pitch={self.pitch:.2f} range={self.front_range:.2f}"
        )

    def update_progress(self) -> None:
        if self.x_position > self.last_progress_x + 0.03:
            self.last_progress_x = self.x_position
            self.last_progress_time = self.get_clock().now()

    def publish_motion(self, linear_x: float, angular_z: float = 0.0) -> None:
        self.commanded_linear = linear_x
        self.commanded_angular = angular_z

        twist = Twist()
        twist.linear.x = linear_x
        twist.angular.z = angular_z
        self.cmd_pub.publish(twist)

    def publish_flippers(self) -> None:
        front = Float64MultiArray()
        front.data = [self.front_position, self.front_position]
        self.front_pub.publish(front)

        rear = Float64MultiArray()
        rear.data = [self.rear_position, self.rear_position]
        self.rear_pub.publish(rear)

    def stop_robot(self) -> None:
        self.publish_motion(0.0, 0.0)
        self.publish_flippers()

    def set_commands(self, linear_x: float, angular_z: float, front: float, rear: float) -> None:
        self.front_position = front
        self.rear_position = rear
        self.publish_flippers()
        self.publish_motion(linear_x, angular_z)

    def alignment_angular(self) -> float:
        y_error = self.target_y - self.y_position
        yaw_error = -self.yaw
        return clamp(2.5 * y_error + 1.4 * yaw_error, -0.5, 0.5)

    def check_abort_conditions(self) -> None:
        if abs(self.pitch) > self.max_pitch_abort:
            self.set_state(StairState.ABORT)

    def maybe_enter_recovery(self) -> None:
        if self.state not in (StairState.CLIMB, StairState.PRELOAD):
            return

        slow_progress = self.elapsed_progress_time() > self.progress_timeout
        not_moving = abs(self.forward_velocity) < 0.02 and self.commanded_linear > 0.05
        if slow_progress and not_moving:
            if self.recovery_attempts >= self.max_recovery_attempts:
                self.set_state(StairState.ABORT)
            else:
                self.recovery_attempts += 1
                self.set_state(StairState.RECOVERY)

    def climb_schedule(self) -> tuple[float, float, float]:
        x = self.x_position

        if x < 1.72:
            front, rear, linear = 1.05, -0.10, 0.11
        elif x < 2.06:
            front, rear, linear = 1.00, -0.30, 0.10
        elif x < 2.40:
            front, rear, linear = 0.92, -0.50, 0.095
        elif x < 2.74:
            front, rear, linear = 0.82, -0.68, 0.095
        elif x < 3.08:
            front, rear, linear = 0.68, -0.85, 0.090
        elif x < 3.42:
            front, rear, linear = 0.48, -1.00, 0.085
        else:
            front, rear, linear = 0.18, -0.45, 0.10

        # Pitch-based correction keeps the body supported when it loads up on
        # a step edge.
        if self.pitch > 0.40:
            linear = min(linear, 0.06)
            front = max(front, 0.95)
            rear = min(rear, -1.05)
        elif self.pitch > 0.25:
            linear = min(linear, 0.08)
            rear = min(rear, -0.90)
        elif self.pitch < -0.08:
            front = max(0.10, front - 0.15)

        return linear, front, rear

    def control_loop(self) -> None:
        if not (self.have_odom and self.have_imu and self.have_scan):
            missing = []
            if not self.have_odom:
                missing.append("/odom")
            if not self.have_imu:
                missing.append("/imu/data")
            if not self.have_scan:
                missing.append("/front/scan")
            self.get_logger().info(f"waiting for sensors: {', '.join(missing)}", throttle_duration_sec=3.0)
            self.front_position = 0.0
            self.rear_position = 0.0
            self.stop_robot()
            return

        if self.state == StairState.WAIT_FOR_SENSORS:
            self.last_progress_x = self.x_position
            self.last_progress_time = self.get_clock().now()
            self.set_state(StairState.ALIGN)

        self.update_progress()
        self.check_abort_conditions()
        self.maybe_enter_recovery()

        if self.state == StairState.ALIGN:
            angular = self.alignment_angular()
            linear = 0.05 if abs(self.y_position) > 0.03 or abs(self.yaw) > 0.08 else 0.16
            self.set_commands(linear, angular, 0.0, 0.0)

            if (abs(self.y_position) < 0.03 and abs(self.yaw) < 0.08) or self.front_range < 1.4:
                self.set_state(StairState.APPROACH)

        elif self.state == StairState.APPROACH:
            angular = self.alignment_angular()
            self.set_commands(0.18, angular, 0.20, 0.0)

            if self.front_range < 0.48 or self.x_position >= self.stair_front_x - 0.12:
                self.set_state(StairState.PRELOAD)

        elif self.state == StairState.PRELOAD:
            angular = clamp(self.alignment_angular(), -0.25, 0.25)
            self.set_commands(0.12, angular, 1.00, -0.08)

            if self.pitch > 0.08 or self.x_position >= self.stair_front_x + 0.02:
                self.set_state(StairState.CLIMB)

        elif self.state == StairState.CLIMB:
            linear, front, rear = self.climb_schedule()
            self.set_commands(linear, 0.0, front, rear)

            if self.x_position >= self.landing_front_x + 0.12 and self.pitch < 0.14:
                self.set_state(StairState.LANDING)

        elif self.state == StairState.RECOVERY:
            # Extra flipper preload and low-speed push to get over a step edge.
            self.set_commands(0.06, 0.0, 1.10, -1.10)
            if self.elapsed_state_time() > 1.8:
                self.last_progress_time = self.get_clock().now()
                self.set_state(StairState.CLIMB)

        elif self.state == StairState.LANDING:
            angular = clamp(self.alignment_angular(), -0.20, 0.20)
            self.set_commands(0.10, angular, 0.10, -0.10)

            if self.x_position >= self.stop_x:
                self.front_position = 0.0
                self.rear_position = 0.0
                self.publish_flippers()
                self.set_state(StairState.STOP)

        elif self.state == StairState.STOP:
            self.front_position = 0.0
            self.rear_position = 0.0
            self.stop_robot()

        elif self.state == StairState.ABORT:
            self.front_position = 0.0
            self.rear_position = 0.0
            self.stop_robot()


def main() -> None:
    rclpy.init()
    node = StairAutonomy()
    try:
        rclpy.spin(node)
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
