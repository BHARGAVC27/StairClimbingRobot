#!/usr/bin/env python3

import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


DEFAULT_OUTPUT = Path("stair_climb_data.json")


class DemoRecorder(Node):
    def __init__(self) -> None:
        super().__init__("stair_climber_demo_recorder")

        self.declare_parameter("output_path", str(DEFAULT_OUTPUT))
        self.declare_parameter("sample_period", 0.05) # Higher resolution

        self.output_path = Path(self.get_parameter("output_path").value)
        self.sample_period = float(self.get_parameter("sample_period").value)

        # State to record
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.front = 0.0
        self.rear = 0.0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pitch = 0.0

        self.start_time = self.get_clock().now()
        self.samples = []

        # Subscriptions for user actions
        self.create_subscription(Twist, "/diff_drive_base_controller/cmd_vel_unstamped", self.cmd_callback, 10)
        self.create_subscription(Float64MultiArray, "/front_flippers_controller/commands", self.front_callback, 10)
        self.create_subscription(Float64MultiArray, "/rear_flippers_controller/commands", self.rear_callback, 10)
        
        # Subscriptions for robot response
        self.create_subscription(Odometry, "/odometry/filtered", self.odom_callback, 10)
        self.create_subscription(Imu, "/imu/data", self.imu_callback, 10)

        self.create_timer(self.sample_period, self.record_sample)
        self.get_logger().info(f"RECORDING STARTED. Output: {self.output_path}")

    def cmd_callback(self, msg: Twist) -> None:
        self.linear_x = float(msg.linear.x)
        self.angular_z = float(msg.angular.z)

    def front_callback(self, msg: Float64MultiArray) -> None:
        if msg.data:
            self.front = float(msg.data[0])

    def rear_callback(self, msg: Float64MultiArray) -> None:
        if msg.data:
            self.rear = float(msg.data[0])

    def odom_callback(self, msg: Odometry) -> None:
        self.pos_x = msg.pose.pose.position.x
        self.pos_y = msg.pose.pose.position.y

    def imu_callback(self, msg: Imu) -> None:
        q = msg.orientation
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        self.pitch = math.asin(max(-1.0, min(1.0, sinp)))

    def elapsed(self) -> float:
        return (self.get_clock().now() - self.start_time).nanoseconds / 1e9

    def record_sample(self) -> None:
        self.samples.append(
            {
                "t": self.elapsed(),
                "cmd_linear_x": self.linear_x,
                "cmd_angular_z": self.angular_z,
                "flipper_front": self.front,
                "flipper_rear": self.rear,
                "robot_x": self.pos_x,
                "robot_y": self.pos_y,
                "robot_pitch": self.pitch
            }
        )

    def save(self) -> None:
        payload = {
            "samples": self.samples,
        }
        self.output_path.write_text(json.dumps(payload, indent=2))
        self.get_logger().info(f"SAVED {len(self.samples)} samples to {self.output_path.absolute()}")


def main() -> None:
    rclpy.init()
    node = DemoRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
