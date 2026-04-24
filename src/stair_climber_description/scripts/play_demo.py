#!/usr/bin/env python3

import json
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


DEFAULT_INPUT = Path("/tmp/stair_climber_demo.json")


class DemoPlayback(Node):
    def __init__(self) -> None:
        super().__init__("stair_climber_demo_playback")

        self.declare_parameter("input_path", str(DEFAULT_INPUT))
        self.declare_parameter("loop", False)

        self.input_path = Path(self.get_parameter("input_path").value)
        self.loop = bool(self.get_parameter("loop").value)

        data = json.loads(self.input_path.read_text())
        self.samples = data.get("samples", [])
        if not self.samples:
            raise RuntimeError(f"no samples found in {self.input_path}")

        self.sample_index = 0
        self.start_time = self.get_clock().now()

        self.cmd_pub = self.create_publisher(
            Twist, "/diff_drive_base_controller/cmd_vel_unstamped", 10
        )
        self.front_pub = self.create_publisher(
            Float64MultiArray, "/front_flippers_controller/commands", 10
        )
        self.rear_pub = self.create_publisher(
            Float64MultiArray, "/rear_flippers_controller/commands", 10
        )

        self.create_timer(0.02, self.playback_step)
        self.get_logger().info(
            f"playing {len(self.samples)} samples from {self.input_path}"
        )

    def elapsed(self) -> float:
        return (self.get_clock().now() - self.start_time).nanoseconds / 1e9

    def publish_sample(self, sample: dict) -> None:
        twist = Twist()
        twist.linear.x = float(sample["linear_x"])
        twist.angular.z = float(sample["angular_z"])
        self.cmd_pub.publish(twist)

        front = Float64MultiArray()
        front.data = [float(v) for v in sample["front"]]
        self.front_pub.publish(front)

        rear = Float64MultiArray()
        rear.data = [float(v) for v in sample["rear"]]
        self.rear_pub.publish(rear)

    def publish_stop(self) -> None:
        self.publish_sample(
            {
                "linear_x": 0.0,
                "angular_z": 0.0,
                "front": [0.0, 0.0],
                "rear": [0.0, 0.0],
            }
        )

    def playback_step(self) -> None:
        now_t = self.elapsed()

        while self.sample_index < len(self.samples) and self.samples[self.sample_index]["t"] <= now_t:
            self.publish_sample(self.samples[self.sample_index])
            self.sample_index += 1

        if self.sample_index >= len(self.samples):
            if self.loop:
                self.sample_index = 0
                self.start_time = self.get_clock().now()
            else:
                self.publish_stop()
                self.get_logger().info("demo playback complete")
                raise SystemExit


def main() -> None:
    rclpy.init()
    node = DemoPlayback()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
