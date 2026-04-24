#!/usr/bin/env python3

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


HELP = """
Combined teleop for stair climber
--------------------------------
Movement:
  w / s : increase / decrease linear velocity
  a / d : increase / decrease angular velocity
  x     : stop base motion

Flippers:
  r / f : raise / lower front flippers
  t / g : raise / lower rear flippers
  v     : reset both flipper pairs to neutral

General:
  h     : print this help
  q     : quit
"""


class StairClimberTeleop(Node):
    def __init__(self) -> None:
        super().__init__("stair_climber_teleop")
        self.cmd_pub = self.create_publisher(
            Twist, "/diff_drive_base_controller/cmd_vel_unstamped", 10
        )
        self.front_pub = self.create_publisher(
            Float64MultiArray, "/front_flippers_controller/commands", 10
        )
        self.rear_pub = self.create_publisher(
            Float64MultiArray, "/rear_flippers_controller/commands", 10
        )

        self.linear_step = 0.1
        self.angular_step = 0.25
        self.flipper_step = 0.12
        self.max_linear = 0.8
        self.max_angular = 1.5
        self.min_flipper = -1.3
        self.max_flipper = 1.3

        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.front_position = 0.0
        self.rear_position = 0.0

        self.create_timer(0.1, self.publish_commands)
        self.print_status()

    def clamp(self, value: float, lower: float, upper: float) -> float:
        return max(lower, min(upper, value))

    def publish_commands(self) -> None:
        twist = Twist()
        twist.linear.x = self.linear_velocity
        twist.angular.z = self.angular_velocity
        self.cmd_pub.publish(twist)

        front = Float64MultiArray()
        front.data = [self.front_position, self.front_position]
        self.front_pub.publish(front)

        rear = Float64MultiArray()
        rear.data = [self.rear_position, self.rear_position]
        self.rear_pub.publish(rear)

    def print_status(self) -> None:
        self.get_logger().info(
            f"linear={self.linear_velocity:.2f} m/s, "
            f"angular={self.angular_velocity:.2f} rad/s, "
            f"front={self.front_position:.2f} rad, "
            f"rear={self.rear_position:.2f} rad"
        )

    def handle_key(self, key: str) -> bool:
        if key == "w":
            self.linear_velocity = self.clamp(
                self.linear_velocity + self.linear_step, -self.max_linear, self.max_linear
            )
        elif key == "s":
            self.linear_velocity = self.clamp(
                self.linear_velocity - self.linear_step, -self.max_linear, self.max_linear
            )
        elif key == "a":
            self.angular_velocity = self.clamp(
                self.angular_velocity + self.angular_step, -self.max_angular, self.max_angular
            )
        elif key == "d":
            self.angular_velocity = self.clamp(
                self.angular_velocity - self.angular_step, -self.max_angular, self.max_angular
            )
        elif key == "x":
            self.linear_velocity = 0.0
            self.angular_velocity = 0.0
        elif key == "r":
            self.front_position = self.clamp(
                self.front_position + self.flipper_step, self.min_flipper, self.max_flipper
            )
        elif key == "f":
            self.front_position = self.clamp(
                self.front_position - self.flipper_step, self.min_flipper, self.max_flipper
            )
        elif key == "t":
            self.rear_position = self.clamp(
                self.rear_position - self.flipper_step, self.min_flipper, self.max_flipper
            )
        elif key == "g":
            self.rear_position = self.clamp(
                self.rear_position + self.flipper_step, self.min_flipper, self.max_flipper
            )
        elif key == "v":
            self.front_position = 0.0
            self.rear_position = 0.0
        elif key == "h":
            print(HELP)
            return True
        elif key == "q":
            return False
        else:
            return True

        self.print_status()
        return True


def read_key(settings) -> str:
    tty.setraw(sys.stdin.fileno())
    ready, _, _ = select.select([sys.stdin], [], [], 0.1)
    key = sys.stdin.read(1) if ready else ""
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def main() -> None:
    settings = termios.tcgetattr(sys.stdin)
    print(HELP)

    rclpy.init()
    node = StairClimberTeleop()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            key = read_key(settings)
            if key and not node.handle_key(key):
                break
    finally:
        stop = Twist()
        node.cmd_pub.publish(stop)

        front = Float64MultiArray()
        front.data = [node.front_position, node.front_position]
        node.front_pub.publish(front)

        rear = Float64MultiArray()
        rear.data = [node.rear_position, node.rear_position]
        node.rear_pub.publish(rear)

        node.destroy_node()
        rclpy.shutdown()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == "__main__":
    main()
