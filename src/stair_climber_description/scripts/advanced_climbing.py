#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from enum import Enum, auto
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray

class State(Enum):
    INITIALIZING = auto()
    APPROACHING = auto()
    CLIMBING = auto()
    LEVELING = auto()
    STUCK_RECOVERY = auto()
    FINISHED = auto()

class AdvancedClimbing(Node):
    def __init__(self):
        super().__init__('advanced_climbing')
        
        self.cmd_pub = self.create_publisher(Twist, '/diff_drive_base_controller/cmd_vel_unstamped', 10)
        self.front_flipper_pub = self.create_publisher(Float64MultiArray, '/front_flippers_controller/commands', 10)
        self.rear_flipper_pub = self.create_publisher(Float64MultiArray, '/rear_flippers_controller/commands', 10)
        
        self.create_subscription(LaserScan, '/front/scan', self.scan_callback, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_callback, 10)
        self.create_subscription(Odometry, '/diff_drive_base_controller/odom', self.odom_callback, 10)
        
        self.state = State.INITIALIZING
        self.pitch = 0.0
        self.curr_x = 0.0
        self.last_x = 0.0
        self.last_progress_time = self.get_clock().now()
        self.flat_start_time = None
        self.min_front_dist = float('inf')
        self.was_pitching_up = False
        
        # RAW HARDWARE: Negative = UP, Positive = DOWN, 0.0 = Level
        self.cf = 0.0
        self.cr = 0.0
        self.tf = -1.1
        self.tr = -1.1
        
        self.f_speed = 0.015 # Professional slow movement
        self.base_speed = 0.55 # High speed for "fast" mission
        self.turbo = 0.0
        
        self.create_timer(0.05, self.control_loop)
        self.get_logger().info("FINAL PROJECT NODE: Initialized and ready.")

    def scan_callback(self, msg):
        front_ranges = [r for i, r in enumerate(msg.ranges) if abs(msg.angle_min + i * msg.angle_increment) < 0.12]
        self.min_front_dist = min(front_ranges) if front_ranges else float('inf')

    def imu_callback(self, msg):
        q = msg.orientation
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        self.pitch = -math.asin(max(-1.0, min(1.0, sinp)))

    def odom_callback(self, msg):
        self.curr_x = msg.pose.pose.position.x

    def update_hardware(self):
        df = self.tf - self.cf
        self.cf += math.copysign(min(abs(df), self.f_speed), df)
        dr = self.tr - self.cr
        self.cr += math.copysign(min(abs(dr), self.f_speed), dr)

        self.front_flipper_pub.publish(Float64MultiArray(data=[float(self.cf), float(self.cf)]))
        self.rear_flipper_pub.publish(Float64MultiArray(data=[float(self.cr), float(self.cr)]))

    def drive(self, linear):
        msg = Twist()
        msg.linear.x = float(linear + self.turbo)
        self.cmd_pub.publish(msg)

    def change_state(self, new_state):
        if self.state != new_state:
            self.get_logger().info(f"STATE: {self.state.name} -> {new_state.name} | x={self.curr_x:.2f}")
            self.state = new_state
            self.last_progress_time = self.get_clock().now()
            self.turbo = 0.0
            # Return to normal speed when state changes
            if self.state == State.STUCK_RECOVERY:
                self.f_speed = 0.05
            else:
                self.f_speed = 0.015

    def control_loop(self):
        self.update_hardware()
        now = self.get_clock().now()
        elapsed_stuck = (now - self.last_progress_time).nanoseconds / 1e9
        
        if self.curr_x > self.last_x + 0.02:
            self.last_x = self.curr_x
            self.last_progress_time = now
            if self.state == State.STUCK_RECOVERY:
                self.change_state(State.CLIMBING)

        if self.state == State.INITIALIZING:
            self.drive(0.0) # Stay stationary
            self.tf, self.tr = -1.1, -1.1 # Slow movement up
            if abs(self.tf - self.cf) < 0.05:
                self.change_state(State.APPROACHING)

        elif self.state == State.APPROACHING:
            self.tf, self.tr = -1.1, -1.1
            self.drive(0.60) # Fast approach
            if self.min_front_dist < 0.28 or self.pitch > 0.15:
                self.change_state(State.CLIMBING)
                
        elif self.state == State.CLIMBING:
            self.drive(0.55) # Fast climb
            if self.pitch > 0.12:
                self.tf, self.tr = -1.2, 0.8 # Hook & Lift
                self.was_pitching_up = True
            else:
                if self.was_pitching_up and self.pitch < 0.08:
                    self.change_state(State.LEVELING)
                else:
                    self.tf, self.tr = -0.6, -0.6

            if elapsed_stuck > 0.8 and self.pitch > 0.15:
                self.change_state(State.STUCK_RECOVERY)
                
            # STOPPING CONDITION
            if self.curr_x > 3.8 and abs(self.pitch) < 0.05:
                if self.flat_start_time is None: self.flat_start_time = now
                elif (now - self.flat_start_time).nanoseconds / 1e9 > 0.8:
                    self.change_state(State.FINISHED)
            else: self.flat_start_time = None

        elif self.state == State.LEVELING:
            self.tf, self.tr = 0.0, 0.0 # Neat reset
            self.drive(0.40)
            if abs(self.cf - 0.0) < 0.1 and abs(self.cr - 0.0) < 0.1:
                self.was_pitching_up = False
                self.change_state(State.CLIMBING)

        elif self.state == State.STUCK_RECOVERY:
            self.turbo = 0.45
            self.tf = -1.2 # Stay hooked
            self.tr = 0.0  # FLAT-OUT REAR as requested
            if elapsed_stuck > 5.0: self.change_state(State.CLIMBING)

        elif self.state == State.FINISHED:
            self.drive(0.0)
            self.tf, self.tr = 0.0, 0.0 # Level-out after stop
            self.get_logger().info("GOAL REACHED. PROJECT COMPLETE.", throttle_duration_sec=5.0)

def main():
    rclpy.init()
    node = AdvancedClimbing()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
