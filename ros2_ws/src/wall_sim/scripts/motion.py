#!/usr/bin/env python3
"""Odometer feedback for relative moves and a single-angle gripper in Gazebo."""

import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64, Float64MultiArray
from wall_sim.srv import RobotMoveServerOrder


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def segments(mode, value):
    if mode == "yaw":
        return [("yaw", wrap(value))]
    if mode == "x" or value == 0:
        return [("x", value)]
    # Husky cannot strafe. Turn, reverse diagonally, restore heading and advance.
    turn = -math.copysign(math.pi / 4, value)
    return [("yaw", turn), ("x", -abs(value) * math.sqrt(2)), ("yaw", -turn), ("x", abs(value))]


class Motion(Node):
    def __init__(self):
        super().__init__("wall_motion")
        self.pose = None
        self.busy = threading.Lock()
        self.velocity = self.create_publisher(
            Twist, "/husky_velocity_controller/cmd_vel_unstamped", 1
        )
        self.grip = self.create_publisher(Float64MultiArray, "/gripper_controller/commands", 1)
        self.create_subscription(
            Odometry, "/husky_velocity_controller/odom", self.update, qos_profile_sensor_data
        )
        self.create_subscription(Float64, "/rh_p12_rn_position/command", self.gripper, 1)
        self.create_service(
            RobotMoveServerOrder,
            "/relative_move",
            self.move,
            callback_group=ReentrantCallbackGroup(),
        )

    def update(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        self.pose = (p.x, p.y, yaw, time.monotonic())

    def gripper(self, msg):
        if math.isfinite(msg.data):
            a = min(1.05, max(0.0, msg.data))
            self.grip.publish(Float64MultiArray(data=[a, a / 1.1, a, a / 1.1]))

    def segment(self, mode, target):
        if self.pose is None:
            return False
        x0, y0, yaw0, _ = self.pose
        limit = 0.7 if mode == "yaw" else 0.3
        deadline = time.monotonic() + 20 + 5 * abs(target) / limit
        while rclpy.ok() and time.monotonic() < deadline:
            x, y, yaw, received = self.pose
            if time.monotonic() - received > 1.0 or not all(map(math.isfinite, (x, y, yaw))):
                return False
            error = (
                wrap(target - (yaw - yaw0))
                if mode == "yaw"
                else target - ((x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0))
            )
            if abs(error) < (0.003 if mode == "yaw" else 0.001):
                self.velocity.publish(Twist())
                return True
            minimum = 0.03 if mode == "yaw" else 0.008
            speed = math.copysign(min(limit, max(minimum, 3 * abs(error))), error)
            cmd = Twist()
            if mode == "yaw":
                cmd.angular.z = speed
            else:
                cmd.linear.x = speed
            self.velocity.publish(cmd)
            time.sleep(0.025)
        return False

    def move(self, request, response):
        response.result = "fail"
        if request.mode not in {"x", "y", "yaw"} or not math.isfinite(request.value):
            return response
        if not self.busy.acquire(blocking=False):
            return response
        try:
            if all(self.segment(*step) for step in segments(request.mode, request.value)):
                response.result = "success"
        finally:
            if rclpy.ok():
                self.velocity.publish(Twist())
            self.busy.release()
        return response


def main():
    rclpy.init()
    node = Motion()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
