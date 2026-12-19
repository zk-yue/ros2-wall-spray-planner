#!/usr/bin/env python3
"""Live checks. Request an OMPL plan only, never execute an arm trajectory."""

import argparse
import json
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetMotionPlan
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, JointState, LaserScan, NavSatFix, PointCloud2
from tf2_ros import Buffer, TransformListener


def validate(node, camera):
    def call(service, name, request):
        client = node.create_client(service, name)
        if not client.wait_for_service(timeout_sec=15):
            raise RuntimeError(f"service not found: {name}")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=20)
        if not future.done():
            raise RuntimeError(f"no response from {name}")
        return future.result()

    topics = {
        "/clock": Clock,
        "/joint_states": JointState,
        "/scan/livox": PointCloud2,
        "/husky_velocity_controller/odom": Odometry,
        "/scan": LaserScan,
        "/imu/data": Imu,
        "/navsat/fix": NavSatFix,
    }
    if camera:
        topics["/h_d435/image_raw"] = Image
        topics["/h_d435/depth/image_raw"] = Image
    latest = {}
    stamps = set()
    times = set()

    def receive(name, msg):
        if isinstance(msg, Image) and (not msg.width or not msg.height or not msg.data):
            return
        if isinstance(msg, PointCloud2) and (
            msg.header.frame_id != "livox_base" or not msg.width or not msg.data
        ):
            return
        if isinstance(msg, LaserScan) and not msg.ranges:
            return
        latest[name] = msg
        if name == "/scan/livox":
            stamps.add((msg.header.stamp.sec, msg.header.stamp.nanosec))
        if name == "/clock":
            times.add((msg.clock.sec, msg.clock.nanosec))

    tf = Buffer()
    listener = TransformListener(tf, node)
    for name, cls in topics.items():
        node.create_subscription(
            cls, name, lambda msg, key=name: receive(key, msg), qos_profile_sensor_data
        )
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.25)
        if (
            len(stamps) >= 5
            and len(times) >= 2
            and len(latest) == len(topics)
            and tf.can_transform("odom", "livox_base", rclpy.time.Time())
        ):
            break
    else:
        raise RuntimeError(
            f"missing {topics.keys() - latest.keys()}, {len(stamps)} clouds, {len(times)} clock ticks. Check TF odom -> livox_base"
        )
    listener.unregister()
    controllers = call(
        ListControllers, "/controller_manager/list_controllers", ListControllers.Request()
    )
    active = sorted(c.name for c in controllers.controller if c.state == "active")
    required = {
        "arm_controller",
        "joint_state_broadcaster",
        "gripper_controller",
        "husky_velocity_controller",
    }
    if not required.issubset(active):
        raise RuntimeError(f"inactive controllers: {required - set(active)}")
    joints = latest["/joint_states"]
    positions = dict(zip(joints.name, joints.position, strict=True))
    if len(positions) != 14:
        raise RuntimeError(f"Expected 14 joint positions, received {len(positions)}")
    arm = [
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ]
    request = GetMotionPlan.Request()
    plan = request.motion_plan_request
    plan.group_name = "ur3_manipulator"
    plan.allowed_planning_time = 5.0
    plan.workspace_parameters.header.frame_id = "base_link"
    plan.workspace_parameters.min_corner.x = plan.workspace_parameters.min_corner.y = -1.5
    plan.workspace_parameters.min_corner.z = -0.25
    plan.workspace_parameters.max_corner.x = plan.workspace_parameters.max_corner.y = 1.5
    plan.workspace_parameters.max_corner.z = 1.75
    plan.start_state.is_diff = True
    goal = Constraints()
    for name in arm:
        value = positions[name] - (0.2 if name == "wrist_3_joint" else 0.0)
        goal.joint_constraints.append(
            JointConstraint(
                joint_name=name,
                position=value,
                tolerance_above=0.01,
                tolerance_below=0.01,
                weight=1.0,
            )
        )
    plan.goal_constraints = [goal]
    response = call(GetMotionPlan, "/plan_kinematic_path", request).motion_plan_response
    trajectory = response.trajectory.joint_trajectory
    if response.error_code.val != MoveItErrorCodes.SUCCESS or len(trajectory.points) < 2:
        raise RuntimeError(f"MoveIt planning failed: {response.error_code.val}")
    report = {
        "controllers": active,
        "joint_count": len(positions),
        "topics": sorted(latest),
        "livox_frames": len(stamps),
        "last_cloud_points": latest["/scan/livox"].width,
        "lidar_frame": latest["/scan/livox"].header.frame_id,
        "tf": "odom -> livox_base",
        "moveit_plan_points": len(trajectory.points),
        "arm_execution": False,
    }
    if camera:
        report["images"] = {
            topic: [msg.width, msg.height, msg.encoding]
            for topic, msg in latest.items()
            if isinstance(msg, Image)
        }
    print(json.dumps(report, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", action="store_true")
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = rclpy.create_node("verify_wall_sim")
    try:
        validate(node, args.camera)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
