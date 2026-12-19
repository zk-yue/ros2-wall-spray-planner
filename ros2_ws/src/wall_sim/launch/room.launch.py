"""ROS 2 Humble bringup for the repository's Husky, UR3, Avia and room."""

import os
from pathlib import Path
from xml.etree import ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SHARE = Path(get_package_share_directory("wall_sim"))


def robot_description(camera, semantic):
    """Keep the original links and inertias, replacing only ROS-specific interfaces."""
    model = SHARE / "husky_ur3_gazebo/urdf/husky_ur3_gripper.urdf.xacro"
    robot = ET.fromstring(xacro.process_file(str(model)).toxml())
    # Gazebo Classic resolves absolute mesh URIs, RViz supports file:// too.
    for mesh in robot.iter("mesh"):
        mesh.set("filename", mesh.get("filename").replace("package://wall_sim", SHARE.as_uri()))
    if not camera:
        robot.remove(robot.find("gazebo[@reference='h_camera_link']"))
    for kind, link, rate, topic in [
        ("imu", "imu_link", 50, "imu/data"),
        ("gps", "base_link", 40, "navsat/fix"),
    ]:
        robot.append(
            ET.fromstring(f"""<gazebo reference="{link}"><sensor name="{kind}" type="{kind}">
            <always_on>true</always_on><update_rate>{rate}</update_rate>
            <plugin name="{kind}_sensor" filename="libgazebo_ros_{kind}_sensor.so">
            <ros><remapping>~/out:={topic}</remapping></ros><frame_name>{link}</frame_name>
            </plugin></sensor></gazebo>""")
        )

    imu = ET.SubElement(robot.find(".//sensor[@name='imu']"), "imu")
    for measurement in ["angular_velocity", "linear_acceleration"]:
        axes = ET.SubElement(imu, measurement)
        for axis in "xyz":
            noise = ET.SubElement(ET.SubElement(axes, axis), "noise", type="gaussian")
            ET.SubElement(noise, "stddev").text = "0.005"
    gps = ET.SubElement(robot.find(".//sensor[@name='gps']"), "gps")
    for measurement in ["position_sensing", "velocity_sensing"]:
        axes = ET.SubElement(gps, measurement)
        for axis in ["horizontal", "vertical"]:
            noise = ET.SubElement(ET.SubElement(axes, axis), "noise", type="gaussian")
            ET.SubElement(noise, "stddev").text = "0.0001"

    initial = {
        j.get("name"): j.get("value")
        for j in semantic.findall("group_state[@name='front_view']/joint")
    }
    system = ET.SubElement(robot, "ros2_control", name="HuskyUR3", type="system")
    ET.SubElement(
        ET.SubElement(system, "hardware"), "plugin"
    ).text = "gazebo_ros2_control/GazeboSystem"
    for joint in robot.findall("joint"):
        if joint.get("type") == "fixed":
            continue
        name = joint.get("name")
        interface = "velocity" if name.endswith("_wheel") else "position"
        item = ET.SubElement(system, "joint", name=name)
        ET.SubElement(item, "command_interface", name=interface)
        state = ET.SubElement(item, "state_interface", name="position")
        ET.SubElement(state, "param", name="initial_value").text = initial.get(name, "0.0")
        ET.SubElement(item, "state_interface", name="velocity")
    control = ET.SubElement(
        ET.SubElement(robot, "gazebo"),
        "plugin",
        name="gazebo_ros2_control",
        filename="libgazebo_ros2_control.so",
    )
    ET.SubElement(control, "parameters").text = str(SHARE / "config/controllers.yaml")
    return ET.tostring(robot, encoding="unicode")


def launch_nodes(context):
    semantic = ET.parse(SHARE / "config/husky.srdf").getroot()
    # The UR3 mount already has a fixed URDF joint to the mobile base.
    for joint in semantic.findall("virtual_joint"):
        semantic.remove(joint)
    description = robot_description(
        IfCondition(LaunchConfiguration("camera")).evaluate(context), semantic
    )
    common = {
        "robot_description": ParameterValue(description, value_type=str),
        "use_sim_time": True,
    }
    joints = yaml.safe_load((SHARE / "config/controllers.yaml").read_text())["arm_controller"][
        "ros__parameters"
    ]["joints"]
    planning = {
        "robot_description_semantic": ParameterValue(
            ET.tostring(semantic, encoding="unicode"), value_type=str
        ),
        "robot_description_kinematics": {
            "ur3_manipulator": {
                "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
                "kinematics_solver_timeout": 0.05,
            }
        },
        "robot_description_planning": {
            "joint_limits": {
                name: {"has_acceleration_limits": True, "max_acceleration": 1.0} for name in joints
            }
        },
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
            "request_adapters": "default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision",
            "ur3_manipulator": {"planner_configs": ["RRTConnect"]},
            "planner_configs": {"RRTConnect": {"type": "geometric::RRTConnect"}},
        },
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {
            "controller_names": ["arm_controller"],
            "arm_controller": {
                "type": "FollowJointTrajectory",
                "action_ns": "follow_joint_trajectory",
                "default": True,
                "joints": joints,
            },
        },
        "octomap_resolution": 0.05,
        "sensors": ["avia"],
        "avia": {
            "sensor_plugin": "occupancy_map_monitor/PointCloudOctomapUpdater",
            "point_cloud_topic": "/scan/livox",
            "max_range": 6.0,
            "point_subsample": 4,
            "padding_offset": 0.02,
            "padding_scale": 1.0,
            "max_update_rate": 1.0,
            "filtered_cloud_topic": "/scan/filtered",
        },
        "publish_robot_description_semantic": True,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }
    env = {
        "GAZEBO_PLUGIN_PATH": str(SHARE.parents[1] / "lib")
        + ":"
        + os.getenv("GAZEBO_PLUGIN_PATH", ""),
        "GAZEBO_MODEL_DATABASE_URI": "",
    }
    return [
        Node(
            package="wall_sim",
            executable="motion",
            parameters=[{"use_sim_time": True}],
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                "gzserver",
                "--verbose",
                str(SHARE / "worlds/room_10_9_small.world"),
                "-s",
                "libgazebo_ros_init.so",
                "-s",
                "libgazebo_ros_factory.so",
            ],
            additional_env=env,
            output="screen",
            on_exit=Shutdown(),
        ),
        ExecuteProcess(
            cmd=["gzclient"],
            additional_env=env,
            output="screen",
            condition=IfCondition(LaunchConfiguration("gui")),
        ),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher", parameters=[common]
        ),
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            arguments=[
                "-entity",
                "husky",
                "-topic",
                "robot_description",
                "-timeout",
                "60",
                "-x",
                "1.7",
                "-z",
                "0.14",
                "-Y",
                "3.14159265",
            ],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "husky_velocity_controller",
                "arm_controller",
                "gripper_controller",
                "--controller-manager-timeout",
                "90",
            ],
            output="screen",
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            parameters=[common, planning],
            # Keep the Humble controller plugin loaded until rclcpp destroys its callbacks.
            additional_env={"LD_PRELOAD": "libmoveit_simple_controller_manager.so"},
            condition=IfCondition(LaunchConfiguration("moveit")),
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(SHARE / "config/wall.rviz")],
            parameters=[common, planning],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("moveit", default_value="true"),
            DeclareLaunchArgument("camera", default_value="true"),
            OpaqueFunction(function=launch_nodes),
        ]
    )
