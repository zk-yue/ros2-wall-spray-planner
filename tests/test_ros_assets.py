"""Resolve the ROS 2 model using only files shipped in the source tree."""

import hashlib
from pathlib import Path
from xml.etree import ElementTree

import xacro
import xacro.substitution_args
import yaml

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "ros2_ws/src/wall_sim"
ASSETS = PACKAGE / "assets"


def test_robot_description(monkeypatch):
    def resolve(name):
        assert name == "wall_sim"
        return str(ASSETS)

    monkeypatch.setattr(xacro.substitution_args, "_eval_find", resolve)
    doc = xacro.process_file(str(ASSETS / "husky_ur3_gazebo/urdf/husky_ur3_gripper.urdf.xacro"))
    robot = ElementTree.fromstring(doc.toxml())
    links = {link.get("name") for link in robot.findall("link")}
    assert {"base_link", "ee_link", "livox_base"} <= links
    assert len(links) == len(robot.findall("joint")) + 1
    for joint in robot.findall("joint"):
        for end in ("parent", "child"):
            assert joint.find(end).get("link") in links

    avia = robot.find(".//plugin[@filename='libwall_livox.so']")
    assert avia.findtext("ros_topic") == "scan/livox"
    assert Path(avia.findtext("csv_file_name")) == ASSETS / "scan_mode/avia.csv"
    for mesh in robot.iter("mesh"):
        uri = mesh.get("filename")
        assert uri.startswith("package://wall_sim/")
        path = (ASSETS / uri.removeprefix("package://wall_sim/")).resolve()
        assert path.is_relative_to(ASSETS) and path.is_file()

    config = yaml.safe_load((PACKAGE / "config/controllers.yaml").read_text())
    joints = {j.get("name") for j in robot.findall("joint") if j.get("type") != "fixed"}
    base = config["husky_velocity_controller"]["ros__parameters"]
    controlled = base["left_wheel_names"] + base["right_wheel_names"]
    for group in ("arm_controller", "gripper_controller"):
        controlled.extend(config[group]["ros__parameters"]["joints"])
    assert len(controlled) == 14 and set(controlled) == joints


def test_scan_and_world_are_bundled():
    world = ElementTree.parse(ASSETS / "worlds/room_10_9_small.world")
    assert world.find("world") is not None
    table = (ASSETS / "scan_mode/avia.csv").read_bytes()
    assert len(table.splitlines()) == 960001
    semantic = ElementTree.parse(PACKAGE / "config/husky.srdf")
    assert len(semantic.findall("group_state[@name='front_view']/joint")) == 6


def test_original_room_scans():
    expected = {
        "data/room.pcd": "ec37d8e75a3d08f07dc29b63bbcb81867f7c3a91232d6f585be6262b7eb70be8",
        "data/room_1.pcd": "7de29aed976503f616ed726ddf73d279c4d5308ebf85b30065ac49275fc526c8",
        "wall_point_cloud/accumulated_cloud.pcd": "3c263c32623938eb213c0e8bb8901dbe12ad30915bbbb822927c3634e157ffb7",
    }
    for name, digest in expected.items():
        assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == digest
