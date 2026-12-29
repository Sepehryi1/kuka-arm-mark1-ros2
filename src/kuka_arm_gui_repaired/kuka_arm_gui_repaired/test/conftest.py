import os
import sys

import pytest
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from kuka_arm_gui_repaired.kinematics.solver import RobotKinematics  # noqa: E402

# Synthetic 5-DOF arm with rotated joint origins. NOT the KUKA MARK1 URDF.
_JOINTS = [("j1", "0 0 0.2", "0 0 0.3", "0 0 1"), ("j2", "0.05 0 0.15", "1.5708 0 0", "0 0 1"),
           ("j3", "0 0.35 0", "0 0 0.2", "0 0 1"), ("j4", "0.3 0 0", "-1.5708 0.1 0", "0 1 0"),
           ("j5", "0.1 0 0.05", "0 1.5708 0", "0 0 1")]


@pytest.fixture(scope="session")
def config():
    with open(os.path.join(ROOT, "kuka_arm_gui_repaired", "config", "robot_config.yaml")) as stream:
        return yaml.safe_load(stream)


@pytest.fixture
def kin(tmp_path, config):
    parent, text = "world", "<robot name='t'><link name='world'/>"
    for index, (name, xyz, rpy, axis) in enumerate(_JOINTS, 1):
        text += (f"<link name='Link{index}'/><joint name='{name}' type='revolute'>"
                 f"<parent link='{parent}'/><child link='Link{index}'/>"
                 f"<origin xyz='{xyz}' rpy='{rpy}'/><axis xyz='{axis}'/></joint>")
        parent = f"Link{index}"
    path = tmp_path / "arm.urdf"
    path.write_text(text + "</robot>")
    limits = {j["name"]: (j["lower"], j["upper"]) for j in config["joints"]}
    return RobotKinematics(path, list(limits), limits=limits)
