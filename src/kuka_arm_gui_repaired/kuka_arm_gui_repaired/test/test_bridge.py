"""Cancel and shutdown logic with stubbed ROS modules. Skipped where ROS exists."""
import importlib.util
import sys
from types import ModuleType
from unittest.mock import MagicMock

import pytest

if "rclpy" not in sys.modules and importlib.util.find_spec("rclpy"):
    pytest.skip("real ROS present; use the live tests", allow_module_level=True)

from PySide6.QtWidgets import QApplication

app = QApplication.instance() or QApplication([])
STUBS = ["rclpy", "rclpy.action", "rclpy.executors", "rclpy.node", "rclpy.parameter",
         "action_msgs", "action_msgs.msg", "geometry_msgs", "geometry_msgs.msg", "moveit_msgs",
         "moveit_msgs.action", "moveit_msgs.msg", "moveit_msgs.srv", "builtin_interfaces",
         "builtin_interfaces.msg", "sensor_msgs", "sensor_msgs.msg"]


@pytest.fixture
def bridge(config, monkeypatch):
    for name in STUBS:
        module = ModuleType(name)
        module.__getattr__ = lambda attr, m=module: m.__dict__.setdefault(attr, MagicMock(name=attr))
        monkeypatch.setitem(sys.modules, name, module)
    sys.modules["rclpy.executors"].ExternalShutdownException = type("E", (Exception,), {})
    monkeypatch.delitem(sys.modules, "kuka_arm_gui_repaired.ros_bridge", raising=False)
    ros_bridge = importlib.import_module("kuka_arm_gui_repaired.ros_bridge")
    return ros_bridge.RosBridge(config), sys.modules["rclpy"]


def accepted_future():
    future = MagicMock()
    future.result.return_value.accepted = True
    return future


def test_cancel_before_goal_is_accepted(bridge):
    b, _ = bridge
    b.move_client = MagicMock()
    b._send(b.move_client, object(), "plan", 5.0)
    motion = b._motion
    assert b.cancel_motion()
    future = accepted_future()
    b._goal_response(motion, future)
    future.result.return_value.cancel_goal_async.assert_called_once()
    motion.cancel_future.done.return_value = True
    b.shutdown()


def test_shutdown_is_idempotent_and_silences_callbacks(bridge):
    b, rclpy = bridge
    b.shutdown()
    b.shutdown()
    rclpy.try_shutdown.assert_called_once()
    assert b.check_connections() == {}
    seen = []
    b._post(seen.append, 1)
    app.processEvents()
    assert seen == []


def test_second_motion_is_rejected(bridge):
    b, _ = bridge
    results = []
    b.plan_result.connect(lambda *a: results.append(a))
    b.move_client = MagicMock()
    b._send(b.move_client, object(), "plan", 5.0)
    b._send(b.move_client, object(), "plan", 5.0)
    app.processEvents()
    assert results and "still active" in results[0][2]
    b._motion.responded = True
    b._motion.cancel_requested = True
    b.shutdown()
