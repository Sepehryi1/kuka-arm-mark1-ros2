"""Window state machine against a fake bridge (no ROS)."""
import itertools
import time

import pytest
from PySide6.QtCore import QObject, Signal
from PySide6.QtWidgets import QApplication

from kuka_arm_gui_repaired.ui.main_window import MainWindow

app = QApplication.instance() or QApplication([])


class FakeBridge(QObject):
    joint_state = Signal(dict)
    status = Signal(str)
    plan_result = Signal(int, bool, str, object)
    execution_result = Signal(int, str, str)
    validity_result = Signal(int, bool, str)
    ik_result = Signal(int, bool, object, str)
    fk_result = Signal(int, bool, object, str)

    def __init__(self):
        super().__init__()
        self.ids = itertools.count(1)
        self.calls = {}

    def _record(self, name, *args):
        request_id = next(self.ids)
        self.calls[name] = (request_id, args)
        return request_id

    def check_connections(self):
        return dict.fromkeys(["joint_states", "move_action", "execute_action",
                              "ik_service", "fk_service", "validity_service"], True)

    def joint_publisher_count(self): return 1
    def check_validity(self, q): return self._record("validity", q)
    def compute_fk(self, q): return self._record("fk", q)
    def compute_ik(self, *a): return self._record("ik", *a)
    def plan_joint_goal(self, q, v, a): return self._record("plan", dict(q))
    def execute_plan(self): return self._record("execute")
    def discard_plan(self): pass
    def cancel_motion(self): return "execute" in self.calls


Q = {"j1": 0.4, "j2": -0.6, "j3": -1.2, "j4": 0.5, "j5": 0.3}


@pytest.fixture
def ui(config, kin):
    bridge = FakeBridge()
    window = MainWindow(config, bridge, kin)
    window._poll_connections()
    bridge.joint_state.emit(Q)
    yield window, bridge
    window.shutdown()


def solve(window, bridge):
    window._load_cartesian_current()
    window._solve_cartesian()
    deadline = time.time() + 10
    while window.solving and time.time() < deadline:
        app.processEvents()
        time.sleep(0.01)
    assert window.cart, window.stage["numerical"].text()


def answer_checks(window, bridge, valid=True, moveit=True):
    pose = window.cart["pose"]
    bridge.validity_result.emit(bridge.calls["validity"][0], valid, "ok" if valid else "collision")
    bridge.fk_result.emit(bridge.calls["fk"][0], True, pose, "")
    bridge.ik_result.emit(bridge.calls["ik"][0], moveit, window.cart["joints"], "NO_IK_SOLUTION (-31)")


def plan_ok(window, bridge):
    request_id, (goal,) = bridge.calls["plan"]
    names = list(Q)
    data = (names, [[window.current[n] for n in names], [goal[n] for n in names]])
    bridge.plan_result.emit(request_id, True, "Plan successful", data)


def test_numerical_success_alone_enables_nothing(ui):
    window, bridge = ui
    solve(window, bridge)
    assert not window.cart_plan.isEnabled() and not window.cart_execute.isEnabled()


def test_cartesian_pipeline_enables_plan_then_execute(ui):
    window, bridge = ui
    solve(window, bridge)
    answer_checks(window, bridge)
    assert window.cart_plan.isEnabled() and not window.cart_execute.isEnabled()
    window._plan_cartesian()
    assert not window.cart_plan.isEnabled()
    plan_ok(window, bridge)
    assert window.cart_execute.isEnabled() and not window.execute_button.isEnabled()
    window._execute()
    assert not window.cart_execute.isEnabled()
    bridge.execution_result.emit(bridge.calls["execute"][0], "succeeded", "done")
    assert window.activity == "idle" and window.plan_button.isEnabled()


def test_collision_blocks_planning(ui):
    window, bridge = ui
    solve(window, bridge)
    answer_checks(window, bridge, valid=False)
    assert not window.cart_plan.isEnabled()


def test_moveit_ik_failure_is_reported_separately(ui):
    window, bridge = ui
    solve(window, bridge)
    answer_checks(window, bridge, moveit=False)
    assert "FAILED" in window.stage["moveit"].text() and window.cart_plan.isEnabled()


def test_target_change_discards_solution_plan_and_late_replies(ui):
    window, bridge = ui
    solve(window, bridge)
    answer_checks(window, bridge)
    window._plan_cartesian()
    plan_ok(window, bridge)
    stale = bridge.calls["validity"][0]
    window.cart_fields["x"].setValue(window.cart_fields["x"].value() + 0.01)
    bridge.validity_result.emit(stale, True, "late")
    assert window.cart is None and window.plan is None
    assert not window.cart_plan.isEnabled() and not window.cart_execute.isEnabled()


def test_bad_trajectory_and_moved_robot_block_execution(ui):
    window, bridge = ui
    window.joint_spins["j1"].setValue(1.0)
    window._plan_joint_target()
    bridge.plan_result.emit(bridge.calls["plan"][0], True, "ok", (list(Q), [[0.0] * 5]))
    assert not window.execute_button.isEnabled()
    window._plan_joint_target()
    plan_ok(window, bridge)
    assert window.execute_button.isEnabled()
    bridge.joint_state.emit(dict(Q, j1=0.9))
    assert not window.execute_button.isEnabled()


def test_sequence_runs_and_stops_on_cancel(ui):
    window, bridge = ui
    window._add_waypoint()
    window._add_waypoint()
    window._run_sequence()
    plan_ok(window, bridge)
    bridge.execution_result.emit(bridge.calls["execute"][0], "succeeded", "done")
    assert window.sequence_index == 1 and window.activity == "planning"
    plan_ok(window, bridge)
    window._stop()
    bridge.execution_result.emit(bridge.calls["execute"][0], "canceled", "canceled")
    assert not window.sequence_active and window.activity == "idle"


def test_new_target_clears_previous_motion_statuses(ui):
    window, bridge = ui
    window.stage["planning"].setText("Plan successful")
    window.stage["execution"].setText("SUCCEEDED")
    window.cart_fields["x"].setValue(0.3)
    assert window.stage["planning"].text() == window.stage["execution"].text() == "—"
