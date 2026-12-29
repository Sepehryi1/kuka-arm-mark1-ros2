"""ROS 2 bridge.

The executor spins in its own thread. Every ROS callback is re-posted to the Qt
thread through ``_deliver``, so bridge state and widgets are only touched there.
Every request carries an id and ends in exactly one result signal (or none, if
the bridge is shutting down).
"""
import itertools
import threading
import time
from typing import Any, Callable, Mapping, Optional

from PySide6.QtCore import QObject, Qt, QTimer, Signal
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints, JointConstraint, MotionPlanRequest, MoveItErrorCodes,
    PlanningOptions, PositionIKRequest, RobotState,
)
from moveit_msgs.srv import GetPositionFK, GetPositionIK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState

_ERROR_NAMES = {
    -1: "PLANNING_FAILED", -2: "INVALID_MOTION_PLAN", -4: "CONTROL_FAILED",
    -6: "TIMED_OUT", -7: "PREEMPTED", -10: "START_STATE_IN_COLLISION",
    -12: "GOAL_IN_COLLISION", -15: "INVALID_GROUP_NAME",
    -18: "INVALID_LINK_NAME", -21: "FRAME_TRANSFORM_FAILURE",
    -23: "ROBOT_STATE_STALE", -31: "NO_IK_SOLUTION",
}


def error_text(code: int) -> str:
    return f"{_ERROR_NAMES.get(code, 'error')} ({code})"


class _Motion:
    """One planning or execution goal."""

    def __init__(self, request_id: int, kind: str) -> None:
        self.id = request_id
        self.kind = kind
        self.handle: Any = None
        self.responded = False
        self.cancel_requested = False
        self.cancel_future: Any = None
        self.timer: Optional[QTimer] = None
        self.lock = threading.Lock()

    def cancel(self) -> None:
        """Cancel now, or as soon as the server has accepted the goal."""
        with self.lock:
            self.cancel_requested = True
            if self.handle is not None and self.cancel_future is None:
                self.cancel_future = self.handle.cancel_goal_async()


class RosBridge(QObject):
    joint_state = Signal(dict)
    status = Signal(str)
    plan_result = Signal(int, bool, str, object)      # id, ok, message, (names, points)
    execution_result = Signal(int, str, str)          # id, succeeded|canceled|failed, message
    validity_result = Signal(int, bool, str)
    ik_result = Signal(int, bool, object, str)
    fk_result = Signal(int, bool, object, str)
    _deliver = Signal(object)

    def __init__(self, config: Mapping[str, Any]) -> None:
        super().__init__()
        self.config = config
        robot = config["robot"]
        self.timeouts = config.get("timeouts", {})
        self._ids = itertools.count(1)
        self._closing = False
        self._closed = False
        self._motion: Optional[_Motion] = None
        self._plan: Any = None  # (trajectory, start_state)
        self._pending: dict[int, tuple[Any, Any, QTimer]] = {}
        self._joint_values: dict[str, float] = {}
        self._joint_time = 0.0
        self._deliver.connect(self._run, Qt.QueuedConnection)

        self.node = Node("kuka_arm_gui", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, bool(robot.get("use_sim_time", True)))])
        self._sub = self.node.create_subscription(
            JointState, robot["joint_state_topic"], self._joint_cb, 20)
        self.move_client = ActionClient(self.node, MoveGroup, robot["move_group_action"])
        self.execute_client = ActionClient(
            self.node, ExecuteTrajectory, robot["execute_trajectory_action"])
        self.ik_client = self.node.create_client(GetPositionIK, robot["compute_ik_service"])
        self.fk_client = self.node.create_client(GetPositionFK, robot["compute_fk_service"])
        self.validity_client = self.node.create_client(
            GetStateValidity, robot.get("state_validity_service", "/check_state_validity"))
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    # ----- threading -------------------------------------------------------
    def _spin(self) -> None:
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass
        except Exception as exc:  # report once; never loop on a dead context
            if not self._closing and rclpy.ok():
                self._post(self.status.emit, f"ROS executor stopped: {exc}")

    def _post(self, function: Callable, *args: Any) -> None:
        if not self._closing:
            self._deliver.emit(lambda: function(*args))

    def _run(self, call: Callable) -> None:
        if not self._closing:
            call()

    def _timer(self, seconds: float, callback: Callable[[], None]) -> QTimer:
        timer = QTimer(self)
        timer.setSingleShot(True)
        timer.timeout.connect(callback)
        timer.start(int(seconds * 1000))
        return timer

    # ----- state -----------------------------------------------------------
    def _joint_cb(self, msg: JointState) -> None:
        self._post(self._store_joints, dict(zip(msg.name, msg.position)))

    def _store_joints(self, values: dict) -> None:
        names = [j["name"] for j in self.config["joints"]]
        self._joint_values.update(values)
        if all(n in values for n in names):
            self._joint_time = time.monotonic()
        if all(n in self._joint_values for n in names):
            self.joint_state.emit({n: float(self._joint_values[n]) for n in names})

    def check_connections(self) -> dict[str, bool]:
        if self._closing or not rclpy.ok():
            return {}
        try:
            max_age = float(self.timeouts.get("joint_state_stale", 2.0))
            return {
                "joint_states": bool(self._joint_time) and time.monotonic() - self._joint_time < max_age,
                "move_action": self.move_client.server_is_ready(),
                "execute_action": self.execute_client.server_is_ready(),
                "ik_service": self.ik_client.service_is_ready(),
                "fk_service": self.fk_client.service_is_ready(),
                "validity_service": self.validity_client.service_is_ready(),
            }
        except Exception:
            return {}

    def joint_publisher_count(self) -> int:
        if self._closing or not rclpy.ok():
            return 0
        return self.node.count_publishers(self.config["robot"]["joint_state_topic"])

    # ----- services --------------------------------------------------------
    def _call(self, client: Any, request: Any, handler: Callable[[int, Any, str], None]) -> int:
        request_id = next(self._ids)
        name = client.srv_name
        if self._closing or not client.service_is_ready():
            self._post(handler, request_id, None, f"Service {name} is not available")
            return request_id
        future = client.call_async(request)
        limit = float(self.timeouts.get("service", 5.0))
        timer = self._timer(limit, lambda: self._service_timeout(request_id, handler, name))
        self._pending[request_id] = (client, future, timer)
        future.add_done_callback(lambda f: self._post(self._service_done, request_id, f, handler))
        return request_id

    def _service_done(self, request_id: int, future: Any, handler: Callable) -> None:
        entry = self._pending.pop(request_id, None)
        if entry is None:
            return  # already timed out
        entry[2].stop()
        try:
            handler(request_id, future.result(), "")
        except Exception as exc:
            handler(request_id, None, f"Service call failed: {exc}")

    def _service_timeout(self, request_id: int, handler: Callable, name: str) -> None:
        entry = self._pending.pop(request_id, None)
        if entry is None or self._closing:
            return
        entry[0].remove_pending_request(entry[1])
        handler(request_id, None, f"Service {name} timed out")

    def _robot_state(self, joints: Mapping[str, float]) -> RobotState:
        state = RobotState()
        state.joint_state.name = [j["name"] for j in self.config["joints"]]
        state.joint_state.position = [float(joints[n]) for n in state.joint_state.name]
        state.is_diff = True
        return state

    def check_validity(self, joints: Mapping[str, float]) -> int:
        request = GetStateValidity.Request()
        request.group_name = self.config["robot"]["move_group"]
        request.robot_state = self._robot_state(joints)

        def done(request_id: int, response: Any, error: str) -> None:
            if response is None:
                self.validity_result.emit(request_id, False, error)
            elif response.valid:
                self.validity_result.emit(request_id, True, "No collision or constraint violation")
            else:
                pairs = ", ".join(f"{c.contact_body_1}/{c.contact_body_2}" for c in response.contacts[:4])
                self.validity_result.emit(request_id, False, f"State is invalid: {pairs or 'no contact detail'}")
        return self._call(self.validity_client, request, done)

    def compute_ik(self, position: Any, quaternion: Any, seed: Mapping[str, float]) -> int:
        """The pose should be the exact FK pose of ``seed``; a 5-DOF arm cannot
        satisfy a pose that is even slightly off its reachable set."""
        ik = PositionIKRequest()
        ik.group_name = self.config["robot"]["move_group"]
        ik.ik_link_name = self.config["robot"]["end_effector_link"]
        ik.pose_stamped = PoseStamped()
        ik.pose_stamped.header.frame_id = self.config["robot"]["base_frame"]  # stamp 0 = latest
        p, o = ik.pose_stamped.pose.position, ik.pose_stamped.pose.orientation
        p.x, p.y, p.z = (float(v) for v in position)
        o.x, o.y, o.z, o.w = (float(v) for v in quaternion)
        ik.robot_state = self._robot_state(seed)
        ik.avoid_collisions = True
        seconds = float(self.timeouts.get("ik_solver", 1.0))
        ik.timeout = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
        request = GetPositionIK.Request()
        request.ik_request = ik

        def done(request_id: int, response: Any, error: str) -> None:
            if response is None:
                self.ik_result.emit(request_id, False, {}, error)
            elif response.error_code.val != MoveItErrorCodes.SUCCESS:
                self.ik_result.emit(request_id, False, {}, error_text(response.error_code.val))
            else:
                js = response.solution.joint_state
                self.ik_result.emit(request_id, True, dict(zip(js.name, js.position)), "Solution found")
        return self._call(self.ik_client, request, done)

    def compute_fk(self, joints: Mapping[str, float]) -> int:
        request = GetPositionFK.Request()
        request.header.frame_id = self.config["robot"]["base_frame"]
        request.fk_link_names = [self.config["robot"]["end_effector_link"]]
        request.robot_state = self._robot_state(joints)

        def done(request_id: int, response: Any, error: str) -> None:
            if response is None:
                self.fk_result.emit(request_id, False, {}, error)
            elif response.error_code.val != MoveItErrorCodes.SUCCESS or not response.pose_stamped:
                self.fk_result.emit(request_id, False, {}, error_text(response.error_code.val))
            else:
                p = response.pose_stamped[0].pose
                self.fk_result.emit(request_id, True, {
                    "position": (p.position.x, p.position.y, p.position.z),
                    "quaternion": (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
                }, "MoveIt FK completed")
        return self._call(self.fk_client, request, done)

    # ----- actions ---------------------------------------------------------
    def plan_joint_goal(self, joints: Mapping[str, float], velocity: float, acceleration: float) -> int:
        motion_cfg = self.config["motion"]
        request = MotionPlanRequest()
        request.group_name = self.config["robot"]["move_group"]
        request.pipeline_id = motion_cfg.get("pipeline_id", "ompl")
        request.planner_id = motion_cfg.get("planner_id", "")
        request.allowed_planning_time = float(motion_cfg.get("planning_time", 5.0))
        request.num_planning_attempts = int(motion_cfg.get("planning_attempts", 5))
        request.max_velocity_scaling_factor = max(0.01, min(float(velocity), 1.0))
        request.max_acceleration_scaling_factor = max(0.01, min(float(acceleration), 1.0))
        request.start_state.is_diff = True
        constraints = Constraints()
        for item in self.config["joints"]:
            jc = JointConstraint()
            jc.joint_name = item["name"]
            jc.position = float(joints[item["name"]])
            jc.tolerance_above = jc.tolerance_below = 0.001
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        request.goal_constraints = [constraints]
        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        self._plan = None
        limit = request.allowed_planning_time + float(self.timeouts.get("planning_margin", 10.0))
        return self._send(self.move_client, goal, "plan", limit)

    def execute_plan(self) -> int:
        if self._plan is None:
            request_id = next(self._ids)
            self._post(self.execution_result.emit, request_id, "failed", "There is no valid planned trajectory")
            return request_id
        trajectory, _start = self._plan
        self._plan = None  # a plan is executed at most once
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        last = trajectory.joint_trajectory.points[-1].time_from_start
        duration = last.sec + last.nanosec * 1e-9
        # Generous factor: simulation time can run well below real time.
        return self._send(self.execute_client, goal, "execute", 3.0 * duration + 20.0)

    def _send(self, client: Any, goal: Any, kind: str, limit: float) -> int:
        motion = _Motion(next(self._ids), kind)
        if self._closing or self._motion is not None:
            self._post(self._report_failure, motion, "Another motion request is still active")
            return motion.id
        if not client.server_is_ready():
            self._post(self._report_failure, motion, f"MoveIt {kind} action server is not available")
            return motion.id
        self._motion = motion
        kwargs = {}
        if kind == "execute":
            kwargs["feedback_callback"] = lambda msg: self._post(
                self.status.emit, f"Executing: {msg.feedback.state}")
        future = client.send_goal_async(goal, **kwargs)
        motion.timer = self._timer(limit, lambda: self._motion_timeout(motion))
        future.add_done_callback(lambda f: self._goal_response(motion, f))
        return motion.id

    def _goal_response(self, motion: _Motion, future: Any) -> None:
        """Runs in the executor thread so that cancel works even during shutdown."""
        try:
            handle = future.result()
            if handle.accepted:
                with motion.lock:
                    motion.handle = handle
                if motion.cancel_requested:
                    motion.cancel()
                handle.get_result_async().add_done_callback(
                    lambda f: self._post(self._motion_done, motion, f))
            else:
                self._post(self._finish_failed, motion, "MoveIt rejected the goal")
        except Exception as exc:
            self._post(self._finish_failed, motion, f"Goal request failed: {exc}")
        finally:
            motion.responded = True

    def _finish(self, motion: _Motion) -> bool:
        if self._motion is not motion:
            return False
        self._motion = None
        if motion.timer is not None:
            motion.timer.stop()
        return True

    def _report_failure(self, motion: _Motion, message: str) -> None:
        if motion.kind == "plan":
            self.plan_result.emit(motion.id, False, message, None)
        else:
            self.execution_result.emit(motion.id, "failed", message)

    def _finish_failed(self, motion: _Motion, message: str) -> None:
        if self._finish(motion):
            self._report_failure(motion, message)

    def _motion_timeout(self, motion: _Motion) -> None:
        if not self._closing:
            motion.cancel()
            self._finish_failed(motion, f"{motion.kind} timed out; cancel requested. Check the robot.")

    def _motion_done(self, motion: _Motion, future: Any) -> None:
        if not self._finish(motion):
            return
        try:
            wrapped = future.result()
            result, code = wrapped.result, wrapped.result.error_code.val
            if wrapped.status == GoalStatus.STATUS_CANCELED or (motion.cancel_requested and motion.kind == "plan"):
                if motion.kind == "plan":
                    self.plan_result.emit(motion.id, False, "Planning canceled", None)
                else:
                    self.execution_result.emit(motion.id, "canceled", "Execution canceled by MoveIt")
            elif code != MoveItErrorCodes.SUCCESS:
                self._report_failure(motion, f"MoveIt {motion.kind} failed: {error_text(code)}")
            elif motion.kind == "execute":
                note = " (it finished before the cancel took effect)" if motion.cancel_requested else ""
                self.execution_result.emit(motion.id, "succeeded", "Trajectory execution completed" + note)
            else:
                trajectory = result.planned_trajectory.joint_trajectory
                if not trajectory.points:
                    self._report_failure(motion, "MoveIt returned an empty trajectory")
                    return
                self._plan = (result.planned_trajectory, result.trajectory_start)
                data = (list(trajectory.joint_names), [list(p.positions) for p in trajectory.points])
                self.plan_result.emit(motion.id, True, f"Plan successful: {len(trajectory.points)} points", data)
        except Exception as exc:
            self._report_failure(motion, f"Could not read {motion.kind} result: {exc}")

    def discard_plan(self) -> None:
        self._plan = None

    def cancel_motion(self) -> bool:
        """Request cancellation. The outcome arrives through the result signal."""
        self._plan = None
        if self._motion is None:
            return False
        motion = self._motion
        motion.cancel()
        if motion.cancel_future is not None:
            motion.cancel_future.add_done_callback(lambda f: self._post(self._cancel_response, f))
        return True

    def _cancel_response(self, future: Any) -> None:
        try:
            if not future.result().goals_canceling:
                self.status.emit("Cancel was NOT accepted. The robot may still be moving.")
        except Exception as exc:
            self.status.emit(f"Cancel failed: {exc}")

    # ----- shutdown --------------------------------------------------------
    def shutdown(self) -> None:
        """Idempotent. Order: stop callbacks, cancel, executor, node, context."""
        if self._closed:
            return
        self._closed = self._closing = True
        for client, future, timer in list(self._pending.values()):
            timer.stop()
            self._quietly(lambda: client.remove_pending_request(future))
        self._pending.clear()
        motion, self._motion = self._motion, None
        if motion is not None:
            if motion.timer is not None:
                motion.timer.stop()
            self._quietly(motion.cancel)
            deadline = time.monotonic() + 1.0  # executor is still spinning
            while time.monotonic() < deadline and self._thread.is_alive():
                if motion.responded and (motion.cancel_future is None or motion.cancel_future.done()):
                    break
                time.sleep(0.02)
        self._quietly(lambda: self.executor.shutdown(timeout_sec=2.0))
        self._thread.join(timeout=2.0)
        self._quietly(self.move_client.destroy)
        self._quietly(self.execute_client.destroy)
        self._quietly(self.node.destroy_node)
        self._quietly(rclpy.try_shutdown)

    @staticmethod
    def _quietly(function: Callable[[], Any]) -> None:
        try:
            function()
        except Exception:
            pass
