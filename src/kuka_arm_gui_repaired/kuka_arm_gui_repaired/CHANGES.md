# Diagnosis and changes

Found by reading the source. The URDF, SRDF, kinematics.yaml and a live ROS system were not
available, so root causes involving MoveIt still need `live_check` to confirm them.

## Causes
| Symptom | Cause in 0.1.0 |
|---|---|
| IK error -31 (likely cause) | The request paired the *typed position* with the orientation of an *approximate* numerical solution (up to 2 mm / 0.015 rad off). A 5-DOF arm cannot reach a 6D pose that is slightly off its reachable set, and MoveIt's KDL tolerance is far tighter. The 1 mm rounding of loaded poses added to it. |
| Cartesian buttons stay disabled | Planning was enabled only by MoveIt IK success. |
| Stale plan could be executed | Changing the Cartesian target did not disable Execute; `_moveit_ik_solution = None` still passed the `hasattr` check; joint edits after IK changed what "Plan to Cartesian" planned; late replies were accepted. |
| STOP could miss a motion | Cancel before the goal was accepted did nothing. A fake "failed" result was emitted at once. |
| "context is invalid" on close (likely cause) | rclpy's signal handler shut the context down while the Qt timer kept polling; `rclpy.shutdown()` was then called again. |
| `use_sim_time` ignored | The parameter is already declared by rclpy, so the `True` default never applied under `ros2 run`. |
| GUI freezes | Numerical IK ran on the Qt thread. |
| No timeouts, overlapping requests | A lost reply left the GUI waiting; a second Plan could be sent while one was running. |

The FK math already handled joint origin rotation correctly. The URDF default joint axis (+X) is now applied.

## Changes
- `kinematics/solver.py`: full, position + tool axis, and position-only modes; repeatable random restarts; NaN rejection.
- `ros_bridge.py`: callbacks delivered on the Qt thread, request ids, timeouts, one motion at a time,
  cancel-on-accept, `/check_state_validity`, ordered one-time shutdown.
- `ui/main_window.py`: one function controls button state; five separate pipeline statuses; stale results
  discarded; constraint selector; FK comparison; log view. Layout and Home are otherwise kept.
- `validation.py` (new): joint limits and trajectory joints, limits, start and goal.
- `main.py`: Qt handles SIGINT/SIGTERM. `live_check.py` (new): read-only diagnostics.
- Config: state validity service, timeouts, restart count. Joint limits and Home unchanged.

## Behavior to know
- Planning is enabled by converged IK + collision-valid state + MoveIt FK agreement. MoveIt IK is shown
  separately and does not gate it, since the plan goal is the checked joint solution.
- "Plan joint-space motion to target" is **not** a straight-line Cartesian path. That would need
  `/compute_cartesian_path`, and on 5 DOF many straight lines with fixed orientation are infeasible.
  It was not added.
- Collision checking returns the first converged solution's validity; it does not search for another
  posture if that one collides.
- `/arm_controller/follow_joint_trajectory` is used through MoveIt, not called directly.

## Test results (Python 3.12, PySide6 6.10.2, no ROS)
18 passed: solver on a **synthetic** 5-DOF URDF, GUI state with a fake bridge, cancel/shutdown with
stubbed ROS. pyflakes clean; setuptools install succeeded; Cartesian tab rendered offscreen.

**Not run:** colcon build, real GUI launch, FK against MoveIt, MoveIt IK, planning, Gazebo execution,
cancellation and shutdown against live ROS, anything on Python 3.14.

## 0.2.1
- IK search: joints at a limit are frozen instead of clipped, stalled starts are abandoned early,
  and up to 150 starts run within a 6 s limit (was 12 starts). Fixes a false "IK failed" on a
  reachable position target.
- Changing the Cartesian target now clears the previous plan and execution statuses.
