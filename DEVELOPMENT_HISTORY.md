# Development history

Status words: **Confirmed** (seen on the running system), **Offline** (tested without ROS), **Open**.
"Likely" marks a cause inferred from code and not separately reproduced.

## Mark 1: simulation

| Problem | Cause | Fix | Status |
|---|---|---|---|
| Model not displayed correctly in Gazebo | Gazebo could not find the model resources | Set `GZ_SIM_RESOURCE_PATH` in the launch file | Confirmed |

## Mark 2: RViz and ROS 2 control

| Problem | Cause | Fix | Status |
|---|---|---|---|
| MoveIt and Gazebo out of step | MoveIt nodes used system time, Gazebo used simulation time | `SetParameter(name="use_sim_time", value=True)` | Confirmed |
| `ros2 control` command not found | CLI extension not available | Call `/controller_manager/list_controllers` directly; both controllers were active | Confirmed |
| `/joint_states` showed 0 publishers once | Unknown; a following `topic echo` received valid data | None needed so far | Open |

Milestone: Plan & Execute in RViz moved the arm in Gazebo. A direct controller goal also moved `j1` by 0.2 rad and back.

## Mark 3: GUI 0.1.0

| Problem | Cause | Fix |
|---|---|---|
| `ParameterAlreadyDeclaredException` | `use_sim_time` declared twice | A `has_parameter()` guard stopped the crash. It also meant the `True` default never applied; 0.2.0 uses a parameter override |
| MoveIt IK error -31 | Typed position combined with the orientation of an approximate solution | Send the exact FK pose |
| Plan/Execute disabled, or stale plan executable | Button state spread over many callbacks | One function derives all button states; old results are discarded |
| STOP could miss a motion | Cancel arrived before MoveIt accepted the goal | Cancel as soon as the goal is accepted |
| "rcl node's context is invalid" on close (likely) | ROS shut down while a GUI timer was still polling | Qt handles signals; ordered one-time shutdown |
| Window froze during IK | IK ran on the GUI thread | Worker thread |
| Misleading "Plan to Cartesian target" | It was a joint-space motion | Renamed and documented |

An early analysis script (`analyze_model.py`) ignored joint-origin rotations, so its workspace and straight-line results are not reliable.

## Mark 3: GUI 0.2.0

Added `kuka_arm_gui_repaired` beside the original: constraint modes, staged status, request timeouts, trajectory validation and `live_check`.

**Confirmed by `live_check`:** FK matched MoveIt in 21 states. With the same seed and orientation, the rounded position returned -31 and the exact FK position returned success.

## Mark 3: GUI 0.2.1

### False "IK failed" on a reachable target

![GUI reporting a 68 mm position error](docs/images/gui-ik-false-failure.png)

- **Symptom:** Position-only IK for `(0.621635, -0.422726, 0.199284)` failed with a 68 mm error, with `j2` stuck at its limit.
- **Diagnosis:** A search with 100 restarts on the same model solved it with 0.081 mm error, so the target was valid and the solver was at fault.
- **Fix:** Freeze joints at their limits, abandon stalled attempts, allow up to 150 starts within 6 s.
- **Offline result (synthetic arm, 100 reachable targets per mode):** full orientation 92 to 100, position + axis 97 to 100, position only 100 to 100.
- **Status:** Offline. A retest of this target on the real model has not been recorded.

The same screenshot showed "Plan successful" and "SUCCEEDED" left over from an earlier motion. They are now cleared when the target changes (Offline).

## Lessons

- A successful build does not show that the program works.
- IK, collision checking, planning and execution are separate results.
- Failure of a numerical search does not prove that a target is unreachable.
- Matching FK does not show that collision geometry is correct.
- Joint-space motion to a Cartesian goal is not Cartesian motion.
