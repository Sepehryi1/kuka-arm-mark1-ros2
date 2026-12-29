# KUKA ARM MARK1

A custom 5-DOF robot arm, simulated and controlled with ROS 2, Gazebo Sim, ros2_control, MoveIt 2 and a PySide6 GUI.

> **Simulation only.** The STOP button cancels a software motion request. It is not an emergency stop, and nothing here has been validated on real hardware. This project is not affiliated with KUKA.

**Contents:** [Overview](#overview) · [Gallery](#gallery) · [Applications](#applications) · [Research value](#research-value) · [Project stages](#project-stages) · [Robot](#robot) · [Architecture](#architecture) · [ROS 2 communication graph](#ros-2-communication-graph) · [Code structure](#code-structure) · [Cartesian target pipeline](#cartesian-target-pipeline) · [Environment](#environment) · [Repository layout](#repository-layout) · [Build](#build) · [Run](#run) · [GUI](#gui) · [Kinematics](#kinematics) · [Testing and validation](#testing-and-validation) · [GUI states](#gui-states) · [Limitations](#limitations) · [Roadmap](#roadmap) · [License](#license)

## Overview

KUKA ARM MARK1 is an end-to-end software stack for a custom 5-DOF manipulator: a robot description, a physics simulation, joint control, collision-aware motion planning and an operator interface. It shows how these layers connect, from a Cartesian target typed by a user to joint motion in the simulator.

The project addresses a practical problem. An arm with fewer than six joints cannot reach every combination of position and orientation, so generic six-axis workflows fail in ways that are hard to read. Here the operator chooses which constraints matter and sees the result of each processing stage separately.

## Gallery

### Gazebo simulation
![KUKA ARM MARK1 in Gazebo](docs/images/gazebo.png)

### Motion planning in RViz
![Planned trajectory in RViz](docs/images/rviz.png)

### Control GUI

**Cartesian / IK**
![Cartesian and IK tab](docs/images/gui-cartesian.png)

**Joint Control**
![Joint control tab](docs/images/gui-joints.png)

**Trajectory**
![Waypoint trajectory tab](docs/images/gui-trajectory.png)

## Applications

These are intended uses. The project is a simulation platform and has not been deployed in industry.

| Area | How the platform can be used | What is still needed for real use |
|---|---|---|
| Pick and place, palletizing | Study reachability and motion with position or tool-direction targets | Gripper, scene objects, cycle-time tests |
| Dispensing, welding, inspection | Explore tool-axis constraints, where roll about the tool may be free | Tool model, Cartesian path following |
| Workcell design | Check joint limits and postures before building hardware | Accurate dimensions and collision models |
| Operator training | Practise planning and execution without risk to equipment | Training scenarios |
| Teaching | Demonstrate FK, IK, Jacobians, ROS 2 and MoveIt on one system | Exercises and course material |

## Research value

The value of this work lies in **integration and reproducible study**, not in a new algorithm. Damped least squares and sampling-based planning are established methods.

- **Under-actuated task space:** compare full-pose, position-plus-axis and position-only constraints on a 5-DOF arm.
- **Numerical and library IK:** the project records a concrete case where a pose slightly off the reachable set is rejected by MoveIt (error -31) while the exact FK pose succeeds.
- **Solver robustness:** joint limits and poor starting points caused false failures, which can be measured as a success rate over sampled targets.
- **Safe interface design:** stale plans, late replies and cancellation races are handled and covered by offline tests.

Possible experiments: IK success rate and solve time per constraint mode, comparison of OMPL planners, manipulability maps of the workspace, and trajectory smoothness. **None of these has been measured on the real robot model yet.**

## Project stages

| Stage | Scope |
|---|---|
| **Mark 1** | Robot model running in Gazebo and RViz |
| **Mark 2** | Control from RViz through the ROS 2 stack (MoveIt 2 and ros2_control) |
| **Mark 3** | Dedicated GUI with forward and inverse kinematics, planning, waypoints and monitoring |

Mark 1–3 are development stages of one robot. Package names keep the `mark1` suffix. The problems met along the way are recorded in [DEVELOPMENT_HISTORY.md](DEVELOPMENT_HISTORY.md).

## Robot

| Item | Value |
|---|---|
| Degrees of freedom | 5 (`j1`–`j5`) |
| MoveIt planning group | `arm` |
| Planning frame / tip link | `world` / `Link5` |
| IK plugin | KDL |
| Controller | `arm_controller` (JointTrajectoryController, position command) |

Joint limits as configured in the GUI (not yet cross-checked against the URDF):

| Joint | Lower (rad) | Upper (rad) | URDF axis |
|---|---|---|---|
| j1 | -3.14 | 3.14 | `0 0 -1` |
| j2 | -2.00 | 0.78 | `-0.08433 -0.99644 0` |
| j3 | -4.44 | 0.28 | `0.08433 0.99644 0` |
| j4 | -3.14 | 3.14 | `0.99607 -0.084299 -0.027296` |
| j5 | -1.57 | 1.57 | `0.058951 0.86044 -0.50612` |

## Architecture

```mermaid
flowchart TD
    GUI[PySide6 GUI] -->|actions and services| MG[MoveIt 2 move_group]
    GUI -->|local FK and IK| K[NumPy kinematics from URDF]
    RViz --> MG
    MG -->|FollowJointTrajectory| AC[arm_controller]
    AC --> GZ[Gazebo Sim via ros2_control]
    GZ --> JSB[joint_state_broadcaster]
    JSB -->|/joint_states| GUI
    JSB -->|/joint_states| MG
```

### Layers

| Layer | Components | Responsibility |
|---|---|---|
| Interface | PySide6 window, RViz | Targets, status, operator commands |
| Application | GUI state logic, kinematics, validation | Decide what is allowed and check results |
| Communication | `ros_bridge.py` | Asynchronous ROS requests, timeouts, cancellation |
| Planning | MoveIt 2 `move_group` | IK, FK, collision checks, trajectories |
| Control | ros2_control, `arm_controller` | Follow joint trajectories |
| Simulation | Gazebo Sim | Physics and joint feedback |

## ROS 2 communication graph

Rectangles are nodes and hexagons are interfaces. `/clock`, `/tf` and `/robot_description` follow the standard setup and should be confirmed with `ros2 node info`.

```mermaid
flowchart LR
    GZ[Gazebo Sim]
    CM[controller_manager]
    AC[arm_controller]
    JSB[joint_state_broadcaster]
    RSP[robot_state_publisher]
    MG[move_group]
    GUI[kuka_arm_gui]

    GZ --- CM
    CM --- AC
    CM --- JSB
    GZ --> CLK{{"topic /clock"}}
    CLK --> MG
    CLK --> GUI
    JSB --> JS{{"topic /joint_states"}}
    JS --> MG
    JS --> GUI
    JS --> RSP
    RSP --> TF{{"topics /tf, /robot_description"}}
    TF --> MG
    GUI --> IK{{"service /compute_ik"}}
    GUI --> FK{{"service /compute_fk"}}
    GUI --> SV{{"service /check_state_validity"}}
    IK --> MG
    FK --> MG
    SV --> MG
    GUI --> MA{{"action /move_action"}}
    GUI --> EX{{"action /execute_trajectory"}}
    MA --> MG
    EX --> MG
    MG --> FJT{{"action /arm_controller/follow_joint_trajectory"}}
    FJT --> AC
```

| Interface | Type | Used by the GUI for |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | Live state |
| `/compute_ik` | `moveit_msgs/srv/GetPositionIK` | IK cross-check |
| `/compute_fk` | `moveit_msgs/srv/GetPositionFK` | FK agreement |
| `/check_state_validity` | `moveit_msgs/srv/GetStateValidity` | Collision check of a solution |
| `/move_action` | `moveit_msgs/action/MoveGroup` | Planning only |
| `/execute_trajectory` | `moveit_msgs/action/ExecuteTrajectory` | Execution and cancel |

## Code structure

Arrows mean "uses" (imports, loads or calls).

```mermaid
flowchart TD
    LAUNCH[launch/gui.launch.py] --> MAIN[main.py]
    MAIN --> CFG[(config/robot_config.yaml)]
    MAIN --> URDF[(URDF of kuka_arm_mark1)]
    MAIN --> SOLVER[kinematics/solver.py]
    MAIN --> BRIDGE[ros_bridge.py]
    MAIN --> WIN[ui/main_window.py]
    WIN --> SOLVER
    WIN --> VAL[validation.py]
    WIN <-->|calls and Qt signals| BRIDGE
    BRIDGE <--> ROS[ROS 2 and MoveIt]
    CHECK[live_check.py] --> MAIN
    CHECK --> SOLVER
    CHECK --> ROS
```

| File | Role |
|---|---|
| `main.py` | Loads configuration and model, starts Qt and ROS, shuts them down |
| `ui/main_window.py` | Tabs, button state, pipeline status, waypoint sequence |
| `ros_bridge.py` | Node, executor thread, services, actions, timeouts |
| `kinematics/solver.py` | FK, Jacobian, constrained IK |
| `validation.py` | Joint-limit and trajectory checks |
| `live_check.py` | Read-only diagnostics on a running system |
| `test/` | Offline solver, GUI-state and bridge tests |

## Cartesian target pipeline

```mermaid
sequenceDiagram
    actor U as Operator
    participant W as Window
    participant S as Solver thread
    participant B as ROS bridge
    participant M as move_group
    participant C as arm_controller
    U->>W: Target and constraint mode
    W->>S: solve_ik
    S-->>W: Joint solution or failure
    W->>B: Validity, FK and IK requests
    B->>M: Service calls
    M-->>W: Results (through the bridge)
    U->>W: Plan
    W->>B: Joint goal
    B->>M: /move_action (plan only)
    M-->>W: Trajectory, then verified
    U->>W: Execute
    W->>B: Execute plan
    B->>M: /execute_trajectory
    M->>C: FollowJointTrajectory
    C-->>M: Result
    M-->>W: Succeeded, canceled or failed
```

## Environment

Ubuntu 26.04, ROS 2 Lyrical, Gazebo Sim 10.7, MoveIt 2, Python 3.14, PySide6 6.10.2, NumPy 2.3.5, PyYAML. Other versions are untested.

## Repository layout

```
src/
├── kuka_arm_mark1/                 # URDF/Xacro, meshes, Gazebo, ros2_control
├── kuka_arm_mark1_moveit_config/   # SRDF, kinematics, controllers, MoveIt launch
├── kuka_arm_gui/                   # first GUI (0.1.0), kept for history
└── kuka_arm_gui_repaired/          # current GUI (0.2.1)
```

## Build

```bash
cd ~/Documents/kuka_arm_mark1_ws
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

Source ROS and the workspace in every terminal.

```bash
ros2 launch kuka_arm_mark1 kuka_simulation.launch.py        # terminal 1: Gazebo
ros2 launch kuka_arm_mark1_moveit_config demo.launch.py     # terminal 2: MoveIt + RViz
ros2 launch kuka_arm_gui_repaired gui.launch.py             # terminal 3: GUI
```

A standard MoveIt `demo.launch.py` starts its own mock controllers. Confirm that `ros2 topic info /joint_states -v` shows exactly one publisher.

## GUI

- **Joint Control:** sliders and numeric targets, live values, Home, plan and execute.
- **Cartesian / IK:** three constraint modes and a five-stage status (numerical IK, MoveIt IK, collision/FK check, planning, execution).
- **Trajectory:** joint-space waypoint sequences.
- **Monitoring:** joint states, FK, Jacobian rank and condition number, comparison with MoveIt FK.
- **Settings:** velocity and acceleration scaling.

| Constraint mode | Inputs | What is constrained |
|---|---|---|
| Position only | X, Y, Z | Position of `Link5`; orientation is free |
| Position + tool axis | XYZ, RPY, axis | Position and the direction of one axis |
| Full orientation | XYZ, RPY | All six values; often infeasible on 5 DOF |

## Kinematics

- **FK** follows the URDF chain and applies both the translation and rotation of every joint origin.
- **IK** uses damped least squares, `Δq = Jᵀ(JJᵀ + λ²I)⁻¹e`. A joint pushed beyond its limit is frozen, stalled attempts are abandoned, and up to 150 starting points are tried within a 6 s limit. "No solution found" does not prove that a target is unreachable.
- **MoveIt IK** receives the exact FK pose of the numerical solution, seeded with that solution.

Planning is enabled when IK converges, `/check_state_validity` accepts the state and MoveIt FK agrees with local FK.

## Testing and validation

```bash
python3 -m pytest -q src/kuka_arm_gui_repaired/test   # offline
ros2 run kuka_arm_gui_repaired live_check             # live, does not move the robot
```

| Check | Result | Evidence |
|---|---|---|
| RViz Plan & Execute moves the arm in Gazebo | Passed | Developer test |
| Both controllers active, five joint states received | Passed | Developer test |
| GUI package build and executables | Passed (0.2.0) | Developer test |
| Local FK vs MoveIt FK, 21 states | Passed, 0.0000 mm | `live_check` |
| MoveIt IK, old request / new request | -31 / success | `live_check` |
| GUI launches, connects, plans and executes a motion | Passed (0.2.0) | GUI screenshot |
| Solver, GUI state and bridge tests (19) | Passed | Offline, synthetic URDF and stubbed ROS |
| IK fix 0.2.1 on the real model | Not recorded | |
| STOP/cancel, waypoints, window close and Ctrl+C | Not recorded | |
| Collision checking along paths, including the floor | Not verified | |

## GUI states

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Planning: Plan
    Planning --> Planned: verified trajectory
    Planning --> Idle: failed or canceled
    Planned --> Idle: target changed or robot moved
    Planned --> Executing: Execute
    Executing --> Idle: succeeded, canceled or failed
```

## Limitations

- Five joints cannot reach every position and orientation.
- "Plan joint-space motion to target" does **not** move in a straight Cartesian line. Cartesian path execution is not implemented.
- The planning scene may have no floor object, so MoveIt may accept paths through the ground. Verify before relying on collision checks.
- Only the first converged IK solution is collision-checked.
- `/joint_states` reports `effort` as NaN, so it cannot be used for load analysis.

## Roadmap

```mermaid
flowchart LR
    M1[Mark 1: simulation] --> M2[Mark 2: RViz control] --> M3[Mark 3: GUI]
    M3 --> V[Next: validation]
    V --> C[Then: Cartesian paths and scene]
    C --> H[Later: hardware]
```

| Phase | Work | Done when |
|---|---|---|
| Mark 1 | Model in Gazebo and RViz | Done |
| Mark 2 | MoveIt and ros2_control execution | Done |
| Mark 3 | GUI, FK and IK | Built; some live tests not yet recorded |
| Validation | Check joint limits against URDF, finish live tests, add CI | Every row of the test table has a result |
| Planning | Floor and obstacles in the scene, `/compute_cartesian_path`, more IK branches | Colliding and straight-line cases are tested |
| Research | IK and planner benchmarks, workspace maps | Results are reproducible from scripts |
| Hardware (proposal) | Hardware interface, limits, watchdog, physical emergency stop | A safety review is passed |

## License

`package.xml` of the GUI declares BSD-3-Clause.
