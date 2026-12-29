# kuka_arm_gui_repaired (0.2.0)

PySide6 control station for the 5-DOF KUKA MARK1. Simulation use only; STOP is not an emergency stop.
It installs beside the original `kuka_arm_gui` and changes no model, SRDF, controller or MoveIt files.
See `CHANGES.md` for the diagnosis and fixes.

## Build
```bash
cd ~/Documents/kuka_arm_mark1_ws
cp -a src/kuka_arm_gui ~/Documents/kuka_arm_gui.backup     # outside src, so colcon ignores it
unzip ~/Downloads/kuka_arm_gui_repaired.zip -d src/
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src/kuka_arm_gui_repaired --ignore-src -r -y
colcon build --symlink-install --packages-select kuka_arm_gui_repaired
source install/setup.bash
```
PySide6 (and pytest for tests) must be installed for the same Python that ROS uses.

## Launch
Start Gazebo and MoveIt exactly as you do when RViz Plan & Execute works, then:
```bash
ros2 launch kuka_arm_gui_repaired gui.launch.py
```
Run only one GUI (original or repaired) at a time.

## Test
Source `/opt/ros/lyrical/setup.bash` and `install/setup.bash` in every terminal.

**1. Offline tests** (`test_bridge.py` uses stubs and skips itself when ROS is installed):
```bash
python3 -m pytest -q src/kuka_arm_gui_repaired/test
```
**2. Live, read-only** (does not move the robot):
```bash
ros2 topic info /joint_states -v          # expect exactly one publisher
ros2 service list | grep -E 'compute_fk|compute_ik|check_state_validity'
ros2 param get /move_group use_sim_time
ros2 run kuka_arm_gui_repaired live_check
```
`live_check` compares FK at 21 states, sends the old-style and new IK requests, and prints each as a
`ros2 service call` command you can run yourself. Send me its full output.

**3. In the GUI** (moves the simulated robot)

| # | Action | Expected |
|---|---|---|
| 1 | Start the GUI | Header reads "ROS 2 · MoveIt connected"; five live joint values |
| 2 | Monitoring → Compare with MoveIt FK | Under 2 mm and 0.02 rad |
| 3 | Joint Control: j1 +0.2 rad, Plan, Execute | Gazebo moves; execution SUCCEEDED |
| 4 | Cartesian: Load current FK pose, Solve | Stages 1–3 succeed; Plan enabled, Execute disabled |
| 5 | Change Z slightly, Solve in each constraint mode | Full mode may fail (5-DOF); others state what was constrained |
| 6 | Plan, then Execute | Execute enabled only after "Plan successful" |
| 7 | Target X = 2.0 m, Solve | Stage 1 FAILED; Plan disabled |
| 8 | Velocity 1 %, long move, press STOP | Execution CANCELED and Gazebo stops |
| 9 | Add 3 waypoints, run sequence | Runs in order; STOP ends it |
| 10 | Close the window; repeat with Ctrl+C, also during motion | No "context is invalid" traceback; motion is canceled |
