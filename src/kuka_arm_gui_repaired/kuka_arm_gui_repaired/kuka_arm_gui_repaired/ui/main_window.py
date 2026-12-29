from threading import Thread

import numpy as np
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QTabWidget,
    QLabel, QPushButton, QDoubleSpinBox, QSlider, QGroupBox, QFormLayout,
    QListWidget, QMessageBox, QProgressBar, QComboBox, QPlainTextEdit,
)
from kuka_arm_gui_repaired.kinematics.solver import (
    MODE_AXIS, MODE_FULL, MODE_POSITION, TOOL_AXES, quaternion_to_matrix, rotation_distance,
)
from kuka_arm_gui_repaired.validation import joint_target_error, trajectory_error


class MainWindow(QMainWindow):
    _ik_solved = Signal(int, object)  # generation, IKResult or Exception

    def __init__(self, config, bridge, kinematics):
        super().__init__()
        self.config = config
        self.bridge = bridge
        self.kinematics = kinematics
        self.joint_names = [j["name"] for j in config["joints"]]
        self.limits = {j["name"]: (j["lower"], j["upper"]) for j in config["joints"]}
        self.current = {name: 0.0 for name in self.joint_names}
        self.target = dict(config["home"])
        self.velocity = float(config["motion"].get("velocity_scaling", 0.1))
        self.acceleration = float(config["motion"].get("acceleration_scaling", 0.1))
        self.waypoints = []
        self.sequence_active = False
        self.sequence_index = 0
        self.activity = "idle"  # idle | planning | executing
        self.plan = None        # {source, goal, start} once a verified plan exists
        self.cart = None        # state of the current Cartesian solution
        self.generation = 0     # bumps whenever the Cartesian target changes
        self.solving = False
        self.ready = {}
        self._plan_request = None
        self._request_ids = {}
        self._motion_id = None
        self._closed = False
        self._state_seen = False
        self.setWindowTitle("KUKA MARK1 | Robot Control Station")
        self.resize(1240, 820)
        self._build_ui()
        self._connect_signals()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._poll_connections)
        self.timer.start(1000)
        self._refresh_target_widgets()
        self._refresh_buttons()
        self._append_log("KUKA MARK1 control station initialized. Start Gazebo and MoveIt before commanding motion.")

    def _build_ui(self):
        central = QWidget()
        root = QVBoxLayout(central)
        header = QHBoxLayout()
        title_col = QVBoxLayout()
        title = QLabel("KUKA MARK1")
        title.setObjectName("mainTitle")
        subtitle = QLabel("ROS 2 · MoveIt 2 · Gazebo Sim · 5-DOF manipulator")
        subtitle.setObjectName("subtitle")
        title_col.addWidget(title)
        title_col.addWidget(subtitle)
        header.addLayout(title_col)
        header.addStretch()
        self.connection_label = QLabel("Connecting to ROS 2…")
        self.connection_label.setObjectName("connectionStatus")
        header.addWidget(self.connection_label)
        root.addLayout(header)

        self.tabs = QTabWidget()
        self.tabs.addTab(self._joint_tab(), "Joint Control")
        self.tabs.addTab(self._cartesian_tab(), "Cartesian / IK")
        self.tabs.addTab(self._trajectory_tab(), "Trajectory")
        self.tabs.addTab(self._monitor_tab(), "Monitoring")
        self.tabs.addTab(self._settings_tab(), "Settings")
        root.addWidget(self.tabs, 1)

        bottom = QHBoxLayout()
        self.status_label = QLabel("Ready")
        self.status_label.setObjectName("statusLabel")
        bottom.addWidget(self.status_label, 1)
        self.stop_button = QPushButton("STOP / CANCEL")
        self.stop_button.setObjectName("stopButton")
        self.stop_button.clicked.connect(self._stop)
        bottom.addWidget(self.stop_button)
        root.addLayout(bottom)
        self.setCentralWidget(central)
        self.setStyleSheet("""
            QMainWindow, QWidget { background: #101722; color: #e8eef6; font-size: 13px; }
            QLabel#mainTitle { font-size: 25px; font-weight: 700; color: #f4f7fb; }
            QLabel#subtitle { color: #93a4b8; }
            QLabel#connectionStatus { padding: 8px 13px; border: 1px solid #42546a; border-radius: 8px; color: #f4c76b; }
            QLabel#statusLabel { color: #9fb0c3; padding: 5px; }
            QTabWidget::pane { border: 1px solid #334155; border-radius: 8px; }
            QTabBar::tab { background: #1b2736; color: #b8c5d4; padding: 10px 18px; margin-right: 3px; }
            QTabBar::tab:selected { background: #263a52; color: white; }
            QGroupBox { border: 1px solid #34465c; border-radius: 8px; margin-top: 12px; padding: 12px; font-weight: 600; }
            QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 5px; color: #9ec5ff; }
            QPushButton { background: #245c91; color: white; border: 0; border-radius: 6px; padding: 9px 14px; font-weight: 600; }
            QPushButton:hover { background: #2e75b5; }
            QPushButton:disabled { background: #344255; color: #8190a3; }
            QPushButton#stopButton { background: #a83242; min-width: 150px; }
            QPushButton#stopButton:hover { background: #c23e50; }
            QDoubleSpinBox, QComboBox, QListWidget, QPlainTextEdit { background: #172332; border: 1px solid #3a4c61; border-radius: 5px; padding: 5px; color: #edf3fa; }
            QSlider::groove:horizontal { height: 6px; background: #33465b; border-radius: 3px; }
            QSlider::handle:horizontal { background: #66b2ff; width: 14px; margin: -5px 0; border-radius: 7px; }
            QProgressBar { border: 1px solid #3a4c61; border-radius: 5px; text-align: center; background: #172332; }
            QProgressBar::chunk { background: #278b78; border-radius: 4px; }
        """)

    def _joint_tab(self):
        page = QWidget(); layout = QVBoxLayout(page)
        box = QGroupBox("Five-axis joint target")
        grid = QGridLayout(box)
        grid.addWidget(QLabel("Joint"), 0, 0)
        grid.addWidget(QLabel("Target (rad)"), 0, 1)
        grid.addWidget(QLabel("Target position"), 0, 2)
        grid.addWidget(QLabel("Measured (rad)"), 0, 3)
        self.joint_spins = {}; self.joint_sliders = {}; self.joint_actual = {}
        for row, item in enumerate(self.config["joints"], 1):
            name = item["name"]
            grid.addWidget(QLabel(name), row, 0)
            spin = QDoubleSpinBox(); spin.setDecimals(4); spin.setRange(item["lower"], item["upper"]); spin.setSingleStep(0.01); spin.setSuffix(" rad")
            slider = QSlider(Qt.Horizontal); slider.setRange(int(item["lower"]*1000), int(item["upper"]*1000)); slider.setSingleStep(10)
            actual = QLabel("—")
            spin.valueChanged.connect(lambda value, n=name: self._spin_changed(n, value))
            slider.valueChanged.connect(lambda value, n=name: self._slider_changed(n, value))
            self.joint_spins[name] = spin; self.joint_sliders[name] = slider; self.joint_actual[name] = actual
            grid.addWidget(spin, row, 1); grid.addWidget(slider, row, 2); grid.addWidget(actual, row, 3)
        layout.addWidget(box)
        row = QHBoxLayout()
        self.home_button = home = QPushButton("Set Home target + Plan"); home.clicked.connect(self._set_home)
        read = QPushButton("Read current state"); read.clicked.connect(self._load_current_target)
        self.plan_button = plan = QPushButton("Plan target"); plan.clicked.connect(self._plan_joint_target)
        self.execute_button = QPushButton("Execute planned motion"); self.execute_button.setEnabled(False); self.execute_button.clicked.connect(self._execute)
        row.addWidget(home); row.addWidget(read); row.addStretch(); row.addWidget(plan); row.addWidget(self.execute_button)
        layout.addLayout(row)
        note = QLabel("All target angles are in radians. Planning and collision checking are performed by MoveIt before execution.")
        note.setWordWrap(True); note.setStyleSheet("color:#91a2b7; padding:8px;")
        layout.addWidget(note); layout.addStretch()
        return page

    def _cartesian_tab(self):
        page = QWidget(); layout = QVBoxLayout(page)
        target_box = QGroupBox("End-effector target | world frame | Link5")
        form = QGridLayout(target_box)
        self.cart_fields = {}
        fields = [("X", "x", -2.0, 2.0, 0.001), ("Y", "y", -2.0, 2.0, 0.001), ("Z", "z", -1.0, 3.0, 0.001),
                  ("Roll", "roll", -180, 180, 1), ("Pitch", "pitch", -180, 180, 1), ("Yaw", "yaw", -180, 180, 1)]
        for idx, (label, key, low, high, step) in enumerate(fields):
            r, c = divmod(idx, 3)
            form.addWidget(QLabel(label + (" (m)" if key in ("x", "y", "z") else " (deg)")), r*2, c)
            spin = QDoubleSpinBox(); spin.setRange(low, high); spin.setDecimals(6 if key in ("x", "y", "z") else 4); spin.setSingleStep(step)
            self.cart_fields[key] = spin
            spin.valueChanged.connect(self._cart_target_changed)
            form.addWidget(spin, r*2+1, c)
        layout.addWidget(target_box)
        options = QHBoxLayout()
        self.mode_box = QComboBox()
        for label, value in [("Full orientation (roll, pitch, yaw)", MODE_FULL),
                             ("Position + one tool-axis direction", MODE_AXIS),
                             ("Position only", MODE_POSITION)]:
            self.mode_box.addItem(label, value)
        self.axis_box = QComboBox(); self.axis_box.addItems(list(TOOL_AXES)); self.axis_box.setCurrentText("+Z")
        self.mode_box.currentIndexChanged.connect(self._cart_target_changed)
        self.axis_box.currentIndexChanged.connect(self._cart_target_changed)
        options.addWidget(QLabel("Constraints")); options.addWidget(self.mode_box, 1)
        options.addWidget(QLabel("Link5 tool axis")); options.addWidget(self.axis_box)
        layout.addLayout(options)
        buttons = QHBoxLayout()
        current_pose = QPushButton("Load current FK pose"); current_pose.clicked.connect(self._load_cartesian_current)
        self.solve_button = solve = QPushButton("Solve IK + collision check"); solve.clicked.connect(self._solve_cartesian)
        self.cart_plan = QPushButton("Plan joint-space motion to target"); self.cart_plan.setEnabled(False); self.cart_plan.clicked.connect(self._plan_cartesian)
        self.cart_execute = QPushButton("Execute planned motion"); self.cart_execute.setEnabled(False); self.cart_execute.clicked.connect(self._execute)
        buttons.addWidget(current_pose); buttons.addWidget(solve); buttons.addStretch(); buttons.addWidget(self.cart_plan); buttons.addWidget(self.cart_execute)
        layout.addLayout(buttons)
        self.ik_info = QLabel("Enter an end-effector pose and solve IK. The numerical preview uses the URDF; MoveIt then checks the solution against the planning scene.")
        self.ik_info.setWordWrap(True); self.ik_info.setStyleSheet("color:#9fb0c3; padding:8px;")
        layout.addWidget(self.ik_info)
        stages = QGroupBox("Pipeline status")
        stage_form = QFormLayout(stages)
        self.stage = {}
        for key, label in [("numerical", "1. Numerical IK"), ("moveit", "2. MoveIt IK"),
                           ("collision", "3. Collision / FK check"), ("planning", "4. Motion planning"),
                           ("execution", "5. Execution")]:
            self.stage[key] = QLabel("—"); self.stage[key].setWordWrap(True)
            stage_form.addRow(label, self.stage[key])
        layout.addWidget(stages)
        self.cart_solution = QPlainTextEdit(); self.cart_solution.setReadOnly(True); self.cart_solution.setMaximumHeight(180)
        layout.addWidget(self.cart_solution); layout.addStretch()
        return page

    def _trajectory_tab(self):
        page = QWidget(); layout = QVBoxLayout(page)
        info = QLabel("Create a sequence of joint-space waypoints. The app plans and executes each waypoint in order; each segment is separately collision-checked by MoveIt.")
        info.setWordWrap(True); info.setStyleSheet("color:#9fb0c3;")
        layout.addWidget(info)
        self.waypoint_list = QListWidget(); layout.addWidget(self.waypoint_list, 1)
        buttons = QHBoxLayout()
        self.add_button = add = QPushButton("Add current target as waypoint"); add.clicked.connect(self._add_waypoint)
        self.remove_button = remove = QPushButton("Remove selected"); remove.clicked.connect(self._remove_waypoint)
        self.clear_button = clear = QPushButton("Clear sequence"); clear.clicked.connect(self._clear_waypoints)
        self.run_sequence_button = QPushButton("Plan + execute sequence"); self.run_sequence_button.clicked.connect(self._run_sequence)
        buttons.addWidget(add); buttons.addWidget(remove); buttons.addWidget(clear); buttons.addStretch(); buttons.addWidget(self.run_sequence_button)
        layout.addLayout(buttons)
        self.sequence_progress = QProgressBar(); self.sequence_progress.setRange(0, 100); self.sequence_progress.setValue(0)
        layout.addWidget(self.sequence_progress)
        return page

    def _monitor_tab(self):
        page = QWidget(); layout = QVBoxLayout(page)
        state_box = QGroupBox("Live joint state")
        grid = QGridLayout(state_box)
        grid.addWidget(QLabel("Joint"), 0, 0); grid.addWidget(QLabel("Position (rad)"), 0, 1); grid.addWidget(QLabel("Velocity / state"), 0, 2)
        self.monitor_positions = {}; self.monitor_state = {}
        for i, name in enumerate(self.joint_names, 1):
            grid.addWidget(QLabel(name), i, 0)
            p = QLabel("—"); s = QLabel("Subscribed")
            self.monitor_positions[name] = p; self.monitor_state[name] = s
            grid.addWidget(p, i, 1); grid.addWidget(s, i, 2)
        layout.addWidget(state_box)
        pose_box = QGroupBox("Forward kinematics | Link5")
        pose_form = QFormLayout(pose_box)
        self.pose_position = QLabel("—"); self.pose_orientation = QLabel("—")
        pose_form.addRow("Position (m)", self.pose_position); pose_form.addRow("Orientation (quaternion)", self.pose_orientation)
        layout.addWidget(pose_box)
        jac_box = QGroupBox("Jacobian diagnostics")
        jac_form = QFormLayout(jac_box)
        self.jac_rank = QLabel("—"); self.jac_condition = QLabel("—")
        jac_form.addRow("Rank (6×5)", self.jac_rank); jac_form.addRow("Condition number", self.jac_condition)
        layout.addWidget(jac_box)
        refresh = QPushButton("Compare with MoveIt FK"); refresh.clicked.connect(self._refresh_fk)
        layout.addWidget(refresh)
        self.fk_compare = QLabel("—"); self.fk_compare.setWordWrap(True); layout.addWidget(self.fk_compare)
        self.log = QPlainTextEdit(); self.log.setReadOnly(True); self.log.setMaximumBlockCount(500)
        layout.addWidget(self.log, 1)
        return page

    def _settings_tab(self):
        page = QWidget(); layout = QVBoxLayout(page)
        motion = QGroupBox("Motion scaling")
        form = QFormLayout(motion)
        self.velocity_slider = QSlider(Qt.Horizontal); self.velocity_slider.setRange(1, 50); self.velocity_slider.setValue(int(self.velocity*100))
        self.velocity_label = QLabel(f"{self.velocity*100:.0f}%")
        self.accel_slider = QSlider(Qt.Horizontal); self.accel_slider.setRange(1, 50); self.accel_slider.setValue(int(self.acceleration*100))
        self.accel_label = QLabel(f"{self.acceleration*100:.0f}%")
        self.velocity_slider.valueChanged.connect(lambda v: (setattr(self, "velocity", v/100), self.velocity_label.setText(f"{v}%")))
        self.accel_slider.valueChanged.connect(lambda v: (setattr(self, "acceleration", v/100), self.accel_label.setText(f"{v}%")))
        form.addRow("Velocity scaling", self._with_label(self.velocity_slider, self.velocity_label))
        form.addRow("Acceleration scaling", self._with_label(self.accel_slider, self.accel_label))
        layout.addWidget(motion)
        ros = QGroupBox("ROS 2 endpoints")
        rosform = QFormLayout(ros)
        for label, value in [("Joint states", "/joint_states"), ("Move action", "/move_action"), ("Execute action", "/execute_trajectory"), ("IK service", "/compute_ik"), ("FK service", "/compute_fk")]:
            rosform.addRow(label, QLabel(value))
        layout.addWidget(ros)
        safety = QLabel("Simulation control only. The STOP button cancels ROS actions; it is not a safety-rated emergency stop and must not be used as a substitute for hardware safety circuits.")
        safety.setWordWrap(True); safety.setStyleSheet("color:#ffbd79; padding:10px; border:1px solid #79502e; border-radius:6px;")
        layout.addWidget(safety)
        layout.addStretch()
        return page

    def _with_label(self, widget, label):
        row = QHBoxLayout(); row.addWidget(widget, 1); row.addWidget(label); wrap = QWidget(); wrap.setLayout(row); return wrap

    def _connect_signals(self):
        self.bridge.joint_state.connect(self._on_joint_state)
        self.bridge.status.connect(self._set_status)
        self.bridge.plan_result.connect(self._on_plan_result)
        self.bridge.execution_result.connect(self._on_execution_result)
        self.bridge.validity_result.connect(self._on_validity_result)
        self.bridge.ik_result.connect(self._on_ik_result)
        self.bridge.fk_result.connect(self._on_fk_result)
        self._ik_solved.connect(self._on_numerical_ik, Qt.QueuedConnection)

    # ----- state -----------------------------------------------------------
    def _refresh_buttons(self):
        """Single place that decides which controls are enabled."""
        idle = self.activity == "idle" and not self.sequence_active
        live = self.ready.get("joint_states", False)
        can_plan = idle and live and self.ready.get("move_action", False)
        can_execute = idle and live and self.ready.get("execute_action", False) and self.plan is not None
        self.plan_button.setEnabled(can_plan)
        self.home_button.setEnabled(can_plan)
        self.execute_button.setEnabled(can_execute and self.plan["source"] == "joint")
        self.cart_execute.setEnabled(can_execute and self.plan["source"] == "cartesian")
        self.solve_button.setEnabled(idle and live and not self.solving)
        self.cart_plan.setEnabled(can_plan and self._cart_feasible())
        self.run_sequence_button.setEnabled(can_plan and self.ready.get("execute_action", False))
        for button in (self.add_button, self.remove_button, self.clear_button):
            button.setEnabled(not self.sequence_active)

    def _cart_feasible(self):
        return bool(self.cart and self.cart["collision"] is True and self.cart["fk"] is True)

    def _invalidate_plan(self, reason=None):
        if self.plan is None:
            return
        self.plan = None
        self.bridge.discard_plan()
        self.stage["planning"].setText("Discarded" + (f": {reason}" if reason else ""))

    def _poll_connections(self):
        if self._closed:
            return
        self.ready = self.bridge.check_connections()
        missing = [k for k, v in self.ready.items() if not v]
        ok = bool(self.ready) and not missing
        text = "ROS 2 · MoveIt connected" if ok else "Waiting for: " + (", ".join(missing) or "ROS")
        if self.bridge.joint_publisher_count() > 1:
            text, ok = "WARNING: several /joint_states publishers", False
        self.connection_label.setText(text)
        self.connection_label.setStyleSheet("padding:8px 13px; border:1px solid %s; border-radius:8px; color:%s;" % (("#287b61", "#77e0b5") if ok else ("#795f32", "#f4c76b")))
        if not self.ready.get("joint_states", False):
            for label in self.monitor_state.values():
                label.setText("Stale / no data")
        self._refresh_buttons()

    def _on_joint_state(self, values):
        self.current = {n: float(values[n]) for n in self.joint_names}
        for name, value in self.current.items():
            self.joint_actual[name].setText(f"{value:+.4f}")
            self.monitor_positions[name].setText(f"{value:+.5f}")
            self.monitor_state[name].setText("Live")
        if not self._state_seen:
            self.target = dict(self.current)
            self._refresh_target_widgets()
            self._state_seen = True
        if self.plan and self.activity == "idle" and not self.sequence_active and any(
                abs(self.current[n] - self.plan["start"][n]) > 0.01 for n in self.joint_names):
            self._invalidate_plan("the robot moved after planning")
            self._refresh_buttons()
        self._update_local_diagnostics()

    def _update_local_diagnostics(self):
        try:
            pose = self.kinematics.pose_dict(self.current)
            p = pose["position"]; q = pose["quaternion"]
            self.pose_position.setText(f"X {p[0]:+.4f}   Y {p[1]:+.4f}   Z {p[2]:+.4f}")
            self.pose_orientation.setText("x %.4f  y %.4f  z %.4f  w %.4f" % tuple(q))
            J = self.kinematics.jacobian(self.current)
            cond = float(np.linalg.cond(J))
            self.jac_rank.setText(f"{int(np.linalg.matrix_rank(J))} / 5")
            self.jac_condition.setText("∞ / singular" if not np.isfinite(cond) else f"{cond:.3f}")
        except Exception as exc:
            self._append_log(f"Kinematics monitor warning: {exc}")

    # ----- joint targets ---------------------------------------------------
    def _refresh_target_widgets(self):
        for name, value in self.target.items():
            if name in self.joint_spins:
                self.joint_spins[name].blockSignals(True); self.joint_sliders[name].blockSignals(True)
                self.joint_spins[name].setValue(float(value)); self.joint_sliders[name].setValue(int(round(value*1000)))
                self.joint_spins[name].blockSignals(False); self.joint_sliders[name].blockSignals(False)

    def _target_edited(self):
        if self.plan and self.plan["source"] == "joint":
            self._invalidate_plan("joint target changed")
            self._refresh_buttons()

    def _spin_changed(self, name, value):
        self.target[name] = float(value)
        self.joint_sliders[name].blockSignals(True); self.joint_sliders[name].setValue(int(round(value*1000))); self.joint_sliders[name].blockSignals(False)
        self._target_edited()

    def _slider_changed(self, name, value):
        self.joint_spins[name].blockSignals(True); self.joint_spins[name].setValue(value/1000.0); self.joint_spins[name].blockSignals(False)
        self.target[name] = self.joint_spins[name].value()  # clamped to the joint limits
        self._target_edited()

    def _set_home(self):
        self.target = dict(self.config["home"]); self._refresh_target_widgets(); self._plan_joint_target()

    def _load_current_target(self):
        if not self._state_seen:
            self._set_status("No live joint state received yet")
            return
        self.target = dict(self.current); self._refresh_target_widgets(); self._target_edited()
        self._set_status("Current measured joint state copied to target")

    def _plan_joint_target(self):
        self._start_plan(self.target, "joint")

    # ----- planning and execution -----------------------------------------
    def _start_plan(self, goal, source):
        if self.activity != "idle":
            self._set_status("A motion request is already active")
            return False
        error = joint_target_error(goal, self.limits)
        if error is None and not self._state_seen:
            error = "No live joint state received yet"
        if error:
            self._set_status("Target rejected: " + error)
            return False
        self._invalidate_plan()
        self.activity = "planning"
        self._plan_request = {"source": source, "goal": dict(goal), "start": dict(self.current)}
        self.stage["planning"].setText("Planning…")
        self.stage["execution"].setText("—")
        self._set_status("Planning trajectory with MoveIt…")
        self._motion_id = self.bridge.plan_joint_goal(self._plan_request["goal"], self.velocity, self.acceleration)
        self._refresh_buttons()
        return True

    def _on_plan_result(self, request_id, ok, message, data):
        if request_id != self._motion_id:
            return
        self.activity = "idle"
        request = self._plan_request
        if ok:
            error = trajectory_error(data[0], data[1], request["goal"], request["start"], self.limits)
            if error:
                ok, message = False, "Plan rejected: " + error
        if ok:
            self.plan = request
        else:
            self.bridge.discard_plan()
        self.stage["planning"].setText(message)
        self._append_log(message); self._set_status(message)
        if self.sequence_active:
            if ok:
                self._execute()
            else:
                self._stop_sequence(message)
        self._refresh_buttons()

    def _execute(self):
        if self.plan is None or self.activity != "idle":
            return
        if any(abs(self.current[n] - self.plan["start"][n]) > 0.02 for n in self.joint_names):
            self._invalidate_plan("the robot moved after planning")
            self._set_status("Plan is stale; plan again")
            if self.sequence_active:
                self._stop_sequence("Plan became stale")
        else:
            self.activity = "executing"
            self.plan = None
            self.stage["execution"].setText("Executing…")
            self._set_status("Executing planned trajectory…")
            self._motion_id = self.bridge.execute_plan()
        self._refresh_buttons()

    def _on_execution_result(self, request_id, outcome, message):
        if request_id != self._motion_id:
            return
        self.activity = "idle"
        self.stage["execution"].setText(f"{outcome.upper()}: {message}")
        self._append_log(message); self._set_status(message)
        # The robot has moved (or may have): the old IK seed is history.
        if self.sequence_active:
            if outcome != "succeeded":
                self._stop_sequence(message)
            else:
                self.sequence_index += 1
                self.sequence_progress.setValue(int(100*self.sequence_index/len(self.waypoints)))
                if self.sequence_index >= len(self.waypoints):
                    self.sequence_active = False
                    self._set_status("Waypoint sequence completed")
                else:
                    self._plan_waypoint()
        self._refresh_buttons()

    def _stop(self):
        self.sequence_active = False
        self._invalidate_plan("stopped by user")
        if self.bridge.cancel_motion():
            self._set_status("Cancel requested; waiting for MoveIt to confirm")
        else:
            self._set_status("No active motion request from this GUI")
        self._refresh_buttons()

    # ----- Cartesian -------------------------------------------------------
    def _cart_target_changed(self, _value=None):
        self.generation += 1
        self.cart = None
        self.solving = False
        self._request_ids = {}
        if self.plan and self.plan["source"] == "cartesian":
            self._invalidate_plan("Cartesian target changed")
        # A running motion keeps its own status; finished ones belong to the old target.
        stale = ("numerical", "moveit", "collision")
        if self.activity == "idle":
            stale += ("planning", "execution")
            self.cart_solution.clear()
        for key in stale:
            self.stage[key].setText("—")
        self.axis_box.setEnabled(self.mode_box.currentData() == MODE_AXIS)
        self._refresh_buttons()

    def _cart_target(self):
        return [self.cart_fields[k].value() for k in ("x", "y", "z")], [self.cart_fields[k].value() for k in ("roll", "pitch", "yaw")]

    def _load_cartesian_current(self):
        if not self._state_seen:
            self._set_status("No live joint state received yet")
            return
        pose = self.kinematics.pose_dict(self.current)
        for k, v in zip(("x", "y", "z", "roll", "pitch", "yaw"), (*pose["position"], *pose["rpy"])):
            self.cart_fields[k].setValue(float(v))
        self._set_status("Current Link5 pose loaded using URDF forward kinematics")

    def _solve_cartesian(self):
        self._cart_target_changed()
        position, rpy = self._cart_target()
        mode, axis = self.mode_box.currentData(), self.axis_box.currentText()
        generation, seed = self.generation, dict(self.current)
        self.solving = True
        self.stage["numerical"].setText("Solving…")
        self._refresh_buttons()

        def work():
            try:
                result = self.kinematics.solve_ik(position, rpy, seed, mode=mode, tool_axis=axis)
            except Exception as exc:
                result = exc
            if not self._closed:
                try:
                    self._ik_solved.emit(generation, result)
                except RuntimeError:
                    pass  # window already destroyed
        Thread(target=work, daemon=True).start()

    def _on_numerical_ik(self, generation, result):
        if self._closed or generation != self.generation:
            return
        self.solving = False
        if isinstance(result, Exception):
            self.stage["numerical"].setText(f"Error: {result}")
            self._refresh_buttons()
            return
        satisfied = {
            MODE_FULL: f"position and full orientation requested; orientation error {result.orientation_error:.4f} rad",
            MODE_AXIS: f"position and tool axis requested; axis error {result.axis_error:.4f} rad "
                       f"(rotation about the axis NOT constrained, full-pose difference {result.orientation_error:.3f} rad)",
            MODE_POSITION: f"position requested; orientation NOT constrained (differs by {result.orientation_error:.3f} rad)",
        }[result.mode]
        self.stage["numerical"].setText(
            ("Converged: " if result.success else "FAILED: ")
            + f"position error {result.position_error*1000:.3f} mm; {satisfied}")
        self.cart_solution.setPlainText(result.message + f"\nIterations: {result.iterations}\n" + "\n".join(
            f"{k}: {v:+.5f} rad" for k, v in result.joints.items()))
        if result.success:
            pose = self.kinematics.pose_dict(result.joints)
            self.cart = {"joints": dict(result.joints), "pose": pose, "collision": None, "fk": None}
            # MoveIt gets the exact FK pose of the solution, seeded with it.
            self._request_ids = {
                "validity": self.bridge.check_validity(result.joints),
                "fk": self.bridge.compute_fk(result.joints),
                "ik": self.bridge.compute_ik(pose["position"], pose["quaternion"], result.joints),
            }
            self.stage["moveit"].setText("Waiting…")
            self.stage["collision"].setText("Waiting…")
        self._refresh_buttons()

    def _fk_difference(self, pose, values):
        distance = float(np.linalg.norm(np.asarray(values["position"]) - pose["position"]))
        angle = rotation_distance(quaternion_to_matrix(values["quaternion"]), pose["matrix"][:3, :3])
        return distance, angle

    def _show_collision_stage(self):
        texts = []
        for key, name in (("collision", "collision"), ("fk", "FK match")):
            value = self.cart[key]
            texts.append(f"{name}: " + ("waiting" if value is None else "OK" if value is True else value))
        self.stage["collision"].setText("; ".join(texts))
        if self._cart_feasible():
            self.target = dict(self.cart["joints"]); self._refresh_target_widgets()
            self._target_edited()

    def _on_validity_result(self, request_id, ok, message):
        if not self.cart or request_id != self._request_ids.get("validity"):
            return
        self.cart["collision"] = True if ok else message
        self._show_collision_stage(); self._refresh_buttons()

    def _on_ik_result(self, request_id, ok, solution, message):
        if not self.cart or request_id != self._request_ids.get("ik"):
            return
        if ok and not all(n in solution for n in self.joint_names):
            ok, message = False, "Response lacks arm joints"
        self.stage["moveit"].setText(
            "Solution found for the numerical solution's pose" if ok else
            f"FAILED: {message} (reported only; planning is gated by stage 3)")
        self._append_log("MoveIt IK: " + message)

    def _on_fk_result(self, request_id, ok, values, message):
        if self.cart and request_id == self._request_ids.get("fk"):
            if ok:
                distance, angle = self._fk_difference(self.cart["pose"], values)
                ok = distance < 0.002 and angle < 0.02
                message = f"model mismatch {distance*1000:.2f} mm / {angle:.4f} rad"
            self.cart["fk"] = True if ok else message
            self._show_collision_stage(); self._refresh_buttons()
        elif request_id == self._request_ids.get("monitor"):
            if ok:
                distance, angle = self._fk_difference(self._monitor_pose, values)
                message = f"Local vs MoveIt FK: {distance*1000:.3f} mm, {angle:.5f} rad"
            self.fk_compare.setText(message); self._append_log(message)

    def _plan_cartesian(self):
        if self._cart_feasible():
            self._start_plan(self.cart["joints"], "cartesian")

    def _refresh_fk(self):
        self._monitor_pose = self.kinematics.pose_dict(self.current)
        self._request_ids["monitor"] = self.bridge.compute_fk(self.current)

    # ----- waypoints -------------------------------------------------------
    def _add_waypoint(self):
        self.waypoints.append(dict(self.target))
        self._renumber_waypoints()

    def _remove_waypoint(self):
        row = self.waypoint_list.currentRow()
        if row >= 0:
            self.waypoints.pop(row); self._renumber_waypoints()

    def _clear_waypoints(self):
        self.waypoints.clear(); self.waypoint_list.clear(); self.sequence_progress.setValue(0)

    def _renumber_waypoints(self):
        self.waypoint_list.clear()
        for idx, wp in enumerate(self.waypoints, 1):
            self.waypoint_list.addItem(f"{idx:02d} | " + "  ".join(f"{n}={wp[n]:+.3f}" for n in self.joint_names))

    def _run_sequence(self):
        if not self.waypoints:
            QMessageBox.information(self, "No waypoints", "Add at least one waypoint first.")
            return
        if self.sequence_active or self.activity != "idle":
            return
        self.sequence_active = True; self.sequence_index = 0
        self.sequence_progress.setValue(0)
        self._plan_waypoint()

    def _plan_waypoint(self):
        if not self._start_plan(self.waypoints[self.sequence_index], "sequence"):
            self._stop_sequence(self.status_label.text())

    def _stop_sequence(self, message):
        self.sequence_active = False
        self._append_log("Waypoint sequence stopped: " + message)
        self._set_status("Waypoint sequence stopped: " + message)
        self._refresh_buttons()

    # ----- misc ------------------------------------------------------------
    def _set_status(self, message):
        self.status_label.setText(message)

    def _append_log(self, message):
        self.log.appendPlainText(message)

    def shutdown(self):
        self._closed = True
        self.sequence_active = False
        self.timer.stop()

    def closeEvent(self, event):
        self.shutdown()
        event.accept()
