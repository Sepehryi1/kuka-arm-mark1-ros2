import os
import signal
import sys
from typing import Optional

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication, QMessageBox
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

from kuka_arm_gui_repaired.kinematics import RobotKinematics


def load_model() -> tuple[dict, RobotKinematics]:
    share = get_package_share_directory("kuka_arm_gui_repaired")
    with open(os.path.join(share, "config", "robot_config.yaml"), encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    kin_cfg = config["kinematics"]
    urdf_path = os.path.join(
        get_package_share_directory(kin_cfg["urdf_package"]), kin_cfg["urdf_relative_path"])
    kinematics = RobotKinematics(
        urdf_path,
        [j["name"] for j in config["joints"]],
        root_link=kin_cfg["root_link"],
        tip_link=kin_cfg["tip_link"],
        limits={j["name"]: (j["lower"], j["upper"]) for j in config["joints"]},
        position_tolerance=kin_cfg["ik_position_tolerance"],
        orientation_tolerance=kin_cfg["ik_orientation_tolerance"],
        max_iterations=kin_cfg["ik_max_iterations"],
        damping=kin_cfg["ik_damping"],
        restarts=kin_cfg.get("ik_restarts", 150),
        time_limit=kin_cfg.get("ik_time_limit", 6.0),
    )
    return config, kinematics


def main(args: Optional[list] = None) -> int:
    from kuka_arm_gui_repaired.ros_bridge import RosBridge
    from kuka_arm_gui_repaired.ui.main_window import MainWindow

    # Qt owns signal handling: rclpy's handler would kill the context under our timers.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication(remove_ros_args(sys.argv))
    bridge = window = None
    try:
        config, kinematics = load_model()
        bridge = RosBridge(config)
        window = MainWindow(config, bridge, kinematics)
        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, lambda *_: app.quit())
        wake = QTimer()  # lets the Python signal handlers run
        wake.timeout.connect(lambda: None)
        wake.start(200)
        window.show()
        return app.exec()
    except Exception as exc:
        QMessageBox.critical(None, "KUKA MARK1 startup error", str(exc))
        raise
    finally:
        if window is not None:
            window.shutdown()
        if bridge is not None:
            bridge.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
