"""ROS-independent validation of joint targets and planned trajectories."""
import math
from typing import Mapping, Optional, Sequence

Limits = Mapping[str, tuple[float, float]]


def joint_target_error(target: Mapping[str, float], limits: Limits) -> Optional[str]:
    for name, (low, high) in limits.items():
        if name not in target:
            return f"Target is missing joint {name}"
        value = float(target[name])
        if not math.isfinite(value) or not low - 1e-6 <= value <= high + 1e-6:
            return f"{name}={value:.4f} rad is outside [{low}, {high}]"
    return None


def trajectory_error(names: Sequence[str], points: Sequence[Sequence[float]],
                     goal: Mapping[str, float], start: Mapping[str, float],
                     limits: Limits, goal_tol: float = 0.005,
                     start_tol: float = 0.02) -> Optional[str]:
    if not points:
        return "Trajectory is empty"
    if set(names) != set(limits) or len(names) != len(limits):
        return f"Trajectory joints {list(names)} do not match the arm joints"
    for index, point in enumerate(points):
        if len(point) != len(names):
            return f"Trajectory point {index} has the wrong size"
        error = joint_target_error(dict(zip(names, point)), limits)
        if error:
            return f"Trajectory point {index}: {error}"
    for name, first, last in zip(names, points[0], points[-1]):
        if abs(first - start[name]) > start_tol:
            return f"Trajectory does not start at the measured state ({name})"
        if abs(last - goal[name]) > goal_tol:
            return f"Trajectory does not end at the requested goal ({name})"
    return None
