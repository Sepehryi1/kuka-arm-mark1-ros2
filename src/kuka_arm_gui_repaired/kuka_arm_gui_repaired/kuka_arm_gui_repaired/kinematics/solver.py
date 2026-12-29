"""URDF-driven FK, geometric Jacobian and damped-least-squares IK."""
from dataclasses import dataclass
import math
import time
import xml.etree.ElementTree as ET
import numpy as np


def _vec(text, default=(0.0, 0.0, 0.0)):
    if not text:
        return np.array(default, dtype=float)
    return np.array([float(v) for v in text.split()], dtype=float)


def _rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=float)


def _axis_rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if norm < 1e-12:
        return np.eye(3)
    x, y, z = axis / norm
    c, s, t = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return np.array([
        [t*x*x+c, t*x*y-s*z, t*x*z+s*y],
        [t*x*y+s*z, t*y*y+c, t*y*z-s*x],
        [t*x*z-s*y, t*y*z+s*x, t*z*z+c],
    ], dtype=float)


def _transform(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = _rpy_matrix(rpy)
    T[:3, 3] = xyz
    return T


def _rotation_vector(R):
    """Return axis-angle vector for a rotation matrix."""
    cos_angle = float(np.clip((np.trace(R) - 1.0) * 0.5, -1.0, 1.0))
    angle = math.acos(cos_angle)
    if angle < 1e-9:
        return np.array([
            R[2, 1] - R[1, 2],
            R[0, 2] - R[2, 0],
            R[1, 0] - R[0, 1],
        ]) * 0.5
    if abs(math.pi - angle) < 1e-5:
        vals, vecs = np.linalg.eigh((R + np.eye(3)) * 0.5)
        axis = vecs[:, int(np.argmax(vals))]
        return axis * angle
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return axis * (angle / (2.0 * math.sin(angle)))


def rpy_to_matrix(roll, pitch, yaw):
    return _rpy_matrix((roll, pitch, yaw))


def matrix_to_quaternion(R):
    """Return geometry_msgs-compatible (x,y,z,w) quaternion."""
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=float)
    q /= np.linalg.norm(q)
    return q


MODE_FULL = "full"
MODE_AXIS = "position_axis"
MODE_POSITION = "position"
TOOL_AXES = {
    "+X": (1.0, 0.0, 0.0), "-X": (-1.0, 0.0, 0.0),
    "+Y": (0.0, 1.0, 0.0), "-Y": (0.0, -1.0, 0.0),
    "+Z": (0.0, 0.0, 1.0), "-Z": (0.0, 0.0, -1.0),
}


def angle_between(a, b):
    return math.atan2(float(np.linalg.norm(np.cross(a, b))), float(np.dot(a, b)))


def rotation_distance(Ra, Rb):
    return float(np.linalg.norm(_rotation_vector(Ra @ Rb.T)))


def quaternion_to_matrix(q):
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


@dataclass
class IKResult:
    success: bool
    joints: dict
    iterations: int
    position_error: float
    orientation_error: float
    message: str
    mode: str = MODE_FULL
    axis_error: float = 0.0


class RobotKinematics:
    def __init__(self, urdf_path, joint_names, root_link="world", tip_link="Link5",
                 limits=None, position_tolerance=0.002, orientation_tolerance=0.015,
                 max_iterations=250, damping=0.04, restarts=150, time_limit=6.0):
        self.joint_names = list(joint_names)
        self.root_link = root_link
        self.tip_link = tip_link
        self.limits = limits or {}
        self.position_tolerance = float(position_tolerance)
        self.orientation_tolerance = float(orientation_tolerance)
        self.max_iterations = int(max_iterations)
        self.damping = float(damping)
        self.restarts = int(restarts)
        self.time_limit = float(time_limit)
        root = ET.parse(urdf_path).getroot()
        joints = []
        for element in root.findall("joint"):
            parent = element.find("parent").get("link")
            child = element.find("child").get("link")
            origin = element.find("origin")
            axis_el = element.find("axis")
            joints.append({
                "name": element.get("name"),
                "type": element.get("type"),
                "parent": parent,
                "child": child,
                "xyz": _vec(origin.get("xyz") if origin is not None else None),
                "rpy": _vec(origin.get("rpy") if origin is not None else None),
                "axis": _vec(axis_el.get("xyz") if axis_el is not None else None, (1.0, 0.0, 0.0)),
            })
        self.chain = self._find_chain(joints)
        chain_names = [j["name"] for j in self.chain if j["type"] != "fixed"]
        if chain_names != self.joint_names:
            raise ValueError(f"URDF chain joints {chain_names} do not match configured joints {self.joint_names}")

    def _find_chain(self, joints):
        frontier = [(self.root_link, [])]
        visited = set()
        while frontier:
            link, path = frontier.pop(0)
            if link == self.tip_link:
                return path
            if link in visited:
                continue
            visited.add(link)
            for joint in joints:
                if joint["parent"] == link:
                    frontier.append((joint["child"], path + [joint]))
        raise ValueError(f"No URDF chain from {self.root_link} to {self.tip_link}")

    def forward(self, joint_values):
        T = np.eye(4)
        origins, axes = [], []
        for joint in self.chain:
            T = T @ _transform(joint["xyz"], joint["rpy"])
            if joint["type"] in ("revolute", "continuous"):
                axis_world = T[:3, :3] @ joint["axis"]
                axis_world /= max(np.linalg.norm(axis_world), 1e-12)
                origins.append(T[:3, 3].copy())
                axes.append(axis_world.copy())
                q = float(joint_values.get(joint["name"], 0.0))
                T_joint = np.eye(4)
                T_joint[:3, :3] = _axis_rotation(joint["axis"], q)
                T = T @ T_joint
        return T, origins, axes

    def jacobian(self, joint_values):
        T, origins, axes = self.forward(joint_values)
        p = T[:3, 3]
        J = np.zeros((6, len(self.joint_names)), dtype=float)
        for i, (origin, axis) in enumerate(zip(origins, axes)):
            J[:3, i] = np.cross(axis, p - origin)
            J[3:, i] = axis
        return J

    def solve_ik(self, target_position, target_rpy, seed, max_iterations=None,
                 mode=MODE_FULL, tool_axis="+Z"):
        """Damped least squares from the seed, then from deterministic random restarts.

        Only the constraints selected by ``mode`` are solved for. They are never
        relaxed: if they cannot be met, ``success`` is False.
        """
        if mode not in (MODE_FULL, MODE_AXIS, MODE_POSITION):
            raise ValueError(f"Unknown IK mode {mode!r}")
        target_p = np.asarray(target_position, dtype=float)
        rpy = np.asarray(target_rpy, dtype=float)
        if not (np.all(np.isfinite(target_p)) and np.all(np.isfinite(rpy))):
            raise ValueError("IK target contains NaN or infinity")
        target_R = rpy_to_matrix(*np.radians(rpy))
        lower = np.array([self.limits[n][0] for n in self.joint_names], dtype=float)
        upper = np.array([self.limits[n][1] for n in self.joint_names], dtype=float)
        start = np.clip([float(seed.get(n, 0.0)) for n in self.joint_names], lower, upper)
        rng = np.random.default_rng(0)
        best, best_score = None, float("inf")
        total = 0
        deadline = time.monotonic() + self.time_limit
        for attempt in range(self.restarts + 1):
            q = start if attempt == 0 else rng.uniform(lower, upper)
            result = self._descend(target_p, target_R, q, lower, upper,
                                   int(max_iterations or self.max_iterations),
                                   mode, TOOL_AXES[tool_axis])
            total += result.iterations
            if result.success:
                result.iterations = total
                return result
            ori = {MODE_FULL: result.orientation_error, MODE_AXIS: result.axis_error,
                   MODE_POSITION: 0.0}[mode]
            score = result.position_error + 0.3 * ori
            if score < best_score:
                best, best_score = result, score
            if time.monotonic() > deadline:
                break
        best.iterations = total
        return best

    def _descend(self, target_p, target_R, q, lower, upper, count, mode, local_axis):
        damping = self.damping
        checkpoint = float("inf")
        local_axis = np.asarray(local_axis, dtype=float)
        target_axis = target_R @ local_axis
        for iteration in range(1, count + 2):
            values = dict(zip(self.joint_names, (float(v) for v in q)))
            T, origins, axes = self.forward(values)
            R = T[:3, :3]
            ep = target_p - T[:3, 3]
            er = _rotation_vector(target_R @ R.T)
            axis = R @ local_axis
            axis_err = angle_between(axis, target_axis)
            pos_err = float(np.linalg.norm(ep))
            ori_err = float(np.linalg.norm(er))
            ok = pos_err <= self.position_tolerance and (
                mode == MODE_POSITION
                or (mode == MODE_FULL and ori_err <= self.orientation_tolerance)
                or (mode == MODE_AXIS and axis_err <= self.orientation_tolerance))
            # Abandon a start that has stopped improving; another one is cheaper.
            stalled = False
            if iteration % 25 == 0:
                residual = pos_err + 0.3 * {MODE_FULL: ori_err, MODE_AXIS: axis_err,
                                            MODE_POSITION: 0.0}[mode]
                stalled = residual > 0.9 * checkpoint
                checkpoint = residual
            if ok or stalled or iteration > count:
                message = "IK converged" if ok else (
                    "No solution found within tolerances. This does not prove the target is "
                    "unreachable: it may be, or the search may have missed it")
                return IKResult(ok, values, min(iteration, count), pos_err, ori_err,
                                message, mode, axis_err)
            J = np.zeros((6, len(self.joint_names)))
            for i, (origin, a) in enumerate(zip(origins, axes)):
                J[:3, i] = np.cross(a, T[:3, 3] - origin)
                J[3:, i] = a
            if mode == MODE_FULL:
                error = np.concatenate((ep, 0.3 * er))
                J[3:] *= 0.3
            elif mode == MODE_AXIS:
                cross = np.cross(axis, target_axis)
                norm = np.linalg.norm(cross)
                if norm > 1e-9:
                    ea = cross / norm * axis_err
                elif axis_err > 1.0:  # exactly opposite: pick any perpendicular
                    perp = np.cross(axis, (1.0, 0.0, 0.0) if abs(axis[0]) < 0.9 else (0.0, 1.0, 0.0))
                    ea = perp / np.linalg.norm(perp) * math.pi
                else:
                    ea = np.zeros(3)
                error = np.concatenate((ep, 0.3 * ea))
                J[3:] = 0.3 * (np.eye(3) - np.outer(axis, axis)) @ J[3:]
            else:
                error, J = ep, J[:3]
            # A joint at a limit that is pushed further out is frozen and the step
            # recomputed, so the other joints take over instead of stalling.
            free = np.ones(len(q), dtype=bool)
            dq = np.zeros(len(q))
            while free.any():
                Jf = J[:, free]
                dq[:] = 0.0
                dq[free] = Jf.T @ np.linalg.solve(
                    Jf @ Jf.T + damping**2 * np.eye(len(error)), error)
                blocked = free & (((q <= lower + 1e-9) & (dq < 0)) | ((q >= upper - 1e-9) & (dq > 0)))
                if not blocked.any():
                    break
                free &= ~blocked
                dq[blocked] = 0.0
            max_step = float(np.max(np.abs(dq)))
            if max_step > 0.18:
                dq *= 0.18 / max_step
            q = np.clip(q + dq, lower, upper)
            if np.linalg.norm(dq) < 1e-8:
                damping = min(damping * 2.0, 0.5)

    def pose_dict(self, joint_values):
        T, _, _ = self.forward(joint_values)
        R = T[:3, :3]
        pitch = math.atan2(-R[2, 0], math.sqrt(R[0, 0]**2 + R[1, 0]**2))
        if abs(math.cos(pitch)) > 1e-8:
            roll = math.atan2(R[2, 1], R[2, 2])
            yaw = math.atan2(R[1, 0], R[0, 0])
        else:
            roll = math.atan2(-R[1, 2], R[1, 1])
            yaw = 0.0
        return {
            "position": T[:3, 3].copy(),
            "rpy": np.degrees([roll, pitch, yaw]),
            "quaternion": matrix_to_quaternion(R),
            "matrix": T,
        }
