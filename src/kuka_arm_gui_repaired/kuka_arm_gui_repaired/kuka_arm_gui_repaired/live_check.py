"""Read-only diagnostics against a running move_group. Never moves the robot.

Compares local FK with /compute_fk, reproduces the old /compute_ik request next
to the repaired one, and prints both as `ros2 service call` commands.
"""
import sys

import numpy as np
import rclpy
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from sensor_msgs.msg import JointState

from kuka_arm_gui_repaired.kinematics.solver import quaternion_to_matrix, rotation_distance
from kuka_arm_gui_repaired.main import load_model


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("kuka_live_check")
    try:
        config, kin = load_model()
        names = kin.joint_names
        frame, link = config["robot"]["base_frame"], config["robot"]["end_effector_link"]
        states: list = []
        node.create_subscription(JointState, "/joint_states",
                                 lambda m: states.append(dict(zip(m.name, m.position))), 10)
        for _ in range(50):
            rclpy.spin_once(node, timeout_sec=0.1)
            if states:
                break
        if not states or not all(n in states[-1] for n in names):
            print("FAIL: no complete /joint_states")
            return 1
        current = {n: states[-1][n] for n in names}

        def call(kind, name, request):
            client = node.create_client(kind, name)
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(f"{name} is not available")
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
            if not future.done():
                raise RuntimeError(f"{name} timed out")
            return future.result()

        rng = np.random.default_rng(1)
        samples = [current] + [
            {n: float(rng.uniform(*kin.limits[n])) for n in names} for _ in range(20)]
        worst_p = worst_r = 0.0
        for joints in samples:
            request = GetPositionFK.Request()
            request.header.frame_id = frame
            request.fk_link_names = [link]
            request.robot_state.joint_state.name = names
            request.robot_state.joint_state.position = [joints[n] for n in names]
            response = call(GetPositionFK, "/compute_fk", request)
            if response.error_code.val != 1:
                print("FAIL: /compute_fk error", response.error_code.val)
                return 1
            pose = response.pose_stamped[0].pose
            mine = kin.pose_dict(joints)
            p = np.array([pose.position.x, pose.position.y, pose.position.z])
            q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
            worst_p = max(worst_p, float(np.linalg.norm(p - mine["position"])))
            worst_r = max(worst_r, rotation_distance(quaternion_to_matrix(q), mine["matrix"][:3, :3]))
        fk_ok = worst_p < 0.002 and worst_r < 0.02
        print(f"FK {'PASS' if fk_ok else 'FAIL'}: worst {worst_p*1000:.4f} mm, {worst_r:.6f} rad over {len(samples)} states")

        pose = kin.pose_dict(current)
        old = kin.solve_ik(np.round(pose["position"], 3), np.round(pose["rpy"], 3), current)
        cases = []
        if old.success:
            cases.append(("OLD (rounded position + solution orientation)", np.round(pose["position"], 3),
                          kin.pose_dict(old.joints)["quaternion"], current))
        cases.append(("NEW (exact FK pose, seeded)", pose["position"], pose["quaternion"], current))
        for label, position, quaternion, seed in cases:
            request = GetPositionIK.Request()
            ik = request.ik_request
            ik.group_name, ik.ik_link_name = config["robot"]["move_group"], link
            ik.pose_stamped.header.frame_id = frame
            target = ik.pose_stamped.pose
            target.position.x, target.position.y, target.position.z = map(float, position)
            (target.orientation.x, target.orientation.y,
             target.orientation.z, target.orientation.w) = map(float, quaternion)
            ik.robot_state.joint_state.name = names
            ik.robot_state.joint_state.position = [seed[n] for n in names]
            ik.robot_state.is_diff = True
            ik.avoid_collisions = True
            ik.timeout.sec = 1
            code = call(GetPositionIK, "/compute_ik", request).error_code.val
            print(f"\nIK {label}: error_code {code} ({'SUCCESS' if code == 1 else 'FAILED'})")
            pos = ", ".join(f"{k}: {float(v):.9f}" for k, v in zip("xyz", position))
            ori = ", ".join(f"{k}: {float(v):.9f}" for k, v in zip("xyzw", quaternion))
            print("ros2 service call /compute_ik moveit_msgs/srv/GetPositionIK "
                  f"\"{{ik_request: {{group_name: {ik.group_name}, ik_link_name: {link}, "
                  f"avoid_collisions: true, timeout: {{sec: 1}}, robot_state: {{is_diff: true, joint_state: "
                  f"{{name: [{', '.join(names)}], position: [{', '.join(f'{seed[n]:.9f}' for n in names)}]}}}}, "
                  f"pose_stamped: {{header: {{frame_id: {frame}}}, pose: {{position: {{{pos}}}, orientation: {{{ori}}}}}}}}}}}\"")
        return 0 if fk_ok else 1
    except Exception as exc:
        print("FAIL:", exc)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
