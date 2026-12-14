#!/usr/bin/env python3
import os
import sys
import time
from math import atan2

import cvxpy as cp
import numpy as np
import rclpy
import roboticstoolbox as rtb
import rtde_control
import rtde_receive
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import PointCloud
from spatialmath import SE3, base
from std_msgs.msg import Bool, Int32

from butter import RealtimeButterworthFilter
from robot_geometry import (
    get_mobile_base_points,
    get_ur5e_fk_chain_manual,
    get_ur5e_frame_correction,
    get_ur5e_link_names,
    get_ur5e_link_points,
)


class WaypointQPController(Node):
    """
    QP-based mobile-manipulator controller with waypoint handshaking.

    - Subscribes target waypoint from /hand_pose (published by str_trj_real.py)
    - Runs QP tracking every control tick
    - Publishes /next_waypoint_trigger=True only when EE is stably near target
    - Waits for /current_waypoint update before allowing next trigger
    """

    def __init__(self):
        super().__init__("waypoint_qp_controller")

        self.robot_ip = "192.160.0.102"
        try:
            self.rtde_c = rtde_control.RTDEControlInterface(self.robot_ip)
            self.rtde_r = rtde_receive.RTDEReceiveInterface(self.robot_ip)
            self.get_logger().info(f"Connected to UR robot at {self.robot_ip}")
        except Exception as exc:
            self.get_logger().error(f"Failed to connect UR robot: {exc}")
            raise

        self.ur5e_robot = rtb.models.UR5()
        self.n_dof = 8  # base(2) + arm(6)
        self.dt = 0.05

        self.qdlim = np.array([0.15] * self.n_dof, dtype=float)
        self.qdlim[0] = 0.05  # base yaw
        self.qdlim[1] = 0.05  # base forward
        self.d_safe = 0.10
        self.d_influence = 1.00
        self.obstacle_radius = 0.25

        self.w1 = 0.2  # manipulability
        self.w2 = 0.5  # heading alignment
        self.w3 = 0.3  # collision gradient
        self.w4 = 0.2  # visual alignment to target direction

        self.lambda_h_a_param = 0.3

        self.ur5e_link_points = get_ur5e_link_points()
        self.mobile_base_points = get_mobile_base_points()
        self.ur5e_frame_correction = get_ur5e_frame_correction()
        self.ur5e_link_names = get_ur5e_link_names()

        self.base_position = None
        self.base_quaternion = None
        self.target_position = None
        self.target_quaternion = None
        self.obstacles_positions = None
        self.cable_points = []
        self.q = np.zeros(self.n_dof, dtype=float)

        self.ee_rotation_locked = False
        self.ee_rotation_matrix = np.eye(3)

        self.current_waypoint_id = -1
        self.last_triggered_waypoint_id = -1
        self.awaiting_new_waypoint = False
        self.trajectory_completed = False

        self.target_reached_threshold = 0.10
        self.target_reached_debounce_time = 0.6
        self.target_reached_time = None
        self._last_log_times = {}

        self.butter_base_x = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=30.0)
        self.butter_base_y = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=30.0)
        self.butter_base_z = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=30.0)
        self.butter_target_x = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=15.0)
        self.butter_target_y = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=15.0)
        self.butter_target_z = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=15.0)
        self.cable_filter = [
            RealtimeButterworthFilter(order=1, cutoff=3.0, fs=15.0),
            RealtimeButterworthFilter(order=1, cutoff=10.0, fs=30.0),
            RealtimeButterworthFilter(order=1, cutoff=10.0, fs=30.0),
        ]

        self.base_pose_sub = self.create_subscription(
            PoseStamped, "/robot/pose", self.set_base_position, 10
        )
        self.target_pose_sub = self.create_subscription(
            PoseStamped, "/hand_pose", self.set_target_position, 10
        )
        self.cable_sub = self.create_subscription(
            PointCloud, "/pointcloud", self.set_cable_positions, 10
        )
        self.obstacle_sub = self.create_subscription(
            PoseStamped, "/obstacle/pose", self.set_obstacle_position, 10
        )

        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.current_waypoint_sub = self.create_subscription(
            Int32, "/current_waypoint", self.current_waypoint_callback, latched_qos
        )
        self.trajectory_done_sub = self.create_subscription(
            Bool, "/trajectory_completed", self.trajectory_completed_callback, latched_qos
        )

        self.base_cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.next_waypoint_pub = self.create_publisher(Bool, "/next_waypoint_trigger", 10)

        self.control_timer = self.create_timer(self.dt, self.control_step)
        self.get_logger().info("Waypoint QP bridge node started")

    def _throttled_info(self, key: str, message: str, period_sec: float = 2.0):
        now = time.time()
        last = self._last_log_times.get(key, 0.0)
        if now - last >= period_sec:
            self.get_logger().info(message)
            self._last_log_times[key] = now

    def set_base_position(self, msg: PoseStamped):
        x = self.butter_base_x.update(msg.pose.position.x)
        y = self.butter_base_y.update(msg.pose.position.y)
        z = self.butter_base_z.update(msg.pose.position.z)

        self.base_position = np.array([x, y, z], dtype=float)
        self.base_quaternion = np.array(
            [
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ],
            dtype=float,
        )

    def set_target_position(self, msg: PoseStamped):
        tx = self.butter_target_x.update(msg.pose.position.x)
        ty = self.butter_target_y.update(msg.pose.position.y)
        tz = self.butter_target_z.update(msg.pose.position.z)

        self.target_position = np.array([tx, ty, tz], dtype=float)
        self.target_quaternion = np.array(
            [
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ],
            dtype=float,
        )

    def set_cable_positions(self, msg: PointCloud):
        self.cable_points = []
        data = msg.points
        for point in data:
            raw_point = np.array([point.x, point.y, point.z], dtype=float)
            self.cable_points.append(raw_point)

    def set_obstacle_position(self, msg: PoseStamped):
        self.obstacles_positions = np.array(
            [[msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]], dtype=float
        )

    def current_waypoint_callback(self, msg: Int32):
        if msg.data != self.current_waypoint_id:
            self.current_waypoint_id = msg.data
            self.awaiting_new_waypoint = False
            self.target_reached_time = None
            self.get_logger().info(f"Waypoint updated: {self.current_waypoint_id}")

    def trajectory_completed_callback(self, msg: Bool):
        self.trajectory_completed = bool(msg.data)
        if self.trajectory_completed:
            self.get_logger().info("Trajectory publisher reports completion")

    def compute_dynamic_robot_collision_points(self):
        if self.base_position is None or self.base_quaternion is None:
            return None, 0, 0

        collision_points_world = []

        t_sb = np.eye(4)
        t_sb[0:3, 3] = self.base_position
        t_sb[:3, :3] = R.from_quat(self.base_quaternion).as_matrix()

        t_b0 = np.eye(4)
        t_b0[0, 3] = 0.1315
        t_b0[2, 3] = 0.0

        for point in self.mobile_base_points:
            p_world = t_sb @ np.append(point, 1.0)
            collision_points_world.append(p_world[:3])
        num_mobile = len(collision_points_world)

        num_mani = 0
        fk_chain = get_ur5e_fk_chain_manual(self.q[2:])
        for i, link_name in enumerate(self.ur5e_link_names):
            if i < len(fk_chain):
                t_0i = fk_chain[i]
            else:
                t_0i = fk_chain[-1] if len(fk_chain) > 0 else np.eye(4)

            t_si = t_sb @ t_b0 @ self.ur5e_frame_correction @ t_0i
            if link_name in self.ur5e_link_points:
                for point in self.ur5e_link_points[link_name]:
                    p_world = t_si @ np.append(point, 1.0)
                    collision_points_world.append(p_world[:3])
                    num_mani += 1

        return collision_points_world, num_mobile, num_mani

    def get_nearest_obstacle_distance(self, position, obstacles, obstacle_radius):
        if obstacles is None or len(obstacles) == 0:
            return None, None, None

        distances = []
        directions = []
        for obs in obstacles:
            obs_flat = np.array(obs, dtype=float).copy()
            obs_flat[2] = position[2]
            d_vec = np.array(position, dtype=float) - obs_flat
            norm = np.linalg.norm(d_vec)
            if norm < 1e-9:
                directions.append(np.array([1.0, 0.0, 0.0]))
                distances.append(-obstacle_radius)
            else:
                directions.append(d_vec / norm)
                distances.append(norm - obstacle_radius)

        idx = int(np.argmin(distances))
        return distances, idx, directions[idx]

    def maybe_trigger_next_waypoint(self, current_ee_position):
        if self.trajectory_completed:
            self._throttled_info("gate_done", "Trigger gate blocked: trajectory already completed")
            return
        if self.target_position is None:
            self._throttled_info("gate_no_target", "Trigger gate blocked: target_position is None")
            return
        if self.current_waypoint_id < 0:
            self._throttled_info("gate_no_wp", "Trigger gate blocked: current_waypoint not received yet")
            return
        if self.awaiting_new_waypoint:
            self._throttled_info("gate_await_wp", "Trigger gate blocked: waiting for next waypoint id update")
            return

        distance = float(np.linalg.norm(current_ee_position - self.target_position))
        self._throttled_info("dist", f"Distance to target: {distance:.4f} m", period_sec=0.5)

        if distance < self.target_reached_threshold:
            if self.target_reached_time is None:
                self.target_reached_time = time.time()
                self._throttled_info("reach_start", "Inside threshold, starting debounce timer", period_sec=0.5)
                return

            if time.time() - self.target_reached_time >= self.target_reached_debounce_time:
                if self.last_triggered_waypoint_id != self.current_waypoint_id:
                    msg = Bool()
                    msg.data = True
                    self.next_waypoint_pub.publish(msg)
                    self.last_triggered_waypoint_id = self.current_waypoint_id
                    self.awaiting_new_waypoint = True
                    self.target_reached_time = None
                    self.get_logger().info(
                        f"Triggered next waypoint from waypoint {self.current_waypoint_id}"
                    )
        else:
            self.target_reached_time = None

    def build_obstacle_constraints(self, j_mb_v, j_a_e, xform_pose, num_mobile):
        num_points = len(xform_pose)
        if num_points == 0 or self.obstacles_positions is None:
            return np.zeros((0, self.n_dof + 6)), np.zeros(0), np.zeros(self.n_dof + 6), 0.0

        a_mat = np.zeros((num_points, self.n_dof + 6))
        b_vec = np.zeros(num_points)

        min_dist_list = []
        g_vec_list = []
        for pose in xform_pose:
            distances, _, g_vec = self.get_nearest_obstacle_distance(
                pose, self.obstacles_positions[:, :3], self.obstacle_radius
            )
            if distances is None:
                min_dist_list.append(np.inf)
                g_vec_list.append(np.zeros(3))
            else:
                min_dist_list.append(float(np.min(distances)))
                g_vec_list.append(np.array(g_vec, dtype=float))

        link1_len = num_mobile + len(self.ur5e_link_points["shoulder"])
        link2_len = link1_len + len(self.ur5e_link_points["upper_arm"])
        link3_len = link2_len + len(self.ur5e_link_points["forearm"])
        link4_len = link3_len + len(self.ur5e_link_points["wrist_1"])
        link5_len = link4_len + len(self.ur5e_link_points["wrist_2"])

        j_dj = np.zeros(self.n_dof + 6)
        w_p_sum = 0.0

        for i in range(num_points):
            g_vec = g_vec_list[i]
            if np.linalg.norm(g_vec) < 1e-9:
                continue
            g_vec = g_vec / np.linalg.norm(g_vec)

            if i < num_mobile:
                j_mb_arm_v = j_mb_v
            elif i < link1_len:
                j_mb_arm_v = np.hstack([np.zeros((3, 2)), j_a_e[:3, :]])
            elif i < link2_len:
                j_mb_arm_v = np.hstack([np.zeros((3, 3)), j_a_e[:3, 1:]])
            elif i < link3_len:
                j_mb_arm_v = np.hstack([np.zeros((3, 4)), j_a_e[:3, 2:]])
            elif i < link4_len:
                j_mb_arm_v = np.hstack([np.zeros((3, 5)), j_a_e[:3, 3:]])
            elif i < link5_len:
                j_mb_arm_v = np.hstack([np.zeros((3, 6)), j_a_e[:3, 4:]])
            else:
                j_mb_arm_v = np.hstack([np.zeros((3, 7)), j_a_e[:3, 5:]])

            d_dot = (-g_vec) @ j_mb_arm_v
            a_mat[i, : self.n_dof] = d_dot
            b_vec[i] = (min_dist_list[i] - self.d_safe) / (self.d_influence - self.d_safe)

            if min_dist_list[i] < self.d_safe:
                w_p = (self.d_influence - min_dist_list[i]) / (self.d_influence - self.d_safe)
            else:
                w_p = 1.0

            j_dj[: self.n_dof] += d_dot * w_p
            w_p_sum += abs(w_p)

        if w_p_sum < 1e-9:
            j_c = np.zeros(self.n_dof + 6)
            min_distance = np.inf
        else:
            min_distance = float(np.min(min_dist_list))
            lambda_max = 5.0
            if min_distance <= self.d_influence:
                lambda_c = (
                    lambda_max
                    / (self.d_influence - self.d_safe) ** 2
                    * (min_distance - self.d_influence) ** 2
                )
            else:
                lambda_c = 0.0
            j_c = lambda_c * j_dj / w_p_sum

        return a_mat, b_vec, j_c, min_distance

    def control_step(self):
        if self.base_position is None or self.base_quaternion is None or self.target_position is None:
            return

        try:
            t_start = self.rtde_c.initPeriod()
        except Exception:
            t_start = None

        current_joint_positions = self.rtde_r.getActualQ()
        self.q = np.zeros(self.n_dof, dtype=float)
        self.q[2:] = np.array(current_joint_positions, dtype=float)

        robot_collision_points, num_mobile, _ = self.compute_dynamic_robot_collision_points()
        if robot_collision_points is None:
            return

        xform_pose = [np.array(p, dtype=float) for p in robot_collision_points]
        for p in self.cable_points:
            xform_pose.append(np.array(p, dtype=float))

        t_sb = np.eye(4)
        t_sb[0:3, 3] = self.base_position
        t_sb[:3, :3] = R.from_quat(self.base_quaternion).as_matrix()

        t_b0 = np.eye(4)
        t_b0[0, 3] = 0.1015

        t_0e = self.ur5e_robot.fkine(self.q[2:]).A
        t_be = t_b0 @ t_0e
        t_cur = t_sb @ t_be

        current_ee_position = t_cur[:3, 3]
        self.maybe_trigger_next_waypoint(current_ee_position)

        if not self.ee_rotation_locked:
            self.ee_rotation_matrix = t_cur[:3, :3].copy()
            self.ee_rotation_locked = True

        t_sd = np.eye(4)
        t_sd[:3, :3] = self.ee_rotation_matrix
        t_sd[:3, 3] = self.target_position

        direction_unit_vector = self.target_position - current_ee_position
        direction_norm = np.linalg.norm(direction_unit_vector)
        if direction_norm < 1e-9:
            direction_unit_vector = np.array([1.0, 0.0, 0.0])
        else:
            direction_unit_vector = direction_unit_vector / direction_norm

        sight_vec = t_cur[:3, 0]
        sight_vec = sight_vec / np.linalg.norm(sight_vec)
        theta = np.arccos(np.clip(float(np.dot(direction_unit_vector, sight_vec)), -1.0, 1.0))

        t_bd = np.linalg.inv(t_sb) @ t_sd
        h_current = SE3(t_be)
        h_desired = SE3(t_bd)

        f = np.array(
            [
                [0.0, 1.0],
                [0.0, 0.0],
                [0.0, 0.0],
                [0.0, 0.0],
                [0.0, 0.0],
                [1.0, 0.0],
            ]
        )

        j_p = base.tr2adjoint(t_be.T) @ f
        j_a_e = base.tr2adjoint(t_be.T) @ self.ur5e_robot.jacob0(self.q[2:])
        j_mb = np.hstack((j_p, j_a_e))
        j_mb_v = j_mb[:3, :]
        j_mb_w = j_mb[3:, :]

        t_error = np.linalg.inv(h_current.A) @ h_desired.A
        et = np.sum(np.abs(t_error[:3, -1]))
        print(f"Position error magnitude: {et:.6f} m")

        q_mat = np.eye(self.n_dof + 6)
        q_mat[:2, :2] *= 1.0 / max(et * 1000.0, 1e-6)
        q_mat[self.n_dof :, self.n_dof :] = (1.0 / max(et, 1e-6)) * np.eye(6)

        h_tensor = np.zeros((self.n_dof - 2, 6, self.n_dof - 2))
        for j in range(self.n_dof - 2):
            for i in range(j, self.n_dof - 2):
                h_tensor[j, :3, i] = np.cross(j_mb_w[:, j], j_mb_v[:, i])
                h_tensor[j, 3:, i] = np.cross(j_mb_w[:, j], j_mb_w[:, i])
                if i != j:
                    h_tensor[i, :3, j] = h_tensor[j, :3, i]
                    h_tensor[i, 3:, j] = h_tensor[j, 3:, i]

        j_a = self.ur5e_robot.jacob0(self.q[2:])
        m_mat = j_a @ j_a.T
        m_det = np.linalg.det(m_mat)
        m_t = np.sqrt(max(m_det, 0.0))

        if np.linalg.matrix_rank(m_mat) < j_a.shape[0]:
            jj_inv = np.linalg.pinv(m_mat)
        else:
            jj_inv = np.linalg.inv(m_mat)

        j_m = np.zeros((self.n_dof - 2, 1))
        for i in range(self.n_dof - 2):
            c_mat = j_a @ np.transpose(h_tensor[i, :, :])
            j_m[i, 0] = m_t * np.transpose(c_mat.flatten("F")) @ jj_inv.flatten("F")

        a_mat, b_vec, c3, _ = self.build_obstacle_constraints(
            j_mb_v, j_a_e, xform_pose, num_mobile
        )

        c1 = np.concatenate((np.zeros(2), -j_m.reshape(self.n_dof - 2), np.zeros(6)))

        try:
            b_te = self.ur5e_robot.fkine(self.q[2:], include_base=False).A
            theta_e = atan2(b_te[1, -1], b_te[0, -1])
            c2 = np.zeros(self.n_dof + 6)
            c2[0] = -5.0 * theta_e
        except Exception:
            c2 = np.zeros(self.n_dof + 6)

        j_h = np.zeros(self.n_dof + 6)
        j_mb_w_h = direction_unit_vector @ j_mb_w
        lambda_h = self.lambda_h_a_param * max(abs(theta), 1e-6)
        j_h[: self.n_dof] = lambda_h * j_mb_w_h
        c4 = j_h

        c_vec = self.w1 * c1 + self.w2 * c2 + self.w3 * c3 + self.w4 * c4

        j_full = np.c_[j_mb, np.eye(6) * 2.0]

        err_vec = np.zeros(6)
        err_vec[:3] = t_error[:3, -1]
        err_vec[3:] = base.tr2rpy(t_error, unit="rad", order="zyx", check=False)

        v = np.eye(6) @ err_vec

        lb = -np.r_[self.qdlim[: self.n_dof], 10.0 * np.ones(6)]
        ub = np.r_[self.qdlim[: self.n_dof], 10.0 * np.ones(6)]

        x_var = cp.Variable(self.n_dof + 6)
        objective = cp.Minimize(0.5 * cp.quad_form(x_var, q_mat) + c_vec.T @ x_var)

        constraints = [
            x_var >= lb,
            x_var <= ub,
            j_full @ x_var == v,
        ]
        if a_mat.shape[0] > 0:
            constraints.append(a_mat @ x_var <= b_vec)

        prob = cp.Problem(objective, constraints)
        prob.solve(solver=cp.CLARABEL, warm_start=True, verbose=False)

        if x_var.value is None:
            self.get_logger().warn("QP failed, sending zero velocity this cycle")
            qd = np.zeros(self.n_dof + 6)
        else:
            qd = np.array(x_var.value, dtype=float)

        # Keep robot still once fully completed.
        if self.trajectory_completed:
            qd[: self.n_dof] *= 0.0

        base_w = float(qd[0])
        base_v = float(qd[1])
        arm_qd = qd[2:8]

        twist = Twist()
        twist.linear.x = base_v
        twist.angular.z = base_w
        self.base_cmd_pub.publish(twist)

        try:
            self.rtde_c.speedJ(arm_qd.tolist(), 0.2, self.dt)
        except Exception as exc:
            self.get_logger().warn(f"speedJ failed: {exc}")

        if t_start is not None:
            try:
                self.rtde_c.waitPeriod(t_start)
            except Exception:
                pass

    def stop_robot(self):
        try:
            self.rtde_c.speedStop()
        except Exception:
            pass
        try:
            self.rtde_c.stopScript()
        except Exception:
            pass


if __name__ == "__main__":
    rclpy.init()
    node = None

    try:
        node = WaypointQPController()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f"Fatal error: {exc}")
    finally:
        if node is not None:
            node.stop_robot()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
