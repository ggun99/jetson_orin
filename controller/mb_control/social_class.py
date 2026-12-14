import numpy as np
from scipy.spatial.transform import Rotation as R

class HumanFollowingTarget:
    """
    Social-force + admittance target generator as a plain Python class.

    XY:
- F_follow: maintain a reference distance from the human hand.
- F_obs: repel the target from obstacle points.

    Z:
- F_interaction: track the human hand height plus a configurable offset.

    The class does not create a ROS2 node, subscriptions, publishers, or timers.
    Call update(...) at your desired control rate and use the returned target
    position in your existing controller.
    """

    def __init__(
        self,
        EE_pos,
        hand_position=None,
        obstacles_position=None,
        *,
        k_d=0.5,
        d_ref=0.5,
        k_o=1.5,
        obs_dist_threshold=0.4,
        obs_cutoff_distance=1.2,
        k_z=1.0,
        z_offset=0.0,
        M=(0.1, 0.1, 0.1),
        D=(1.0, 1.0, 1.0),
        max_acceleration=(1.0, 1.0, 0.5),
        max_velocity=(0.25, 0.25, 0.15),
    ):
        """
        Args:
            EE_pos: 4x4 homogeneous transform of the initial EE pose.
            hand_position: optional initial hand position [x, y, z].
            obstacles_position: optional obstacle points, shape (N, 3).
            M, D: virtual admittance mass and damping, per axis.
            max_acceleration, max_velocity: per-axis target limits.
        """
        EE_pos = np.asarray(EE_pos, dtype=float)
        if EE_pos.shape != (4, 4):
            raise ValueError("EE_pos must be a 4x4 homogeneous transformation matrix.")

        self.target_position = EE_pos[:3, 3].copy()
        self.target_velocity = np.zeros(3, dtype=float)
        self.target_rotation = EE_pos[:3, :3].copy()

        self.hand_position = self._as_xyz(hand_position)
        self.obstacles_position = self._as_points(obstacles_position)

        self.k_d = float(k_d)
        self.d_ref = float(d_ref)
        self.k_o = float(k_o)
        self.obs_dist_threshold = float(obs_dist_threshold)
        self.obs_cutoff_distance = float(obs_cutoff_distance)

        self.k_z = float(k_z)
        self.z_offset = float(z_offset)

        self.M = np.asarray(M, dtype=float).reshape(3)
        self.D = np.asarray(D, dtype=float).reshape(3)
        self.max_acceleration = np.asarray(max_acceleration, dtype=float).reshape(3)
        self.max_velocity = np.asarray(max_velocity, dtype=float).reshape(3)

        if np.any(self.M <= 0):
            raise ValueError("All admittance mass values in M must be positive.")
        if self.obs_dist_threshold <= 0:
            raise ValueError("obs_dist_threshold must be positive.")

    @staticmethod
    def _as_xyz(value):
        if value is None:
            return None
        arr = np.asarray(value, dtype=float).reshape(-1)
        if arr.size < 3:
            raise ValueError("Position must contain at least x, y, z.")
        return arr[:3].copy()

    @staticmethod
    def _as_points(value):
        if value is None:
            return np.empty((0, 3), dtype=float)
        arr = np.asarray(value, dtype=float)
        if arr.size == 0:
            return np.empty((0, 3), dtype=float)
        return arr.reshape(-1, 3).copy()

    @staticmethod
    def _normalize(vector):
        vector = np.asarray(vector, dtype=float)
        norm = np.linalg.norm(vector)
        if np.isclose(norm, 0.0):
            raise ValueError("Zero-length vector cannot be normalized.")
        return vector / norm

    def set_hand_position(self, hand_position):
        """Update the latest human hand position [x, y, z]."""
        self.hand_position = self._as_xyz(hand_position)

    def set_obstacles_position(self, obstacles_position):
        """Update obstacle points as an array with shape (N, 3)."""
        self.obstacles_position = self._as_points(obstacles_position)

    def set_target_pose(self, T_cur):
        """
        Update the target pose with a 4x4 homogeneous transform.

        The target position and rotation are updated, but the target velocity is
        not changed.
        """
        T_cur = np.asarray(T_cur, dtype=float)
        if T_cur.shape != (4, 4):
            raise ValueError("T_cur must be a 4x4 homogeneous transformation matrix.")
        self.target_position = T_cur[:3, 3].copy()
        self.target_rotation = T_cur[:3, :3].copy()

    def svd_ori(self, cable_points):
        # 1. 데이터 확인
        if len(cable_points) == 0 and self.hand_position is None:
            print("[Warning] No data available to plot SVD.")
            return R.from_matrix(self.target_rotation).as_quat()

        cable_len = len(cable_points)
        total_points = np.vstack([cable_points, self.hand_position[None, :]]) if self.hand_position is not None else cable_points
        
        # 2. 데이터 중심화 및 SVD 투영
        centroid = total_points.mean(axis=0)
        centered_points = total_points - centroid

        U, S, Vt = np.linalg.svd(centered_points, full_matrices=False)
        # 두 주성분 벡터 (2D 평면의 기저)
        pc1 = Vt[0, :]
        pc2 = Vt[1, :]
        # 세 번째 주성분 벡터 (평면의 법선 벡터 -> y_axis로 사용)
        pc3 = Vt[2, :]

        if pc3 is not None:
            # predicted_centered_3d = self.target_position
            predicted_position_3d = self.target_position

            z_vec = self.hand_position - predicted_position_3d
            z_vec_norm = z_vec / np.linalg.norm(z_vec)

            z_axis_3d = z_vec_norm
            y_axis_3d = pc3
            x_axis_3d = np.cross(z_axis_3d, y_axis_3d)
            x_axis_3d = x_axis_3d / np.linalg.norm(x_axis_3d)
            
            rotation_matrix = np.column_stack([
                self._normalize(-x_axis_3d),
                self._normalize(y_axis_3d),
                self._normalize(z_axis_3d),
            ])
            quat = R.from_matrix(rotation_matrix).as_quat()
        else:
            quat = R.from_matrix(self.target_rotation).as_quat()
            
        return quat
    
    def social(self):
        """
        Calculate the combined force [Fx, Fy, Fz].

        Fx, Fy = F_follow_xy + F_obs_xy
        Fz     = F_interaction_z
        """
        if self.hand_position is None:
            return np.zeros(3, dtype=float)

        # XY following force: only x and y are used in the distance.
        target_xy = self.target_position[:2]
        hand_xy = self.hand_position[:2]
        target_from_hand = target_xy - hand_xy
        dist_hand = float(np.linalg.norm(target_from_hand))

        if dist_hand > 1e-8:
            direction_hand_to_target = target_from_hand / dist_hand
        else:
            direction_hand_to_target = np.array([0.0, 0.0], dtype=float)

        F_follow_xy = (
            -self.k_d * (dist_hand - self.d_ref) * direction_hand_to_target
        )

        # XY obstacle repulsion.
        F_obs_xy = np.zeros(2, dtype=float)
        for obstacle in self.obstacles_position:
            obstacle_delta = target_xy - obstacle[:2]
            dist_obs = float(np.linalg.norm(obstacle_delta))

            if dist_obs > 1e-8:
                direction_obstacle_to_target = obstacle_delta / dist_obs
            else:
                direction_obstacle_to_target = np.array([1.0, 0.0], dtype=float)

            if dist_obs <= self.obs_cutoff_distance:
                magnitude = self.k_o * np.exp(
                    -dist_obs / self.obs_dist_threshold
                )
                F_obs_xy += magnitude * direction_obstacle_to_target

        # Z interaction: move toward the hand height plus an optional offset.
        z_ref = self.hand_position[2] + self.z_offset
        F_interaction_z = self.k_z * (z_ref - self.target_position[2])

        F = np.zeros(3, dtype=float)
        F[:2] = F_follow_xy + F_obs_xy
        F[2] = F_interaction_z
        print(f"F_follow_xy: {F_follow_xy}, F_obs_xy: {F_obs_xy}, F_interaction_z: {F_interaction_z}")
        return F

    def update(self, dt, hand_position=None, obstacles_position=None, T_cur=None):
        """
        Advance the admittance by dt seconds and return a copy of target_position.

        Pass the latest hand_position and/or obstacles_position on each call,
        or update them beforehand using the setter methods.
        """
        dt = float(dt)
        if dt <= 0:
            raise ValueError("dt must be positive.")

        if hand_position is not None:
            self.set_hand_position(hand_position)
        if obstacles_position is not None:
            self.set_obstacles_position(obstacles_position)
        if T_cur is not None:
            self.set_target_pose(T_cur)

        F = self.social()

        acceleration = (F - self.D * self.target_velocity) / self.M
        acceleration = np.clip(
            acceleration, -self.max_acceleration, self.max_acceleration
        )

        self.target_velocity += acceleration * dt
        self.target_velocity = np.clip(
            self.target_velocity, -self.max_velocity, self.max_velocity
        )
        self.target_position += self.target_velocity * dt

        return self.target_position.copy()

    def get_target_position(self):
        """Return the current target position [x, y, z]."""
        return self.target_position.copy()

    def get_target_velocity(self):
        """Return the current target velocity [vx, vy, vz]."""
        return self.target_velocity.copy()