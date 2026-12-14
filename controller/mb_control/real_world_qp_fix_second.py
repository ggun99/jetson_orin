import numpy as np
from scipy.spatial.transform import Rotation as R
import scipy.interpolate
from math import atan2 as atan2
import qpsolvers as qp
from spatialmath import base, SE3
import roboticstoolbox as rtb
import matplotlib.pyplot as plt
import random
from cv2 import waitKey
import numpy as np
import rtde_control
import rtde_receive
import cvxpy as cp
import signal
import sys
import os

import rclpy
from rclpy.node import Node 
from geometry_msgs.msg import Twist, Pose, PoseStamped, Point
from sensor_msgs.msg import PointCloud
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

import time
from std_msgs.msg import Bool, Int32
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from butter import RealtimeButterworthFilter
from robot_geometry import (
    get_mobile_base_points,
    get_ur5e_fk_chain_manual,
    get_ur5e_frame_correction,
    get_ur5e_link_names,
    get_ur5e_link_points,
)
from pose_traj_generator import TrajectoryGenerator 

current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.abspath(os.path.join(current_dir, "../../../../")) 
sys.path.append(project_root)
from vp_sto.examples.vpsto_ros2_node_multiobs import Target_Pose_Pub

class QP_mbcontorller(Node):
    def __init__(self):
        super().__init__('mbcontroller')
        self.ROBOT_IP = '192.160.0.102'
        # RTDE 수신 객체 생성
        try:
            # RTDE Control Interface 초기화
            self.rtde_c = rtde_control.RTDEControlInterface(self.ROBOT_IP)
            # RTDE Receive Interface 초기화
            self.rtde_r = rtde_receive.RTDEReceiveInterface(self.ROBOT_IP)
            print(f"✅ UR 로봇 연결 성공 (IP: {self.ROBOT_IP})")
        except Exception as e:
            print(f"❌ UR 로봇 연결 실패: {e}")
            sys.exit(1)
        
        self.ur5e_robot = rtb.models.UR5()
        self.n_dof = 8 # base(2) + arm(6)
        self.base_position = self.create_subscription(PoseStamped, '/robot/pose', self.set_base_position, 10)
        self.cable_position = self.create_subscription(PointCloud, '/pointcloud', self.set_cable_positions, 10)
        self.target_position = self.create_subscription(PoseStamped, '/hand/pose', self.set_target_position, 10)
        self.obstacles_sub = self.create_subscription(PoseStamped, '/obstacle/pose', self.set_obstacle_position, 10)
        
        self.target_pose_pub_bool = False

        self.eta = 1
        self.qdlim = np.array([0.15]*8)
        self.qdlim[:1] = 0.16  # 베이스 조인트 속도 제한
        self.qdlim[1] = 0.1
        self.qlim = np.array([[-np.inf, -np.inf, -3.14159265, -3.14159265, -3.14159265, -3.14159265, -3.14159265, -3.14159265],
                               [ np.inf, np.inf, 3.14159265,  3.14159265,  3.14159265,  3.14159265,  3.14159265,  3.14159265]])
        self.H_desired = None
        # collision avoidance parameters
        self.d_safe = 0.1
        self.d_influence = 1.
        self.current_joint_positions = None
        self.q = None
        # self.num_points = 10
        self.obstacle_radius = 0.3
        self.lambda_max = 0.32
        self.dt = 0.05
        self.create_timer(0.1, self.QP_real)  # 20Hz
        self.scout_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        # self.ur5e_publisher = self.create_publisher(JointState, 'ur5e_vel', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        # 🚨 수정: X, Y, Z용 필터 인스턴스 3개 생성
        self.butter_x = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=30.0)
        self.butter_y = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=30.0)
        self.butter_z = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=30.0)
        self.butter_hand_x = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=15.0)
        self.butter_hand_y = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=15.0)
        self.butter_hand_z = RealtimeButterworthFilter(order=1, cutoff=3.0, fs=15.0)
        # Kalman filter (3D constant velocity) for hand_pose
        self.kf_initialized = False
        self.kf_x = np.zeros(6)          # state: [x,y,z, vx,vy,vz]
        self.kf_P = np.eye(6) * 0.05     # covariance
        self.kf_R = np.eye(3) * 0.01     # measurement noise (pos)
        self.kf_q_pos = 1e-4             # process noise pos
        self.kf_q_vel = 1e-3             # process noise vel
        self.human_last_time = None
        self.kf_gate_dist = 0.6          # m, gating threshold for outlier rejection
        self.cable_filter = [RealtimeButterworthFilter(order=1, cutoff=3.0, fs=15.0), RealtimeButterworthFilter(order=1, cutoff=10.0, fs=30.0), RealtimeButterworthFilter(order=1, cutoff=10.0, fs=30.0)]
        
        # RViz markers for mobile base and manipulator collision points
        self.marker_pub = self.create_publisher(MarkerArray, '/robot_collision_markers', 10)
        # publish markers at 10 Hz
        # self.create_timer(0.1, self.publish_collision_markers)
        self.g_vec_pub = self.create_publisher(Marker, '/g_vec_marker', 10)
        
        self.target_position = None
        self.target_quaternion = None
        self.obstacles_positions= None
        self.points_between= None
        self.base_quaternion= None
        # self.robot_collision_check= []
        self.lambda_h_a_param = 0.3
        self.w1 = 2.
        self.w2 = 2.
        self.w3 = 0.5
        self.w4 = 2.0
        self.ur5e_link_points = get_ur5e_link_points()
        self.mobile_base_points = get_mobile_base_points()
        self.ur5e_frame_correction = get_ur5e_frame_correction()
        self.ur5e_link_names = get_ur5e_link_names()
        self.cable_points = []
        
        # 궤적 추종 상태 변수 (수정됨)
        self.target_reached_threshold = 0.1  # 10cm 이내면 도달로 판단
        self.hand_reached_threshold = 0.3  # 30cm 이내면 도달로 판단
        self.target_reached = False
        self.current_waypoint_id = 0
        self.last_target_position = None  # 이전 목표 위치 저장
        self.target_reached_debounce_time = 0.5  # 도달 판정 후 1초 디바운스
        self.target_reached_time = None
        
        self.ee_rotation = False
        self.spiral_traj_poses = None

        # End effector 궤적 기록용
        self.base_trajectory = {'x': [], 'y': [], 'timestamps': []}
        self.ee_trajectory = {'x': [], 'y': [], 'timestamps': []}
        self.desired_trajectory = {'x': [], 'y': [], 'timestamps': []}
        self.last_desired_position = None
        self.start_time = time.time()
        self.obj_timestamps = []
        self.obj_total = []
        self.obj_Qterm = []
        self.obj_C1 = []
        self.obj_C2 = []
        self.obj_C3 = []
        self.obj_C4 = []
        
        self.problem_t = []
        self.entire_t = []

        self.target_threshold = 1.2  # 타겟 궤적 생성 기준 (1.5m)
        self.target_sub = self.create_subscription(PoseStamped, 'target/pose', self.target_callback, 10)
        self.target = None #np.array([5.0, 5.0, 0.5])  # 초기 목표 위치 설정
        self.gen_traj_bool = False
        self.generated = False
        self.current_pose_id = 0
        # self.waypoint_pub = self.create_publisher(Bool, '/next_waypoint_trigger', 10)
        print("🎯 사람 추종 시스템 초기화 완료")

    def publish_collision_markers(self, poses, num_mobile, cable_points=None):
        """Publish mobile_base_points and ur5e_link_points as MarkerArray in 'world' frame."""
        try:
            pts_world = poses
            if pts_world is None or len(pts_world) == 0:
                pts_world = []

            cable_points = cable_points if cable_points is not None else getattr(self, 'cable_points', [])
            ma = MarkerArray()
            now = self.get_clock().now().to_msg()
            lifetime = Duration(sec=0, nanosec=200_000_000)  # 0.2s
            scale = 0.05

            # mobile base points: first num_mobile entries (blue)
            for i in range(min(num_mobile, len(pts_world))):
                p = pts_world[i]
                m = Marker()
                m.header.stamp = now
                m.header.frame_id = 'world'
                m.ns = 'mobile_base_points'
                m.id = i
                m.type = Marker.SPHERE
                m.action = Marker.ADD
                m.pose.position.x = float(p[0])
                m.pose.position.y = float(p[1])
                m.pose.position.z = float(p[2])
                m.pose.orientation.w = 1.0
                m.scale.x = scale
                m.scale.y = scale
                m.scale.z = scale
                m.color.r = 0.0
                m.color.g = 0.2
                m.color.b = 1.0
                m.color.a = 0.9
                m.lifetime = lifetime
                ma.markers.append(m)

            # manipulator points: remaining entries (green)
            manip_start = min(num_mobile, len(pts_world))
            for j, idx in enumerate(range(manip_start, len(pts_world))):
                p = pts_world[idx]
                m = Marker()
                m.header.stamp = now
                m.header.frame_id = 'world'
                m.ns = 'manipulator_points'
                m.id = j
                m.type = Marker.SPHERE
                m.action = Marker.ADD
                m.pose.position.x = float(p[0])
                m.pose.position.y = float(p[1])
                m.pose.position.z = float(p[2])
                m.pose.orientation.w = 1.0
                m.scale.x = scale * 0.9
                m.scale.y = scale * 0.9
                m.scale.z = scale * 0.9
                m.color.r = 0.0
                m.color.g = 1.0
                m.color.b = 0.2
                m.color.a = 0.9
                m.lifetime = lifetime
                ma.markers.append(m)

            # cable points: separate namespace to inspect alignment independently
            for j, p in enumerate(cable_points):
                m = Marker()
                m.header.stamp = now
                m.header.frame_id = 'world'
                m.ns = 'cable_points'
                m.id = j
                m.type = Marker.SPHERE
                m.action = Marker.ADD
                m.pose.position.x = float(p[0])
                m.pose.position.y = float(p[1])
                m.pose.position.z = float(p[2])
                m.pose.orientation.w = 1.0
                m.scale.x = scale * 0.7
                m.scale.y = scale * 0.7
                m.scale.z = scale * 0.7
                m.color.r = 1.0
                m.color.g = 0.5
                m.color.b = 0.0
                m.color.a = 0.9
                m.lifetime = lifetime
                ma.markers.append(m)

            if len(ma.markers) > 0:
                self.marker_pub.publish(ma)
        except Exception as e:
            self.get_logger().warn(f"publish_collision_markers failed: {e}")

    def target_callback(self, msg):
        self.target = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
      
    def compute_dynamic_robot_collision_points(self):
        """현재 로봇 상태에서 모든 충돌 검사 점들의 월드 좌표 계산"""
        
        if self.base_position is None or self.base_quaternion is None:
            return None, 0, 0
        
        collision_points_world = []
        
        # 1. 모바일 베이스 변환 행렬
        T_sb = np.eye(4)
        T_sb[0,3] = self.base_position[0]
        T_sb[1,3] = self.base_position[1] 
        T_sb[2,3] = self.base_position[2] 
        T_sb[:3, :3] = R.from_quat(self.base_quaternion).as_matrix()
        
        # 2. 베이스에서 UR5e 베이스로의 변환
        T_b0 = np.eye(4)
        T_b0[0,3] = 0.1315
        T_b0[2,3] = 0.0
        
        # 3. 모바일 베이스 점들을 월드 좌표계로 변환
        for point in self.mobile_base_points:
            point_homogeneous = np.append(point, 1)
            point_world = T_sb @ point_homogeneous
            collision_points_world.append(point_world[:3])
        num_mobile = len(collision_points_world)
        # 4. UR5e 각 링크의 점들 변환
        num_mani = 0
        fk_chain = get_ur5e_fk_chain_manual(self.q[2:])
        for i, link_name in enumerate(self.ur5e_link_names):
            # use precomputed chain (T_0 = identity, T_1.. = after joint1, ...)
            if i < len(fk_chain):
                T_0i = fk_chain[i]
            else:
                T_0i = fk_chain[-1] if len(fk_chain) > 0 else np.eye(4)

            # 월드에서 i번째 링크로의 변환
            # T_si = T_sb @ T_b0 @ T_0i
            corr = self.ur5e_frame_correction
            T_si = T_sb @ T_b0 @ corr @ T_0i
            p_si = T_si[:3, 3]
            q_si = R.from_matrix(T_si[0:3,0:3]).as_quat()
            self.make_tf_msg(p_si, q_si, "world", f"link{i}")
            # 해당 링크의 충돌 점들을 월드 좌표계로 변환
            if link_name in self.ur5e_link_points:
                for point in self.ur5e_link_points[link_name]:
                    point_homogeneous = np.append(point, 1)
                    point_world = T_si @ point_homogeneous
                    collision_points_world.append(point_world[:3])
                    num_mani += 1

        return collision_points_world, num_mobile, num_mani


    def set_base_position(self, msg):
        buttered_x = self.butter_x.update(msg.pose.position.x)
        buttered_y = self.butter_y.update(msg.pose.position.y)
        buttered_z = self.butter_z.update(msg.pose.position.z)

        H_world_aruco = np.eye(4)
        H_world_aruco[0,3] = buttered_x #msg.position.x
        H_world_aruco[1,3] = buttered_y #msg.position.y
        H_world_aruco[2,3] = buttered_z #msg.position.z
        H_world_aruco[:3, :3] = R.from_quat([msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w]).as_matrix()
        # H_aruco_base = np.eye(4)
        # H_aruco_base[0,3] = 0.105
        # # H_aruco_base[1,3] = -0.16
        # # H_aruco_base[2,3] = -0.51921
        # H_aruco_base[:3, :3] = np.eye(3)
        H_world_base = H_world_aruco #@ H_aruco_base

        self.base_position = [H_world_base[0,3],
                            H_world_base[1,3],
                            H_world_base[2,3]]
        
        self.base_quaternion = [
                    msg.pose.orientation.x,
                    msg.pose.orientation.y,
                    msg.pose.orientation.z,
                    msg.pose.orientation.w
                ]
        
    def set_target_position(self, msg):
        if self.base_position is None:
            return
        buttered_hand_x = self.butter_hand_x.update(msg.pose.position.x)
        buttered_hand_y = self.butter_hand_y.update(msg.pose.position.y)
        buttered_hand_z = self.butter_hand_z.update(msg.pose.position.z)
        self.target_position = [buttered_hand_x, 
                               buttered_hand_y, 
                               buttered_hand_z]
        self.target_quaternion = [msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w]
       
        
    def set_cable_positions(self, msg):
        self.cable_points = []
        data = msg.points
        for point in data:
            raw_point = np.array([point.x, point.y, point.z], dtype=float)
            self.cable_points.append(raw_point)
        
    def set_obstacle_position(self, msg):
        if self.base_position is None:
            return
        # buttered_obs_x = self.butter_hand_x.update(msg.pose.position.x)
        # buttered_obs_y = self.butter_hand_y.update(msg.pose.position.y)
        # buttered_obs_z = self.butter_hand_z.update(msg.pose.position.z)
        self.obstacles_positions = np.array([[msg.pose.position.x, 
                                              msg.pose.position.y, 
                                              msg.pose.position.z]])

    def get_nearest_obstacle_distance(self, position, obstacles, obstacle_radius):
        """
        Calculate the distance to the nearest obstacle from a given position in the end-effector frame.
        
        Args:
            position (np.ndarray): The position in world coordinates.
            obstacles (list): A list of obstacle positions in world coordinates.
            obstacle_radius (float): The radius of the obstacles.
            T_cur (np.ndarray): The transformation matrix from world to the robot base.
            T (np.ndarray): The transformation matrix from the robot base to the end-effector.

        Returns:
            float: The distance to the nearest obstacle.
            int: The index of the nearest obstacle.
            np.ndarray: The directional vector to the nearest obstacle in the end-effector frame.
        """
        # 엔드 이펙터의 변환 행렬
        g_vec = np.zeros(3)
        obstacles_local = []
        obs_real = []
        
        for obs in obstacles:
            obs[2] = position[2]
            obs_real.append(obs)
            obstacles_local.append(obs)  # 3차원으로 변환
           
            
        position_ee = position  # 동차 좌표로 확장
        
        
        distances = [((np.linalg.norm(position_ee - obse)) - obstacle_radius) for obse in obstacles_local]
        index = np.argmin(distances)

        g_vec = (position - obs_real[index])
        g_vec /= np.linalg.norm(g_vec) 
       
        return distances, index, g_vec
    
    
    def make_tf_msg(self, pos, quat, parent_name, child_frame_name):
        tfmsg = TransformStamped()
        tfmsg.header.stamp = self.get_clock().now().to_msg()
        tfmsg.header.frame_id = parent_name
        tfmsg.child_frame_id = child_frame_name
        tfmsg.transform.translation.x = pos[0]
        tfmsg.transform.translation.y = pos[1]
        tfmsg.transform.translation.z = pos[2]
        tfmsg.transform.rotation.x = quat[0]
        tfmsg.transform.rotation.y = quat[1]
        tfmsg.transform.rotation.z = quat[2]
        tfmsg.transform.rotation.w = quat[3]
        self.tf_broadcaster.sendTransform(tfmsg)

    def publish_vector(self, ee_pose, g_vec):
        marker = Marker()
        
        # 1. 헤더 설정 (기준이 되는 좌표계와 타임스탬프)
        marker.header.frame_id = "world"  # 기준 프레임 (예: base_link, omap 등)
        marker.header.stamp = self.get_clock().now().to_msg()
        
        marker.ns = "vector_ns"
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        # 2. 벡터의 시작점과 끝점 설정 (가장 직관적인 방법)
        start_point = Point(x=ee_pose[0], y=ee_pose[1], z=ee_pose[2])  # 벡터의 시작 위치 (예: 로봇 중심)
        end_point = Point(x=ee_pose[0] + g_vec[0], y=ee_pose[1] + g_vec[1], z=ee_pose[2] + g_vec[2])    # 벡터의 방향과 크기가 반영된 끝점
        marker.points = [start_point, end_point]

        # 3. 화살표 두께 및 크기 설정 (scale.x: 몸통 지름, scale.y: 머리 지름, scale.z: 머리 길이)
        marker.scale.x = 0.03  # 몸통 두께
        marker.scale.y = 0.06  # 화살표 머리 지름
        marker.scale.z = 0.08  # 화살표 머리 길이

        # 4. 색상 설정 (RGBA, 0.0 ~ 1.0 사이 값)
        marker.color.r = 1.0  # 빨강
        marker.color.g = 0.0  # 초록
        marker.color.b = 0.0  # 파랑
        marker.color.a = 1.0  # 투명도 (불투명: 1.0)

        # 퍼블리쉬 수행
        self.g_vec_pub.publish(marker)

    def QP_real(self):
        entire_start_t = time.time()
        t_start = self.rtde_c.initPeriod()
        # sub the joints values
        current_joint_positions = self.rtde_r.getActualQ() # 실제 현재 joint 위치
        # 현재 로봇 베이스의 쿼터니언 회전값
        
        self.q = np.zeros(8)
        self.q[0] = 0.0
        self.q[1] = 0.0 
        self.q[2:] = current_joint_positions  # UR5e 조인트 위치

        if self.base_position is None or self.base_quaternion is None:
            print("⚠️ Base position or quaternion not received yet. Skipping this iteration.")
            return 
        if self.target is None:
            print("⚠️ Target position not received yet. Skipping this iteration.")
            return
        if self.target_pose_pub_bool == False:
                    self.Target_Pose_Pub = Target_Pose_Pub(self.obstacles_positions, self.obstacle_radius)
                    self.target_pose_pub_bool = True

        # 동적으로 로봇 충돌 점들 계산
        
        robot_collision_check, num_mobile, num_mani = self.compute_dynamic_robot_collision_points()
        self.publish_collision_markers(robot_collision_check, num_mobile)

        if len(self.cable_points) > 0:
            self.publish_collision_markers([], 0, cable_points=self.cable_points)

        xform_pose = []
        for p in robot_collision_check:
            xform_pose.append(np.array(p))
        
        num_cable = len(self.cable_points)
        num_points = num_mobile + num_mani + num_cable
        
        if num_cable == 0:
            pass
        else: 
            for p in self.cable_points:
                xform_pose.append(np.array(p))

         # 베이스 프레임 변환 행렬
        T_sb = np.eye(4)
        T_sb[0,3] = self.base_position[0]
        T_sb[1,3] = self.base_position[1] 
        T_sb[2,3] = self.base_position[2] 
        T_sb[:3, :3] = R.from_quat(self.base_quaternion).as_matrix() 
        T_b0 = np.eye(4)
        T_b0[0,3] = 0.1015 # 0.1015
        # T_b0[2,3] = 0.51921  # 0.47921

        pppp = list(T_sb[0:3,3])
        
        qqqq = R.from_matrix(T_sb[0:3,0:3]).as_quat()
        
        # self.make_tf_msg(pppp, qqqq, "world", "base_world")

        # ppose = list(T_b0[0:3,3])
        # # print(pppp)
        # qqua = R.from_matrix(T_b0[0:3,0:3]).as_quat()
        # # print(qqqq)
        # self.make_tf_msg(ppose, qqua, "base_world", "base_0")

  
        T_0e = self.ur5e_robot.fkine(self.q[2:]).A 

        T = T_b0 @ T_0e  # 베이스 프레임 기준 end-effector 위치


        T_be = T #@ correction
        
        pppose = list(T_be[0:3,3])
        
        qqqua = R.from_matrix(T_be[0:3,0:3]).as_quat()
        
        self.make_tf_msg(pppose, qqqua, "base_world", "ee_base")

        H_current = SE3(T_be)  # 현재 end-effector 위치
        
        xform_pose = np.array(xform_pose) if len(xform_pose) > 0 else np.array([]).reshape(0, 3)

        # 로봇이 사람을 따라가기
        T_cur = T_sb @ T_be  # 현재 로봇 위치 (월드 좌표계 기준)
        self.T_cur = T_cur
        # 현재 엔드이펙터 위치
        current_ee_position = T_cur[:3, 3]
        current_base_position = T_sb[:3, 3]
        
        # End effector 궤적 기록
        current_time = time.time() - self.start_time

        self.Target_Pose_Pub.robot_pose_update(T_cur, current_time)
        # print(T_cur)
        ppp = list(T_cur[0:3,3])
        # print(ppp)
        qqq = R.from_matrix(T_cur[0:3,0:3]).as_quat()
        # print(qqq)
        self.make_tf_msg(ppp, qqq, "world", "ee")
        obstacle_positions = np.asarray(self.obstacles_positions, dtype=np.float64)[:, :3]
        
        # 목표 지점도 충돌 회피 대상에 포함
        if self.target is not None:
            target_position = np.asarray(self.target, dtype=np.float64).reshape(1, 3)
            collision_positions = np.vstack((obstacle_positions, target_position))
        else:
            collision_positions = obstacle_positions

        print(f"obstacles with target: {collision_positions}, target: {self.target}")
        self.Target_Pose_Pub.obstacle_pose_update(collision_positions)


        if self.target_position is None:
            print('No Desired Position')
            return



        # 회전 행렬 생성
        if self.ee_rotation == False:
            self.rotation_matrix = T_cur[:3, :3]    
            self.ee_rotation = True
        # self.target_position = (self.target_position + T_cur[:3, 3]) / 2.0  # 현재 위치와 목표 위치의 중간값으로 설정
        # 로봇의 목표 위치 설정
        T_sd = np.eye(4)
        if self.gen_traj_bool == False:
            # self.rotation_matrix = T_cur[:3, :3]
            # 1. X축 정의 (타겟 방향)
            sd_x_vec = self.target_position - T_cur[:3, 3]
            norm_x = np.linalg.norm(sd_x_vec)
            if norm_x < 1e-6:
                # 현재 위치와 타겟 위치가 완전히 겹치는 경우 예외 처리
                return
            sd_x_vec /= norm_x

            # 2. 참조 Z축 정의 (베이스의 z축 방향)
            sd_z_vec = T_sb[:3, 2]

            # 3. 평행 예외 처리 (X축과 참조 Z축이 일직선상에 있으면 외적이 0이 되므로 대체 축 사용)
            dot_val = np.abs(np.dot(sd_x_vec, sd_z_vec))
            if dot_val > 0.99:
                # X축과 평행하지 않은 임의의 대체 벡터 사용 (예: 월드 Y축 또는 Z축)
                sd_z_vec = np.array([0.0, 1.0, 0.0]) if np.abs(sd_x_vec[1]) < 0.9 else np.array([0.0, 0.0, 1.0])

            # 4. Y축 계산 (Z와 X의 외적) 및 정규화
            sd_y_vec = np.cross(sd_z_vec, sd_x_vec)
            norm_y = np.linalg.norm(sd_y_vec)
            if norm_y < 1e-6:
                sd_y_vec = np.array([0.0, 1.0, 0.0])
            else:
                sd_y_vec /= norm_y

            # 5. Z축 재직교화 (X와 Y의 외적) 및 정규화
            sd_z_vec = np.cross(sd_x_vec, sd_y_vec)
            sd_z_vec /= np.linalg.norm(sd_z_vec)

            # 6. 회전 행렬 생성 및 변환 행렬에 할당
            self.rotation_matrix = np.column_stack((sd_x_vec, sd_y_vec, sd_z_vec))
            T_sd[:3, :3] = self.rotation_matrix
            det = np.linalg.det(self.rotation_matrix)
            orthogonality_check = np.allclose(self.rotation_matrix.T @ self.rotation_matrix, np.eye(3))

            if not np.isclose(det, 1.0) or not orthogonality_check:
                print("Invalid rotation matrix detected. Normalizing...")
                U, _, Vt = np.linalg.svd(self.rotation_matrix)
                rotation_matrix_normalized = U @ Vt
                T_sd[:3, :3] = rotation_matrix_normalized

            target_pos = np.array(self.target_position)
            self.Target_Pose_Pub.target_pose_update(target_pos)
            self.Target_Pose_Pub.path_publisher_callback()
            traj = self.Target_Pose_Pub.pred_con.traj
            if traj is not None:
                traj_num = np.shape(traj)[1]
                target_next = traj[0][traj_num//2]
                
            else:
                target_next = self.target_position
            if target_next is None:
                print("No trajectory generated. Skipping this iteration.")
                return
            T_sd[0, 3] = target_next[0]
            T_sd[1, 3] = target_next[1]
            T_sd[2, 3] = target_next[2]
        else:
            if self.generated == False:
                self.traj_generator = TrajectoryGenerator(
                    start_pose=self.T_cur[:3, 3],
                    target_pose=self.target,
                    duration=5.0,
                    human_pose=self.target_position,
                    num_points=20,
                )
    
                traje, _, self.spiral_traj_poses = self.traj_generator.generate_trajectory()
                for i, pose in enumerate(self.spiral_traj_poses):
                    pos = [float(pose[0, 3]), float(pose[1, 3]), float(pose[2, 3])]
                    quat = R.from_matrix(pose[:3, :3]).as_quat()
                    self.make_tf_msg(pos, quat, "world", f"spiral_pose_{i:02d}")
                print("🌀 Spiral trajectory generated with", len(self.spiral_traj_poses), "poses.")
                self.current_pose_id = 0
                self.target_reached_time = None
                self.generated = True

            T_sd = self.spiral_traj_poses[self.current_pose_id]
            print(f"Current Pose ID: {self.current_pose_id}, Target Position: {T_sd[:3, 3]}")
            
            #### 여기?부터
            
            # 1. X축 정의 (타겟 방향)
            sd_x_vec = T_sd[:3, 3] - T_cur[:3, 3]
            norm_x = np.linalg.norm(sd_x_vec)
            if norm_x < 1e-6:
                # 현재 위치와 타겟 위치가 완전히 겹치는 경우 예외 처리
                return
            sd_x_vec /= norm_x

            # 2. 참조 Z축 정의 (베이스의 z축 방향)
            sd_z_vec = T_sb[:3, 2]

            # 3. 평행 예외 처리 (X축과 참조 Z축이 일직선상에 있으면 외적이 0이 되므로 대체 축 사용)
            dot_val = np.abs(np.dot(sd_x_vec, sd_z_vec))
            if dot_val > 0.99:
                # X축과 평행하지 않은 임의의 대체 벡터 사용 (예: 월드 Y축 또는 Z축)
                sd_z_vec = np.array([0.0, 1.0, 0.0]) if np.abs(sd_x_vec[1]) < 0.9 else np.array([0.0, 0.0, 1.0])

            # 4. Y축 계산 (Z와 X의 외적) 및 정규화
            sd_y_vec = np.cross(sd_z_vec, sd_x_vec)
            norm_y = np.linalg.norm(sd_y_vec)
            if norm_y < 1e-6:
                sd_y_vec = np.array([0.0, 1.0, 0.0])
            else:
                sd_y_vec /= norm_y

            # 5. Z축 재직교화 (X와 Y의 외적) 및 정규화
            sd_z_vec = np.cross(sd_x_vec, sd_y_vec)
            sd_z_vec /= np.linalg.norm(sd_z_vec)

            # 6. 회전 행렬 생성 및 변환 행렬에 할당
            self.rotation_matrix = np.column_stack((sd_x_vec, sd_y_vec, sd_z_vec))
            T_sd[:3, :3] = self.rotation_matrix
            det = np.linalg.det(self.rotation_matrix)
            orthogonality_check = np.allclose(self.rotation_matrix.T @ self.rotation_matrix, np.eye(3))

            if not np.isclose(det, 1.0) or not orthogonality_check:
                print("Invalid rotation matrix detected. Normalizing...")
                U, _, Vt = np.linalg.svd(self.rotation_matrix)
                rotation_matrix_normalized = U @ Vt
                T_sd[:3, :3] = rotation_matrix_normalized
            #### 여기?까지
            current_traj_error = np.linalg.norm(T_sd[:3, 3] - T_cur[:3, 3])

            if current_traj_error < self.target_reached_threshold:
                now = time.time()
                if self.target_reached_time is None:
                    self.target_reached_time = now
                elif now - self.target_reached_time >= self.target_reached_debounce_time:
                    if self.current_pose_id < len(self.spiral_traj_poses) - 1:
                        self.current_pose_id += 1
                        self.target_reached_time = None
                    else:
                        self.current_pose_id = len(self.spiral_traj_poses) - 1
                        print("🎯 목표 위치에 도달했습니다.")
            else:
                self.target_reached_time = None

        self.desired_trajectory['x'].append(T_sd[0, 3])
        self.desired_trajectory['y'].append(T_sd[1, 3])
        self.desired_trajectory['timestamps'].append(current_time)

        self.base_trajectory['x'].append(current_base_position[0])
        self.base_trajectory['y'].append(current_base_position[1])
        self.base_trajectory['timestamps'].append(current_time)

        self.ee_trajectory['x'].append(current_ee_position[0])
        self.ee_trajectory['y'].append(current_ee_position[1])
        self.ee_trajectory['timestamps'].append(current_time)
        
        ppppp = list(T_sd[0:3,3])
        # print(ppppp)
        qqqqq = R.from_matrix(T_sd[0:3,0:3]).as_quat()
        # print(qqqqq)
        self.make_tf_msg(ppppp, qqqqq, "world", "traj_desired")

        # ppppp_ = list(T_sd[0:3,3])
        # # print(ppppp)
        # qqqqq_ = R.from_matrix(T_sd[0:3,0:3]).as_quat()
        # # print(qqqqq)
        # self.make_tf_msg(ppppp_, qqqqq_, "world", "human")

        # 각도 계산
        sight_vec = T_cur[:3,0]
        sight_vec /= np.linalg.norm(sight_vec)
        direction_unit_vector = self.target_position - T_cur[:3, 3]
        direction_unit_vector = direction_unit_vector / np.linalg.norm(direction_unit_vector)
        cos_theta = np.dot(direction_unit_vector, sight_vec)
        theta = np.arccos(np.clip(cos_theta, -1.0, 1.0))

        T_bd = np.linalg.inv(T_sb) @ T_sd  

        H_desired = SE3(T_bd)  # 목표 end-effector 위치

        F = np.array([[0.0, 1.0],
                        [0.0, 0.0],
                        [0.0, 0.0],
                        [0.0, 0.0], 
                        [0.0, 0.0],
                        [1.0, 0.0]])

        J_p = base.tr2adjoint(T_be.T) @ F  # 6x2 자코비안 (선형 속도)
        J_a_e = base.tr2adjoint(T_be.T) @ self.ur5e_robot.jacob0(self.q[2:])
        J_mb = np.hstack((J_p, J_a_e))  # 6x8 자코비안 (선형 속도 + 각속도)
        J_mb_v = J_mb[:3, :]  # 3x8 자코비안 (선형 속도)
        J_mb_w = J_mb[3:, :]  # 3x8 자코비안 (각속도)


        T_target_err = np.linalg.norm(self.target - T_cur[:3, 3])
        
        if T_target_err < self.target_threshold : 
            self.gen_traj_bool = True
            self.w4 = 0.0

        T_error = np.linalg.inv(H_current.A) @ H_desired.A  # 4x4
        # print(T_error)
        et = np.sum(np.abs(T_error[:3, -1])) 
        # Quadratic component of objective function
        Q = np.eye(self.n_dof + 6)
        # Joint velocity component of Q
        Q[:2, :2] *= 1.0 / max(et*1000, 1e-6)
        Q[2:8, 2:8] *= 1.0 / max(et, 1e-6)

        # Slack component of Q
        Q[self.n_dof:, self.n_dof:] = (1. / max(et, 1e-6)) * np.eye(6)

        H = np.zeros((self.n_dof-2, 6, self.n_dof-2))  # same as jacobm

        for j in range(self.n_dof-2):
            for i in range(j, self.n_dof-2):
                H[j, :3, i] = np.cross(J_mb_w[:, j], J_mb_v[:, i])
                H[j, 3:, i] = np.cross(J_mb_w[:, j], J_mb_w[:, i])
                if i != j:
                        H[i, :3, j] = H[j, :3, i]
                        H[i, 3:, j] = H[j, 3:, i]

        # manipulability only for arm joints
        J_a = self.ur5e_robot.jacob0(self.q[2:])
        m = J_a @ J_a.T 
        m_det = np.linalg.det(m)  
        m_t = np.sqrt(m_det)  # manipulability (sqrt(det(J * J^T)))

        rank = np.linalg.matrix_rank(J_a @ J_a.T)
        if rank < J_a.shape[0]:
            print("Warning: Jacobian matrix is rank-deficient. Robot may be in a singularity.")
            JJ_inv = np.linalg.pinv(J_a @ J_a.T)  # 유사역행렬 사용
        else:
            JJ_inv = np.linalg.inv(J_a @ J_a.T)  # 역행렬 계산

        # Compute manipulability Jacobian only for arm joints
        J_m = np.zeros((self.n_dof-2,1))
        for i in range(self.n_dof-2):
            c = J_a @ np.transpose(H[i, :, :])  # shape: (6,6)
            J_m[i,0] = m_t * np.transpose(c.flatten("F")) @ JJ_inv.flatten("F")

        A = np.zeros((num_points, self.n_dof + 6))
        B = np.zeros(num_points)
        # print(f"Ashape: {A.shape}, B shape: {B.shape}")
        
        J_dj = np.zeros(self.n_dof+6)
        w_p_sum = 0.0
        min_dist_list = []  # 장애물과의 최소 거리 리스트
        g_vec_list = []  # 각 점에서의 장애물 방향 벡터 리스트
        # 초기화
        weighted_g_vec = np.zeros(3)  # 가중치가 적용된 방향 벡터의 합
        total_weight = 0.0  # 총 가중치
        # print(f"robot_collision_check: {robot_collision_check},num_mobile: {num_mobile}, xform_pose: {xform_pose}")        
        for i , pose in enumerate(xform_pose) :

            distance, index, g_vec_ = self.get_nearest_obstacle_distance(pose, self.obstacles_positions[:, :3], self.obstacle_radius)
            min_dist_ = np.min(distance)
            min_dist_list.append(min_dist_)  # 최소 거리 추가
            g_vec_list.append(g_vec_)  # 해당 최소 거리의 방향 벡터 추가
            # 거리 기반 가중치 계산
            if min_dist_ <= 0.6:
                weight = 0.15  # 거리가 0.3 이하인 경우 동일한 가중치 부여
            else:
                weight = 0. #max(0, 0.1 / (min_dist_ - d_safe + 1e-6))  # 거리의 역수로 가중치 계산
            weighted_g_vec += weight * g_vec_  # 가중치를 곱한 방향 벡터를 합산
            total_weight += weight  # 총 가중치 합산
       
        # 최종 g_vec 계산 (가중치로 정규화)
        if total_weight > 0:
            g_vec = weighted_g_vec / total_weight  # 가중치로 정규화
        else:
            g_vec = np.zeros(3)  # 총 가중치가 0인 경우, 기본값으로 설정
        min_dist = np.min(min_dist_list)
        min_index = np.argmin(min_dist_list)
        # print('min_dist:', min_dist)
        g_vec = g_vec_list[min_index]
        g_vec /= np.linalg.norm(g_vec)
        self.publish_vector(xform_pose[min_index], g_vec)

        link1_len = (num_mobile + len(self.ur5e_link_points['shoulder']))
        link2_len = (link1_len + len(self.ur5e_link_points['upper_arm']))
        link3_len = (link2_len + len(self.ur5e_link_points['forearm']))
        link4_len = (link3_len + len(self.ur5e_link_points['wrist_1']))
        link5_len = (link4_len + len(self.ur5e_link_points['wrist_2']))

        # print('g_vec', g_vec)
        for i , pose in enumerate(xform_pose) :    
                if i < num_mobile:  # mobile base wheels

                    d_dot = (-g_vec) @ J_mb_v   # 장애물을 향하는 방향으로의 자코비안
                    d_dot_c = g_vec @ J_mb_v   # 장애물을 피하는 방향으로의 자코비안
                    A[i, :8] = d_dot 
                    A[i, 8:] = np.zeros((1, 6)) 
                    B[i] = (min_dist_list[i] - self.d_safe) / ((self.d_influence - self.d_safe))
                    # B[i] = (d_influence-min_dist_list[i])/(d_influence-d_safe) 
                    if min_dist_list[i] < self.d_influence:
                        gap = max(self.d_influence - self.d_safe, 1e-6)
                        c = np.clip((self.d_influence - min_dist_list[i]) / gap, 0.0, 1.0)

                        w_max = 2.0      # 최대 가중치 (1보다 크게)
                        gamma = 0.5      # 0<gamma<1 이면 d_safe 근처 가중치가 더 빨리 커짐
                        w_p = w_max * (c ** gamma)
                        w_p = np.clip(w_p, 0.0, 3.0)
                    else:
                        w_p = 0.
      
                    J_dj[:8] +=  (d_dot_c) * (w_p)  # 베이스 조인트 속도에 대한 제약 조건
       
                    w_p_sum += np.abs(w_p)
                 
                else:  # UR5e joints
                    if num_mobile <= i < link1_len: 
                        J_mb_arm_v = np.hstack([np.zeros((3, 2)), J_a_e[:3, :]])
                    elif link1_len <= i < link2_len:
                        J_mb_arm_v = np.hstack([np.zeros((3, 3)), J_a_e[:3, 1:]])
                    elif link2_len <= i < link3_len:
                        J_mb_arm_v = np.hstack([np.zeros((3, 4)), J_a_e[:3, 2:]])
                    elif link3_len <= i < link4_len:
                        J_mb_arm_v = np.hstack([np.zeros((3, 5)), J_a_e[:3, 3:]])
                    elif link4_len <= i < link5_len:
                        J_mb_arm_v = np.hstack([np.zeros((3, 6)), J_a_e[:3, 4:]])
                    else : 
                        J_mb_arm_v = np.hstack([np.zeros((3, 7)), J_a_e[:3, 5:]])

                    d_dot = (-g_vec) @ J_mb_arm_v
                    d_dot_c = g_vec @ J_mb_arm_v  # 장애물을 피하는 방향으로의 자코비안

                    A[i, :8] = d_dot
                    A[i, 8:] = np.zeros((1, 6)) 
                    B[i] = (min_dist_list[i] - self.d_safe) / ((self.d_influence - self.d_safe))
                    # B[i] = (d_influence-min_dist_list[i])/(d_influence-d_safe) 
                    if min_dist_list[i] < self.d_safe:
                        gap = max(self.d_influence - self.d_safe, 1e-6)
                        c = np.clip((self.d_influence - min_dist_list[i]) / gap, 0.0, 1.0)

                        w_max = 2.0      # 최대 가중치 (1보다 크게)
                        gamma = 0.5      # 0<gamma<1 이면 d_safe 근처 가중치가 더 빨리 커짐
                        w_p = w_max * (c ** gamma)
                        w_p = np.clip(w_p, 0.0, 3.0) 
                    else:
                        w_p = 0.
               
                    J_dj[:8] += (d_dot_c) * (w_p)  # 베이스 조인트 속도에 대한 제약 조건
                 
                    w_p_sum += np.abs(w_p)


        C1 = np.concatenate((np.zeros(2), -J_m.reshape((self.n_dof - 2,)), np.zeros(6)))
        
        try:
            bTe = self.ur5e_robot.fkine(self.q[2:], include_base=False).A
            θε = atan2(bTe[1, -1], bTe[0, -1])
            # print(f"θε: {θε}")
            C2 = np.zeros(self.n_dof + 6)
            C2[0] = -0.5 * θε
        except:
            # print('nonono')
            C2 = np.zeros(self.n_dof + 6)
       
        lambda_max = 5.
        min_distance = np.min(min_dist_list)  # 장애물과의 최소 거리
        if min_distance <= self.d_influence :
            lambda_c = (lambda_max /(self.d_influence - self.d_safe)**2) * (min_distance - self.d_influence)**2
        else:
            lambda_c = 0.0
        J_c = lambda_c * J_dj/w_p_sum
        # print("w_p_sum:", w_p_sum)
        C3 = J_c # 베이스 조인트 속도에 대한 제약 조건 추가
        
        # 회전 제어 항
        J_h = np.zeros(self.n_dof + 6)
        J_mb_w_h = direction_unit_vector @ J_mb_w

        epsilon = 1e-6
        lambda_h = self.lambda_h_a_param * max(abs(theta), epsilon)
        J_h[:8] = lambda_h * J_mb_w_h

        C4 = J_h
        C =  self.w1 * C1 + self.w2 * C2 + self.w3 * C3 + self.w4 * C4   # 베이스 조인트 속도에 대한 제약 조건 추가

        J_ = np.c_[J_mb, np.eye(6)]  # J_ 행렬 (예시)

        eTep = T_error  # 현재 위치에서의 오차 행렬

        e = np.zeros(6)

        # Translational error
        e[:3] = eTep[:3, -1]

        # Angular error
        e[3:] = base.tr2rpy(eTep, unit="rad", order="zyx", check=False)
        # perint(f"e: {e}")
        k = np.eye(6)  # gain
        # k[:3,:] *= 8.0 # gain
        v = k @ e
        # v[3:] *= 1.3

        lb = -np.r_[self.qdlim[: self.n_dof], np.ones(6)]
        ub = np.r_[self.qdlim[: self.n_dof], np.ones(6)]


        x_ = cp.Variable(self.n_dof+6)
        objective = cp.Minimize(0.5 * cp.quad_form(x_, Q) + C.T @ x_)
        constraints = [
            x_ >= lb,
            x_ <= ub,
            J_ @ x_ == v,
            A @ x_ <= B,
        ]

        prob_start_t = time.time()
        prob = cp.Problem(objective, constraints)
        prob.solve(solver=cp.OSQP, warm_start=True, verbose=False)
        prob_end_t = time.time()
        
        prob_solve_t = prob_end_t - prob_start_t
        self.problem_t.append(prob_solve_t)

        if x_.value is not None:
            qd = x_.value
            
        else:
            print("QP solution is None")
            qd = np.zeros(self.n_dof+6)

        try:
            # use elapsed time as x-axis
            t_now = time.time() - self.start_time
            # ensure numpy arrays
            x_vec = np.array(qd).reshape(-1)
            # quadratic term
            Qterm = 0.5 * float(x_vec.T @ Q @ x_vec)
            # individual C parts (ensure C1..C4 exist in scope)
            c1x = float(C1 @ x_vec) if 'C1' in locals() or 'C1' in globals() else 0.0
            c2x = float(C2 @ x_vec) if 'C2' in locals() or 'C2' in globals() else 0.0
            c3x = float(C3 @ x_vec) if 'C3' in locals() or 'C3' in globals() else 0.0
            c4x = float(C4 @ x_vec) if 'C4' in locals() or 'C4' in globals() else 0.0
            Csum = c1x + c2x + c3x + c4x
            total_obj = Qterm + Csum

            self.obj_timestamps.append(t_now)
            self.obj_Qterm.append(Qterm)
            self.obj_C1.append(c1x)
            self.obj_C2.append(c2x)
            self.obj_C3.append(c3x)
            self.obj_C4.append(c4x)
            self.obj_total.append(total_obj)
        except Exception as e:
            # don't break control loop if logging fails
            print(f"Objective logging failed: {e}")
        error_hand = np.linalg.norm(T_cur[:3, 3] - self.target_position)
        if error_hand < self.hand_reached_threshold:
            qd = qd[: self.n_dof]
            qd = 0 * qd


        
        print('qd: ', qd[:2])

        wc, vc = qd[0], qd[1]  # 베이스 속도
        qdc = qd[2:8]
        # print('qd:', qd)
        # moving base
        twist = Twist()
        twist.linear.x = vc
        twist.angular.z = wc
        self.scout_publisher.publish(twist)

        # moving arm
        self.rtde_c.speedJ(qdc, 0.2, self.dt)
        self.rtde_c.waitPeriod(t_start)

        entire_end_t = time.time()
        entire_elap_t = entire_end_t - entire_start_t
        self.entire_t.append(entire_elap_t)


    def plot_objective_time_series(self, save_path=None, show_plot=False):
        """Plot objective value and C1..C4, Q-term components on a single shared axis."""
        try:
            if len(self.obj_timestamps) == 0:
                print("No objective history to plot.")
                return
            
            ts = np.array(self.obj_timestamps)
            c1 = np.array(self.obj_C1)
            c2 = np.array(self.obj_C2)
            c3 = np.array(self.obj_C3)
            c4 = np.array(self.obj_C4)
            qterm = np.array(self.obj_Qterm)
            total = np.array(self.obj_total)

            plt.switch_backend('Agg')  # 헤드리스 환경 안전 장치

            fig, ax = plt.subplots(figsize=(10, 6))

            # C1 ~ C4 구성 요소 선 그래프
            ax.plot(ts, c1, color='#ffd700', linewidth=1.5, label='C_m·x')
            ax.plot(ts, c2, color='#ffa07a', linewidth=1.5, label='C_o·x')
            ax.plot(ts, c3, color='#87cefa', linewidth=1.5, label='C_c·x')
            ax.plot(ts, c4, color='#90ee90', linewidth=1.5, label='C_h·x')

            # Q-term 및 Total 목적함수 (더 눈에 띄게 스타일링)
            ax.plot(ts, qterm, color='#666666', linestyle='--', linewidth=1.5, label='0.5 x^T Q x')
            ax.plot(ts, total, color='r', linestyle='-', linewidth=2.5, label='Total Objective')

            # 기준선 0 표시 (음수/양수 파악 용이)
            ax.axhline(0, color='black', linestyle=':', linewidth=0.8, alpha=0.6)

            ax.set_xlabel('Time (s)')
            ax.set_ylabel('Objective Value (Cost)')
            ax.set_title('QP Objective and Component Comparison (Shared Axis)')
            ax.legend(loc='upper right', framealpha=0.9)
            ax.grid(alpha=0.3)

            plt.tight_layout()

            if save_path is None:
                timestamp = time.strftime("%Y%m%d_%H%M%S")
                save_path = os.path.expanduser(f'/home/nvidia/geon/robotics/jetson_orin/controller/mb_control/hand_trajectories_plots/objective_time_series_{timestamp}.png')
            
            plt.savefig(save_path, dpi=200)
            plt.close(fig)

            print(f"Objective plot saved: {save_path}")
            if show_plot:
                try:
                    from subprocess import Popen
                    Popen(['xdg-open', save_path])
                except Exception:
                    pass

        except Exception as e:
            print(f"Failed to plot objective time series: {e}")

    def save_ee_trajectory(self):
        from matplotlib.patches import Circle

        """End effector 및 desired 궤적을 파일로 저장"""
        if len(self.ee_trajectory['x']) == 0:
            print("📊 기록된 궤적이 없습니다.")
            return
            
        # 저장 디렉토리 생성
        save_dir = "/home/nvidia/geon/robotics/jetson_orin/controller/mb_control/hand_trajectories_plots"
        os.makedirs(save_dir, exist_ok=True)
        
        # 타임스탬프로 파일명 생성
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        
        # matplotlib 백엔드를 'Agg'로 설정 (GUI 없이 파일로만 저장)
        plt.switch_backend('Agg')

        plt.figure(figsize=(8, 8))
        plt.plot(self.ee_trajectory['x'], self.ee_trajectory['y'], '-', color='c', linewidth=2, alpha=0.7, label='Actual EE Trajectory')
        plt.plot(self.base_trajectory['x'], self.base_trajectory['y'], '-', color='orange', linewidth=2, alpha=0.7, label='Actual Mobile Base Trajectory')

        # Desired trajectory
        if len(self.desired_trajectory['x']) > 0:
            plt.plot(self.desired_trajectory['x'], self.desired_trajectory['y'], 'b--', linewidth=2, alpha=0.8, label='Desired Trajectory')
            plt.scatter(self.desired_trajectory['x'], self.desired_trajectory['y'], 
                        color='#87CEFA', s=80, marker='x', alpha=0.8, zorder=5, label='Desired Points')

        # -----------------------
        #  장애물 실제 반지름(m)을 그대로 그리기
        # -----------------------
        ox, oy = self.obstacles_positions[0, 0], self.obstacles_positions[0, 1]
        r = self.obstacle_radius  # (예: 0.25m)

        circle = Circle((ox, oy), r, color='red', alpha=0.5)
        plt.gca().add_patch(circle)
        # -----------------------

        plt.xlabel('X Position (m)')
        plt.ylabel('Y Position (m)')
        plt.title('Actual and Desired XY Trajectory')
        plt.grid(True, alpha=0.3)
        plt.legend()
        plt.axis('equal')   # ← 실제 사이즈 유지에 필수!
        plot_filename_ = f"{save_dir}/trajectories_{self.w1}_{self.w2}_{self.w4}_{timestamp}.png"
        plt.savefig(plot_filename_, dpi=300, bbox_inches='tight')
        plt.close()

        plt.figure(figsize=(15, 10))
        
        # 궤적 플롯
        plt.subplot(2, 3, 1)
        plt.plot(self.ee_trajectory['x'], self.ee_trajectory['y'], 'b-', linewidth=2, alpha=0.7, label='Actual EE Trajectory')
        
        # Desired 궤적 추가
        if len(self.desired_trajectory['x']) > 0:
            plt.plot(self.desired_trajectory['x'], self.desired_trajectory['y'], 'r--', linewidth=2, alpha=0.8, label='Desired Trajectory')
            # Desired waypoints 마커
            plt.scatter(self.desired_trajectory['x'], self.desired_trajectory['y'], 
                       color='red', s=80, marker='x', alpha=0.8, zorder=5, label='Desired Points')
            
            # Desired trajectory 시작/끝점
            if len(self.desired_trajectory['x']) > 0:
                plt.scatter(self.desired_trajectory['x'][0], self.desired_trajectory['y'][0], 
                           color='orange', s=120, marker='^', label='Desired Start', zorder=6)
                plt.scatter(self.desired_trajectory['x'][-1], self.desired_trajectory['y'][-1], 
                           color='darkred', s=120, marker='v', label='Desired End', zorder=6)
        
        # Actual trajectory 시작/끝점
        plt.scatter(self.ee_trajectory['x'][0], self.ee_trajectory['y'][0], 
                   color='green', s=100, marker='o', label='Actual Start', zorder=5)
        plt.scatter(self.ee_trajectory['x'][-1], self.ee_trajectory['y'][-1], 
                   color='blue', s=100, marker='s', label='Actual End', zorder=5)
        
        plt.xlabel('X Position (m)')
        plt.ylabel('Y Position (m)')
        plt.title('Actual and Desired XY Trajectory')
        plt.grid(True, alpha=0.3)
        plt.legend()
        plt.axis('equal')
        
        # X 좌표 시간 변화
        plt.subplot(2, 3, 2)
        plt.plot(self.ee_trajectory['timestamps'], self.ee_trajectory['x'], 'b-', linewidth=2, label='Actual X')
        if len(self.desired_trajectory['x']) > 0:
            plt.plot(self.desired_trajectory['timestamps'], self.desired_trajectory['x'], 'r--', linewidth=2, label='Desired X')
        plt.xlabel('Time (s)')
        plt.ylabel('X Position (m)')
        plt.title('X Position over Time')
        plt.grid(True, alpha=0.3)
        plt.legend()
        
        # Y 좌표 시간 변화
        plt.subplot(2, 3, 3)
        plt.plot(self.ee_trajectory['timestamps'], self.ee_trajectory['y'], 'b-', linewidth=2, label='Actual Y')
        if len(self.desired_trajectory['y']) > 0:
            plt.plot(self.desired_trajectory['timestamps'], self.desired_trajectory['y'], 'r--', linewidth=2, label='Desired Y')
        plt.xlabel('Time (s)')
        plt.ylabel('Y Position (m)')
        plt.title('Y Position over Time')
        plt.grid(True, alpha=0.3)
        plt.legend()
        
        # 속도 분석
        plt.subplot(2, 3, 4)
        if len(self.ee_trajectory['x']) > 1:
            dx = np.diff(self.ee_trajectory['x'])
            dy = np.diff(self.ee_trajectory['y'])
            dt = np.diff(self.ee_trajectory['timestamps'])
            dt[dt == 0] = 1e-6  # divide by zero 방지
            
            vx = dx / dt
            vy = dy / dt
            v_magnitude = np.sqrt(vx**2 + vy**2)
            
            plt.plot(self.ee_trajectory['timestamps'][1:], v_magnitude, 'purple', linewidth=2)
            plt.xlabel('Time (s)')
            plt.ylabel('Velocity Magnitude (m/s)')
            plt.title('EE Velocity Magnitude')
            plt.grid(True, alpha=0.3)
        
        # 추적 오차 분석
        plt.subplot(2, 3, 5)
        if len(self.desired_trajectory['x']) > 0:         
            # Desired trajectory를 actual trajectory 시간에 맞춰 보간
            if len(self.desired_trajectory['timestamps']) > 1:
            
                ee_x = np.array(self.ee_trajectory['x'])
                ee_y = np.array(self.ee_trajectory['y'])
                ee_t = np.array(self.ee_trajectory['timestamps'])

                des_x = np.array(self.desired_trajectory['x'])
                des_y = np.array(self.desired_trajectory['y'])
                des_t = np.array(self.desired_trajectory['timestamps'])

                # 만약 desired 데이터가 1개 이하라면 에러 방지
                if len(des_t) <= 1:
                    print("Desired trajectory insufficient")
                    return

                # desired trajectory 보간
                des_x_interp = np.interp(ee_t, des_t, des_x)
                des_y_interp = np.interp(ee_t, des_t, des_y)

                # 오차 계산
                position_error = np.sqrt(
                    (ee_x - des_x_interp)**2 +
                    (ee_y - des_y_interp)**2
                )
                                
                plt.plot(self.ee_trajectory['timestamps'], position_error, 'purple', linewidth=2)
                plt.xlabel('Time (s)')
                plt.ylabel('Position Error (m)')
                plt.title('Tracking Error')
                plt.grid(True, alpha=0.3)
            else:
                plt.text(0.5, 0.5, 'Insufficient desired\ntrajectory data', 
                        ha='center', va='center', transform=plt.gca().transAxes)
                plt.title('Tracking Error')
        else:
            plt.text(0.5, 0.5, 'No desired trajectory\ndata available', 
                    ha='center', va='center', transform=plt.gca().transAxes)
            plt.title('Tracking Error')
        
        # 웨이포인트 도달 시간 분석
        plt.subplot(2, 3, 6)
        if len(self.desired_trajectory['timestamps']) > 1:
            waypoint_durations = np.diff(self.desired_trajectory['timestamps'])
            plt.bar(range(len(waypoint_durations)), waypoint_durations, color='orange', alpha=0.7)
            plt.xlabel('Waypoint Transition')
            plt.ylabel('Duration (s)')
            plt.title('Time Between Waypoints')
            plt.grid(True, alpha=0.3)
        else:
            plt.text(0.5, 0.5, 'Insufficient waypoint\ndata for analysis', 
                    ha='center', va='center', transform=plt.gca().transAxes)
            plt.title('Time Between Waypoints')
        
        plt.tight_layout()
        
        # 그래프 저장
        plot_filename = f"{save_dir}/ee_trajectory_{self.w1},{self.w2},{self.w4}_{timestamp}.png"
        plt.savefig(plot_filename, dpi=300, bbox_inches='tight')
        plt.close()
        
        # Actual trajectory CSV로 저장
        csv_filename = f"{save_dir}/ee_trajectory_{self.w1},{self.w2},{self.w4}_{timestamp}.csv"
        with open(csv_filename, 'w') as f:
            f.write("timestamp,actual_x,actual_y\n")
            for i in range(len(self.ee_trajectory['x'])):
                f.write(f"{self.ee_trajectory['timestamps'][i]:.3f},"
                       f"{self.ee_trajectory['x'][i]:.6f},"
                       f"{self.ee_trajectory['y'][i]:.6f}\n")
        
        # Desired trajectory CSV로 저장
        desired_csv_filename = f"{save_dir}/desired_trajectory_{self.w1},{self.w2},{self.w4}_{timestamp}.csv"
        if len(self.desired_trajectory['x']) > 0:
            with open(desired_csv_filename, 'w') as f:
                f.write("timestamp,desired_x,desired_y\n")
                for i in range(len(self.desired_trajectory['x'])):
                    f.write(f"{self.desired_trajectory['timestamps'][i]:.3f},"
                           f"{self.desired_trajectory['x'][i]:.6f},"
                           f"{self.desired_trajectory['y'][i]:.6f}\n")
        
        # 통계 정보 출력 및 저장
        total_distance = 0
        if len(self.ee_trajectory['x']) > 1:
            for i in range(1, len(self.ee_trajectory['x'])):
                dx = self.ee_trajectory['x'][i] - self.ee_trajectory['x'][i-1]
                dy = self.ee_trajectory['y'][i] - self.ee_trajectory['y'][i-1]
                total_distance += np.sqrt(dx**2 + dy**2)
        
        x_range = max(self.ee_trajectory['x']) - min(self.ee_trajectory['x'])
        y_range = max(self.ee_trajectory['y']) - min(self.ee_trajectory['y'])
        total_time = self.ee_trajectory['timestamps'][-1] - self.ee_trajectory['timestamps'][0]
        
        # 추적 성능 통계 계산
        avg_tracking_error = 0
        max_tracking_error = 0
        num_waypoints = len(self.desired_trajectory['x'])
        
        if len(self.desired_trajectory['x']) > 1:
            try:
                import scipy.interpolate
                f_x = scipy.interpolate.interp1d(self.desired_trajectory['timestamps'], self.desired_trajectory['x'], 
                                               kind='linear', fill_value='extrapolate')
                f_y = scipy.interpolate.interp1d(self.desired_trajectory['timestamps'], self.desired_trajectory['y'], 
                                               kind='linear', fill_value='extrapolate')
                
                desired_x_interp = f_x(self.ee_trajectory['timestamps'])
                desired_y_interp = f_y(self.ee_trajectory['timestamps'])
                
                tracking_errors = np.sqrt((np.array(self.ee_trajectory['x']) - desired_x_interp)**2 + 
                                        (np.array(self.ee_trajectory['y']) - desired_y_interp)**2)
                
                avg_tracking_error = np.mean(tracking_errors)
                max_tracking_error = np.max(tracking_errors)
            except:
                pass
        
        stats_filename = f"{save_dir}/trajectory_stats_{timestamp}.txt"
        stats_info = f"""궤적 추종 성능 통계 정보
=====================================
기록 시간: {timestamp}
제어 파라미터: w1={self.w1}, w2={self.w2}, w4={self.w4}

=== Actual Trajectory ===
총 이동 거리: {total_distance:.3f} m
X 축 범위: {x_range:.3f} m
Y 축 범위: {y_range:.3f} m
총 시간: {total_time:.1f} s
평균 속도: {total_distance/max(total_time, 1e-6):.3f} m/s
기록된 포인트 수: {len(self.ee_trajectory['x'])} 개

=== Desired Trajectory ===
웨이포인트 수: {num_waypoints} 개
첫 번째 목표: ({self.desired_trajectory['x'][0]:.3f}, {self.desired_trajectory['y'][0]:.3f}) (시작 시 0초) if num_waypoints > 0 else (없음)
마지막 목표: ({self.desired_trajectory['x'][-1]:.3f}, {self.desired_trajectory['y'][-1]:.3f}) (시간 {self.desired_trajectory['timestamps'][-1]:.1f}초) if num_waypoints > 0 else (없음)

=== 추종 성능 ===
평균 추적 오차: {avg_tracking_error:.3f} m
최대 추적 오차: {max_tracking_error:.3f} m
목표 도달 임계값: {self.target_reached_threshold:.3f} m

=== QP 속도 성능 ==
평균 풀이 시간: {sum(self.problem_t)/len(self.problem_t)} s
전체 과정 시간: {sum(self.entire_t)/len(self.entire_t)}
"""
        
        with open(stats_filename, 'w') as f:
            f.write(stats_info)
        
        print(f"\n📊 궤적 추종 결과 저장 완료:")
        print(f"   그래프: {plot_filename}")
        print(f"   Actual 데이터: {csv_filename}")
        if len(self.desired_trajectory['x']) > 0:
            print(f"   Desired 데이터: {desired_csv_filename}")
        print(f"   통계: {stats_filename}")
        print(f"   총 이동 거리: {total_distance:.3f} m")
        print(f"   웨이포인트 수: {num_waypoints} 개")
        print(f"   평균 추적 오차: {avg_tracking_error:.3f} m")
        print(f"   최대 추적 오차: {max_tracking_error:.3f} m")
        print(f"   총 시간: {total_time:.1f} s")

    def cleanup_and_plot(self):
        """정리 작업 및 궤적 저장"""
        print("\n🛑 프로그램 종료 중...")
        self.save_ee_trajectory()
        try:
            self.plot_objective_time_series()
        except Exception as e:
            print(f"Failed to save objective plot: {e}")

if __name__ == '__main__':
    # 시그널 핸들러 등록
    
    rclpy.init()
    node = QP_mbcontorller()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n🛑 Ctrl+C 감지됨")
    finally:
        # cleanup은 rclpy.ok()가 참일 때만 실행합니다.
        if rclpy.ok():
            print("✨ ROS 2 종료 정리 시작...")
            node.cleanup_and_plot() # 단 한번 저장
            node.destroy_node()
            rclpy.shutdown()
        else:
            # rclpy.shutdown()이 이미 호출되었을 경우 (안전 장치)
            print("✨ ROS 2 이미 종료됨. 추가 정리 생략.")