import numpy as np


def get_ur5e_link_points():
    return {
        'base': np.array([
            [0.0, 0.0, 0.0],
            [0.08, 0.08, 0.05],
            [-0.08, 0.08, 0.05],
            [0.08, -0.08, 0.05],
            [-0.08, -0.08, 0.05],
            [0.06, 0.0, 0.1],
            [-0.06, 0.0, 0.1],
            [0.0, 0.06, 0.1],
            [0.0, -0.06, 0.1],
        ]),
        'shoulder': np.array([
            [0.0, 0.0, 0.0],
            [0.06, 0.06, 0.08],
            [-0.06, 0.06, 0.08],
            [0.06, -0.06, 0.08],
            [-0.06, -0.06, 0.08],
            [0.0, 0.0, 0.12],
        ]),
        'upper_arm': np.array([
            [0.0, 0.0, 0.0],
            [0.05, 0.0, 0.1],
            [-0.05, 0.0, 0.1],
            [0.0, 0.05, 0.1],
            [0.0, -0.05, 0.1],
            [0.04, 0.0, 0.2],
            [-0.04, 0.0, 0.2],
            [0.0, 0.04, 0.25],
            [0.0, -0.04, 0.25],
        ]),
        'forearm': np.array([
            [0.0, 0.0, 0.0],
            [0.04, 0.0, 0.08],
            [-0.04, 0.0, 0.08],
            [0.0, 0.04, 0.08],
            [0.0, -0.04, 0.08],
            [0.03, 0.0, 0.15],
            [-0.03, 0.0, 0.15],
            [0.0, 0.03, 0.17],
            [0.0, -0.03, 0.17],
        ]),
        'wrist_1': np.array([
            [0.0, 0.0, 0.0],
            [0.03, 0.03, 0.0],
            [-0.03, 0.03, 0.0],
            [0.03, -0.03, 0.0],
            [-0.03, -0.03, 0.0],
        ]),
        'wrist_2': np.array([
            [0.0, 0.0, 0.0],
            [0.03, 0.0, 0.03],
            [-0.03, 0.0, 0.03],
            [0.0, 0.03, 0.03],
            [0.0, -0.03, 0.03],
        ]),
        'wrist_3': np.array([
            [0.0, 0.0, 0.0],
            [0.025, 0.025, 0.02],
            [-0.025, 0.025, 0.02],
            [0.025, -0.025, 0.02],
            [-0.025, -0.025, 0.02],
        ]),
    }


def get_mobile_base_points():
    """모바일 로봇과 매니퓰레이터를 연결하는 박스의 윗면 중점을 (0, 0, 0) 원점으로 하여

    모바일 본체와 중간 박스의 외형 포인트를 반환합니다.
    (기존 base_link 기준 Z 좌표에서 0.47을 뺍니다.)
    """
    origin_z_offset = 0.47  # 박스 윗면의 Z 높이 (0.105 + 0.365)

    # 1. Scout v2 본체 (base_link) 직육면체 외형 포인트 (Z 오프셋 반영)
    base_box = np.array([
        [ 0.4625,  0.35, -0.097 - origin_z_offset],
        [-0.4625,  0.35, -0.097 - origin_z_offset],
        [ 0.4625, -0.35, -0.097 - origin_z_offset],
        [-0.4625, -0.35, -0.097 - origin_z_offset],
        [ 0.4625,  0.35,  0.113 - origin_z_offset],
        [-0.4625,  0.35,  0.113 - origin_z_offset],
        [ 0.4625, -0.35,  0.113 - origin_z_offset],
        [-0.4625, -0.35,  0.113 - origin_z_offset],
    ])

    # 2. 중간 박스 (mb_link) 포인트
    # 박스 윗면 중점이 (0, 0, 0)이 되므로 z 범위는 -0.365 ~ 0 이 됩니다.
    z_min = 0.105 - origin_z_offset  # -0.365
    z_max = 0.47 - origin_z_offset   # 0.0
    hx = 0.65 / 2.0                  # 0.325
    hy = 0.27 / 2.0                  # 0.135

    middle_box = np.array([
        [ hx,  hy, z_min],
        [-hx,  hy, z_min],
        [ hx, -hy, z_min],
        [-hx, -hy, z_min],
        [ hx,  hy, z_max],
        [-hx,  hy, z_max],
        [ hx, -hy, z_max],
        [-hx, -hy, z_max],
    ])

    return np.vstack([base_box, middle_box])


def get_ur5e_frame_correction():
    correction = np.eye(4)
    correction[:3, :3] = _rotation_z(np.pi)
    return correction


def get_ur5e_link_names():
    return ['base', 'shoulder', 'upper_arm', 'forearm', 'wrist_1', 'wrist_2', 'wrist_3']


def _rotation_z(theta):
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([
        [c, -s, 0.0],
        [s, c, 0.0],
        [0.0, 0.0, 1.0],
    ], dtype=float)


def _dh_transform(a, alpha, d, theta):
    ca = np.cos(alpha)
    sa = np.sin(alpha)
    ct = np.cos(theta)
    st = np.sin(theta)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)


def get_ur5e_fk_chain_manual(q_arm):
    # UR5 DH parameters (standard)
    a = [0.0, -0.42500, -0.39225, 0.0, 0.0, 0.0]
    alpha = [np.pi/2, 0.0, 0.0, np.pi/2, -np.pi/2, 0.0]
    d = [0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996]
    
    q = np.asarray(q_arm, dtype=float).reshape(-1)
    q_pad = np.zeros(6, dtype=float)
    q_pad[:q.size] = q

    # 매니퓰레이터 기준점(ur5e_base_joint)은 박스 윗면 중점 기준 상대 좌표로 변환됩니다.
    # URDF 상 위치: x = 0.1015, z = 0.455 (base_link 기준)
    # 새로운 원점(박스 윗면 z = 0.47) 기준: x = 0.1015, z = 0.455 - 0.47 = -0.015
    T_acc = np.eye(4)
    # T_acc[0, 3] = 0.1315
    # T_acc[2, 3] = 0.455 - 0.47  # -0.015

    transforms = [T_acc.copy()]
    for i in range(6):
        T_link = _dh_transform(a[i], alpha[i], d[i], q_pad[i])
        T_acc = T_acc @ T_link
        transforms.append(T_acc.copy())
        if i + 1 >= q.size:
            break
    return transforms