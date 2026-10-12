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
    return np.array([
        [0.35, 0.25, 0.1],
        [-0.35, 0.25, 0.1],
        [0.35, -0.25, 0.1],
        [-0.35, -0.25, 0.1],
        [0.3, 0.2, 0.3],
        [-0.3, 0.2, 0.3],
        [0.3, -0.2, 0.3],
        [-0.3, -0.2, 0.3],
    ])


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
    # ensure vector
    q = np.asarray(q_arm, dtype=float).reshape(-1)
    q[0] #+= np.pi  # UR5e base joint offset
    # pad q to 6 with zeros if shorter
    q_pad = np.zeros(6, dtype=float)
    q_pad[:q.size] = q

    transforms = [np.eye(4)]
    T_acc = np.eye(4)
    for i in range(6):
        T_link = _dh_transform(a[i], alpha[i], d[i], q_pad[i])
        T_acc = T_acc @ T_link
        transforms.append(T_acc.copy())
        if i + 1 >= q.size:
            break
    return transforms