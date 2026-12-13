"""UR5e forward kinematics (standard DH) + damped-least-squares IK for a tool pointing straight down."""
import numpy as np

D = [0.1625, 0, 0, 0.1333, 0.0997, 0.0996]
A = [0, -0.425, -0.3922, 0, 0, 0]
AL = [np.pi / 2, 0, 0, np.pi / 2, -np.pi / 2, 0]
TCP_LEN = 0.15  # flange -> finger tips (m)
JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
HOME = np.array([-0.391, -1.971, 1.854, -1.454, -1.5708, 0.0])  # TCP ~ (0.35, 0, 0.35), tool down
_DOWN = np.array([0.0, 0.0, -1.0])


def fk(q):
    T = np.diag([-1.0, -1.0, 1.0, 1.0])  # URDF base_link = DH base rotated 180deg about z
    for i in range(6):
        ct, st, ca, sa = np.cos(q[i]), np.sin(q[i]), np.cos(AL[i]), np.sin(AL[i])
        T = T @ np.array([[ct, -st * ca, st * sa, A[i] * ct], [st, ct * ca, -ct * sa, A[i] * st],
                          [0, sa, ca, D[i]], [0, 0, 0, 1]])
    return T  # tool0 (flange) in base_link


def tcp(q):
    T = fk(q)
    return T[:3, 3] + T[:3, 2] * TCP_LEN, T


def ik(p, q0, max_iter=200):
    """Joint solution putting the TCP at p with tool-z pointing down, or None if unreachable."""
    p, q, h = np.asarray(p, float), np.array(q0, float), 1e-6

    def err(q):
        c, T = tcp(q)
        return np.r_[p - c, np.cross(T[:3, 2], _DOWN)]

    for _ in range(max_iter):
        e = err(q)
        if np.linalg.norm(e[:3]) < 1e-4 and np.linalg.norm(e[3:]) < 1e-3:
            return q if np.all(np.abs(q) < 2 * np.pi) else None
        J = np.stack([(err(q + h * np.eye(6)[i]) - e) / h for i in range(6)], 1)
        dq = -J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
        n = np.linalg.norm(dq)
        q = q + (dq if n < 0.3 else dq * 0.3 / n)
    return None
