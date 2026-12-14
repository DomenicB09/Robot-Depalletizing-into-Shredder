"""PiPER-Kinematik (DH aus piper_sdk 0.6.2, dh_is_offset=1), Einheiten Meter/Radiant, nur numpy."""
import math
import numpy as np

A = [0.0, 0.0, 0.28503, -0.02198, 0.0, 0.0]
ALPHA = [0.0, -math.pi / 2, 0.0, math.pi / 2, -math.pi / 2, math.pi / 2]
THETA0 = [0.0, -math.radians(172.22), -math.radians(102.78), 0.0, 0.0, 0.0]
D = [0.123, 0.0, 0.0, 0.25075, 0.0, 0.091]
LIMITS_DEG = [(-150, 150), (0, 180), (-170, 0), (-100, 100), (-66, 66), (-80, 80)]  # J5 4 Grad Abstand zur SDK-Grenze, J6 real +-90
TCP_OFFSET = 0.12


def link(alpha, a, theta, d):
    ca, sa, ct, st = math.cos(alpha), math.sin(alpha), math.cos(theta), math.sin(theta)
    return np.array([[ct, -st, 0, a],
                     [st * ca, ct * ca, -sa, -sa * d],
                     [st * sa, ct * sa, ca, ca * d],
                     [0, 0, 0, 1.0]])


def frames(q):
    """Liste der 6 Gelenk-Frames (4x4) im Basis-KS fuer Gelenkwinkel q [rad]."""
    T = np.eye(4)
    out = []
    for i in range(6):
        T = T @ link(ALPHA[i], A[i], q[i] + THETA0[i], D[i])
        out.append(T.copy())
    return out


def fk(q):
    return frames(q)[-1]


def tcp(q, offset=TCP_OFFSET):
    T = fk(q)
    return T[:3, 3] + offset * T[:3, 2]


def rot_err(R, Rd):
    E = Rd @ R.T
    return 0.5 * np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])


def jacobian(Fs):
    """Geometrische Jacobi-Matrix (modifizierte DH: Gelenk i dreht um z von Frame i)."""
    pe = Fs[-1][:3, 3]
    J = np.zeros((6, 6))
    for i, F in enumerate(Fs):
        z = F[:3, 2]
        J[:3, i] = np.cross(z, pe - F[:3, 3])
        J[3:, i] = z
    return J


def ik(T_goal, q0, iters=120, tol=1e-5):
    """Gedaempfte kleinste Quadrate auf den Flansch (link6). Gibt q oder None."""
    q = np.array(q0, float)
    lo = np.radians([l for l, _ in LIMITS_DEG]); hi = np.radians([h for _, h in LIMITS_DEG])
    last = np.inf
    for k in range(iters):
        Fs = frames(q)
        T = Fs[-1]
        e = np.concatenate([T_goal[:3, 3] - T[:3, 3], rot_err(T[:3, :3], T_goal[:3, :3])])
        n = np.linalg.norm(e[:3]) + 0.05 * np.linalg.norm(e[3:])
        if np.linalg.norm(e[:3]) < tol and np.linalg.norm(e[3:]) < 1e-4:
            return q if np.all(q >= lo - 1e-6) and np.all(q <= hi + 1e-6) else None
        if k > 30 and n > 0.98 * last:      # kommt nicht mehr naeher (meist an einer Gelenkgrenze)
            return None
        last = min(last, n)
        J = jacobian(Fs)
        step = J.T @ np.linalg.solve(J @ J.T + 0.01 * np.eye(6), e)
        q = np.clip(q + step, lo, hi)
    return None
