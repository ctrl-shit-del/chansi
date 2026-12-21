"""Closed-form IK for CHANSI's 4-DOF arm (yaw + 3 pitch), gripper pointing straight down.

Geometry must match urdf/chansi.urdf.xacro. All positions are in base_link.
Pitch convention: positive rotation about +y tilts the link's +x axis DOWN.
"""
import math

SHOULDER = (0.02, 0.112, 0.26)   # arm_j2 origin in base_link
L1, L2, L3 = 0.12, 0.10, 0.04    # upper arm, forearm, wrist->TCP

LIMITS = {
    "arm_j1": (-math.pi, math.pi),
    "arm_j2": (-1.8, 1.8),
    "arm_j3": (-2.9, 2.8),
    "arm_j4": (-2.2, 2.2),
}

# named poses [j1, j2, j3, j4]
STOW = [math.pi, 0.22, -2.85, 1.2]
READY = [0.0, -0.9, 1.6, 0.9]


class Unreachable(ValueError):
    pass


def ik_down(x, y, z):
    """TCP at (x, y, z) with the gripper vertical. Returns [j1, j2, j3, j4]."""
    sx, sy, sz = SHOULDER
    wx, wy, wz = x, y, z + L3                    # wrist point
    q1 = math.atan2(wy - sy, wx - sx)
    r = math.hypot(wx - sx, wy - sy)
    dz = wz - sz
    d2 = r * r + dz * dz
    c = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if c > 1.0 or c < -1.0:
        raise Unreachable(f"target ({x:.3f},{y:.3f},{z:.3f}) is {math.sqrt(d2):.3f} m from shoulder, "
                          f"reach is {L1 + L2:.3f} m")
    b = math.acos(c)                             # elbow bend (down)
    e1 = math.atan2(dz, r) + math.atan2(L2 * math.sin(b), L1 + L2 * math.cos(b))
    q2 = -e1
    q3 = b
    q4 = math.pi / 2 - q2 - q3
    q = [q1, q2, q3, q4]
    for name, v in zip(("arm_j1", "arm_j2", "arm_j3", "arm_j4"), q):
        lo, hi = LIMITS[name]
        if not lo <= v <= hi:
            raise Unreachable(f"{name}={v:.2f} outside [{lo}, {hi}]")
    return q


def fk(q):
    """TCP position for joint vector q (used for self-checks)."""
    q1, q2, q3, q4 = q
    sx, sy, sz = SHOULDER
    pts = []
    a = 0.0
    r, z = 0.0, 0.0
    for L, dq in ((L1, q2), (L2, q3), (L3, q4)):
        a += dq
        r += L * math.cos(a)
        z -= L * math.sin(a)
        pts.append((sx + r * math.cos(q1), sy + r * math.sin(q1), sz + z))
    return pts[-1]
