# Kinematics of the arm, Denavit-Hartenberg convention. Lengths in m, angles in rad.
import numpy as np

d1 = 0.24518
a1 = 0.02783
d2 = -0.00087
a2 = 0.240
a3 = 0.2525

# points of the gripper seen from joint 4: distance ahead and height
TIP = (0.11442, -0.003)
EDGE = (0.1180, -0.0104)    # bevelled end, it pushes the visor


def dh_matrix(theta, d, a, alpha):
    c, s = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([[c, -s*ca, s*sa, a*c],
                     [s, c*ca, -c*sa, a*s],
                     [0, sa, ca, d],
                     [0, 0, 0, 1]])


def forward(q, tool=TIP):
    """Position of the gripper point for the angles q1..q4."""
    T1 = dh_matrix(q[0], d1, a1, np.pi/2)
    T2 = dh_matrix(q[1] + np.pi/2, d2, a2, 0)
    T3 = dh_matrix(q[2] - np.pi/2, 0, a3, 0)
    T4 = dh_matrix(q[3] + np.arctan2(tool[1], tool[0]), 0, np.hypot(tool[0], tool[1]), 0)
    T = T1 @ T2 @ T3 @ T4
    return T[:3, 3]


def inverse(p, q4, tool=TIP):
    """Angles q1..q4 that bring the gripper point to p. The wrist angle q4 is chosen by us."""
    x, y, z = p

    # the plane of the arm is shifted by d2 from the base axis
    r = np.sqrt(x**2 + y**2 - d2**2)
    q1 = np.arctan2(y, x) - np.arctan2(-d2, r)

    # q4 is known, so forearm + gripper is a single link of length L, rotated by beta
    lx = a3 + tool[0]*np.cos(q4) - tool[1]*np.sin(q4)
    lz = tool[0]*np.sin(q4) + tool[1]*np.cos(q4)
    L = np.hypot(lx, lz)
    beta = np.arctan2(lz, lx)

    # now it is a planar arm with two links
    r = r - a1
    z = z - d1
    c = (r**2 + z**2 - a2**2 - L**2)/(2*a2*L)
    if abs(c) > 1:
        raise ValueError(f"point {p} cannot be reached")
    elbow = -np.arccos(c)       # elbow up
    shoulder = np.arctan2(z, r) - np.arctan2(L*np.sin(elbow), a2 + L*np.cos(elbow))

    q2 = shoulder - np.pi/2
    q3 = elbow + np.pi/2 - beta
    return np.array([q1, q2, q3, q4])


def jacobian(q):
    """Jacobian of the tip with respect to q1, q2, q3 (numerical)."""
    h = 1e-6
    J = np.zeros((3, 3))
    for j in range(3):
        dq = np.zeros(4)
        dq[j] = h
        J[:, j] = (forward(q + dq) - forward(q - dq))/(2*h)
    return J


def dexterity(q):
    """1/cond(J): 1 is the best, 0 is a singularity."""
    return 1/np.linalg.cond(jacobian(q))
