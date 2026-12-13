# Trajectories of the two tasks.
# ABC: line from A to the visor edge (B), then arc around the hinge up to C
# ADE: line from A to the front of the helmet (D), then quarter circle to its side (E)
# The points are computed with the helmet in front of the robot, then rotated by 45 deg.
import numpy as np

from .kinematics import EDGE, TIP, inverse

CELL_ANGLE = np.radians(45)
HINGE = np.array([0.45482, 0, 0.53175])     # hinge of the visor
WRIST = np.radians(-15)                     # q4 during the tasks

T_HOME = 2.0    # home -> A
T_LINE = 3.0    # A -> B or A -> D
T_OPEN = 5.0    # B -> C
T_SIDE = 4.0    # D -> E

# ABC
LINE = 0.100
R_VISOR = 0.2109    # a bit more than the edge, otherwise the gripper touches the chin guard
ANGLE_B = np.radians(-22.9)
OPENING = np.radians(70)
# q4 at B. With the wrist fixed at -15 deg the gripper pushes the visor towards
# the hinge and the force is higher.
WRIST_B = np.radians(15)

# ADE
R_SIDE = 0.250
SIDE_CENTRE = HINGE + np.array([0.00518, 0, -0.08175])

LAWS = ["trapezoidal", "cycloidal", "quintic"]


def motion_law(t, T, law="trapezoidal"):
    """Goes from 0 to 1 in the time T, starting and ending with zero speed."""
    u = min(max(t/T, 0), 1)
    if law == "trapezoidal":
        # acceleration, constant speed and deceleration last T/3 each
        if u < 1/3:
            return 2.25*u**2
        elif u <= 2/3:
            return 1.5*u - 0.25
        else:
            return 1 - 2.25*(1 - u)**2
    elif law == "cycloidal":
        return u - np.sin(2*np.pi*u)/(2*np.pi)
    elif law == "quintic":
        return 10*u**3 - 15*u**4 + 6*u**5
    raise ValueError("unknown motion law: " + law)


def visor_arc(opening):
    angle = ANGLE_B + opening
    return HINGE + R_VISOR*np.array([-np.cos(angle), 0, np.sin(angle)])


def side_arc(angle):
    return SIDE_CENTRE + R_SIDE*np.array([-np.cos(angle), np.sin(angle), 0])


def rotate(p):
    c, s = np.cos(CELL_ANGLE), np.sin(CELL_ANGLE)
    return np.array([c*p[0] - s*p[1], s*p[0] + c*p[1], p[2]])


def keypoints(task):
    A = visor_arc(0) - np.array([LINE, 0, 0])
    if task == "ABC":
        points = {"A": A, "B": visor_arc(0), "C": visor_arc(OPENING)}
    else:
        points = {"A": A, "D": side_arc(0), "E": side_arc(np.pi/2)}
    for name in points:
        points[name] = rotate(points[name])
    return points


def plan(task, law="trapezoidal", dt=0.001):
    """Returns time, path of the gripper, joint angles and visor opening.

    The path is NaN in the first 2 s, because home -> A is planned in the joint space.
    """
    A = visor_arc(0) - np.array([LINE, 0, 0])
    if task == "ABC":
        end_line = visor_arc(0)
        T_arc = T_OPEN
        tool = EDGE
    else:
        end_line = side_arc(0)
        T_arc = T_SIDE
        tool = TIP

    n = round((T_HOME + T_LINE + T_arc)/dt) + 1
    n_home = round(T_HOME/dt)
    t = np.arange(n)*dt
    path = np.full((n, 3), np.nan)
    q = np.zeros((n, 4))
    visor = np.zeros(n)

    for k in range(n_home, n):
        s_line = motion_law(t[k] - T_HOME, T_LINE, law)
        s_arc = motion_law(t[k] - T_HOME - T_LINE, T_arc, law)
        q4 = WRIST
        if task == "ABC":
            visor[k] = OPENING*s_arc
            q4 = WRIST + (WRIST_B - WRIST)*(s_line - s_arc)

        if t[k] <= T_HOME + T_LINE:
            p = A + s_line*(end_line - A)
        elif task == "ABC":
            p = visor_arc(visor[k])
        else:
            p = side_arc(np.pi/2*s_arc)
        path[k] = rotate(p)
        q[k] = inverse(path[k], q4, tool)

    # home (all joints at zero) -> A
    for k in range(n_home):
        q[k] = motion_law(t[k], T_HOME)*q[n_home]

    return t, path, q, visor
