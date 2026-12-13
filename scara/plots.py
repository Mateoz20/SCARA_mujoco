import matplotlib.pyplot as plt
import numpy as np

from .kinematics import dexterity, forward
from .trajectory import CELL_ANGLE, T_HOME, WRIST, keypoints, plan


def project(points, task):
    """2D coordinates in mm: ABC is seen from the side, ADE from above."""
    points = 1000*np.array(points)
    x, y, z = points[..., 0], points[..., 1], points[..., 2]
    if task == "ABC":
        return x*np.cos(CELL_ANGLE) + y*np.sin(CELL_ANGLE), z
    return x, y


def plot_motion(res):
    task = res["task"]
    t = res["t"]
    fig, ax = plt.subplots(1, 3, figsize=(13, 4), layout="constrained")

    x, y = project(res["path"], task)
    ax[0].plot(x, y, "k--", lw=1.2)
    x, y = project(res["tip"][t >= T_HOME], task)
    ax[0].plot(x, y, lw=1.2)
    for name, p in keypoints(task).items():
        x, y = project(p, task)
        ax[0].plot(x, y, "ko", ms=4)
        ax[0].annotate(name, (x, y), xytext=(6, 4), textcoords="offset points")
    if task == "ABC":
        ax[0].set_xlabel("r [mm]")
        ax[0].set_ylabel("z [mm]")
    else:
        ax[0].set_xlabel("x [mm]")
        ax[0].set_ylabel("y [mm]")
    ax[0].axis("equal")

    ax[1].plot(t, np.degrees(res["q"]), label=["q1", "q2", "q3", "q4"])
    ax[1].set_ylabel("q [deg]")
    ax[1].legend()

    ax[2].plot(t, 1000*res["error"])
    ax[2].set_ylabel("tip error [mm]")
    ax[2].set_xlim(0, t[-1])

    ax[1].set_xlabel("t [s]")
    ax[2].set_xlabel("t [s]")
    for a in ax:
        a.grid(alpha=0.3)
    return fig


def plot_contact(res):
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.5), layout="constrained")
    ax[0].plot(res["t"], np.degrees(res["visor_plan"]), "k--", lw=1.2, label="planned")
    ax[0].plot(res["t"], np.degrees(res["visor"]), label="simulated")
    ax[0].set_ylabel("visor opening [deg]")
    ax[0].legend()
    ax[1].plot(res["t"], res["force"])
    ax[1].set_ylabel("contact force [N]")
    for a in ax:
        a.set_xlabel("t [s]")
        a.grid(alpha=0.3)
    return fig


def plot_torques(results):
    """Joint torques of a list of simulations."""
    fig, ax = plt.subplots(2, 2, figsize=(9, 5.5), sharex=True, layout="constrained")
    ax = ax.flatten()
    for j in range(4):
        for res in results:
            ax[j].plot(res["t"], res["torque"][:, j], label=f"{res['payload']:g} kg")
        ax[j].set_ylabel(f"C{j + 1} [N m]")
        ax[j].grid(alpha=0.3)
    ax[2].set_xlabel("t [s]")
    ax[3].set_xlabel("t [s]")
    if len(results) > 1:
        ax[0].legend()
    return fig


def plot_workspace():
    """Dexterity in the vertical plane of the arm (it does not depend on q1)."""
    q2 = np.radians(np.linspace(-75, 75, 101))
    q3 = np.radians(np.linspace(-45, 45, 61))
    r = np.zeros((101, 61))
    z = np.zeros((101, 61))
    dex = np.zeros((101, 61))
    for i in range(101):
        for j in range(61):
            q = np.array([0, q2[i], q3[j], WRIST])
            p = forward(q)
            r[i, j] = 1000*p[0]
            z[i, j] = 1000*p[2]
            dex[i, j] = dexterity(q)

    fig, ax = plt.subplots(figsize=(6, 5), layout="constrained")
    surface = ax.pcolormesh(r, z, dex, shading="gouraud", vmin=0)
    fig.colorbar(surface, label="1/κ")

    t, path, q, visor = plan("ABC", dt=0.01)
    tip = [forward(q[k]) for k in range(len(t)) if t[k] >= T_HOME]
    x, y = project(tip, "ABC")
    ax.plot(x, y, "r", lw=1.5, label="ABC")
    ax.legend()
    ax.set_aspect("equal")
    ax.set_xlabel("r [mm]")
    ax.set_ylabel("z [mm]")
    ax.set_ylim(0, 850)
    ax.grid(alpha=0.3)
    return fig
