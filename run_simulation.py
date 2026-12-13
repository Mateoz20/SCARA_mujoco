# Simulate one task and show the robot.
#   python run_simulation.py                 opening of the visor (ABC)
#   python run_simulation.py --task ADE      inspection of the side
import argparse
import time
from pathlib import Path

import mujoco.viewer
import numpy as np

from scara.simulation import load_model, set_position, simulate
from scara.trajectory import LAWS, T_HOME


def print_results(res):
    error = 1000*res["error"]
    print(f"task {res['task']}, {res['law']} law, payload {res['payload']:g} kg, {res['t'][-1]:g} s")
    print(f"tip error: max {np.nanmax(error):.2f} mm, mean {np.nanmean(error):.2f} mm")
    if res["task"] == "ABC":
        print(f"visor opening: {np.degrees(res['visor'][-1]):.1f} deg, max contact force {max(res['force']):.1f} N")
    print("joint    min [deg]  max [deg]  speed [deg/s]  peak torque [N m]  rms torque [N m]")
    moving = res["t"] >= T_HOME
    for j in range(4):
        q = np.degrees(res["q"][:, j])
        speed = np.degrees(np.max(np.abs(res["dq"][moving, j])))
        C = res["torque"][:, j]
        print(f"q{j + 1}      {q.min():9.1f}  {q.max():9.1f}  {speed:13.1f}"
              f"  {np.max(np.abs(C)):17.2f}  {np.sqrt(np.mean(C**2)):16.2f}")


def save_results(res, folder):
    from scara.plots import plot_contact, plot_motion, plot_torques

    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    name = f"{res['task']}_{res['law']}"
    plot_motion(res).savefig(folder/f"{name}_motion.png", dpi=150)
    plot_torques([res]).savefig(folder/f"{name}_torques.png", dpi=150)
    if res["task"] == "ABC":
        plot_contact(res).savefig(folder/f"{name}_contact.png", dpi=150)
    table = np.column_stack([res["t"], res["q"], res["visor"], res["tip"], res["torque"], res["force"]])
    np.savetxt(folder/f"{name}.csv", table, fmt="%.6f", delimiter=",", comments="",
               header="t,q1,q2,q3,q4,visor,x,y,z,C1,C2,C3,C4,contact")
    print("saved in", folder)


def show(res):
    """Replay the simulation in real time until the window is closed."""
    model, data = load_model(res["task"], res["payload"])
    t = res["t"]
    with mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as viewer:
        start = time.time()
        while viewer.is_running():
            now = time.time() - start
            if now > t[-1] + 1.5:       # wait 1.5 s and start again
                start = time.time()
                now = 0
            k = min(int(now/model.opt.timestep), len(t) - 1)
            with viewer.lock():
                set_position(model, data, res, k)
            viewer.sync()
            time.sleep(1/60)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--task", choices=["ABC", "ADE"], default="ABC")
    parser.add_argument("--law", choices=LAWS, default="trapezoidal")
    parser.add_argument("--payload", type=float, help="mass on the gripper [kg], default 0.5 for ABC and 0 for ADE")
    parser.add_argument("--no-viewer", action="store_true", help="do not open the 3D window")
    parser.add_argument("--save", metavar="FOLDER", help="save plots and data")
    args = parser.parse_args()

    res = simulate(args.task, args.law, args.payload)
    print_results(res)
    if args.save:
        save_results(res, args.save)
    if not args.no_viewer:
        show(res)
