# MuJoCo simulation of the robot with a computed-torque control.
# The control does not know about the visor, so the push on it is a disturbance.
from pathlib import Path

import mujoco
import numpy as np

from .trajectory import plan

MODEL = Path(__file__).parent.parent/"model"/"scara4dof.xml"

KP = 1e4
KD = 200        # = 2*sqrt(KP), critical damping
T_FILTER = 0.005


def load_model(task, payload):
    model = mujoco.MjModel.from_xml_path(str(MODEL))
    data = mujoco.MjData(model)
    model.body("payload").mass = payload
    mujoco.mj_setConst(model, data)     # needed after changing a mass
    # look from the side where the arm works
    if task == "ABC":
        model.vis.global_.azimuth = 122
    else:
        model.vis.global_.azimuth = -20
    return model, data


def contact_force(model, data):
    """Force between the gripper and the visor [N]."""
    visor = model.body("visor").id
    total = np.zeros(3)
    f = np.zeros(6)
    for i in range(data.ncon):
        contact = data.contact[i]
        body1 = model.geom_bodyid[contact.geom1]
        body2 = model.geom_bodyid[contact.geom2]
        if body1 == visor or body2 == visor:
            mujoco.mj_contactForce(model, data, i, f)
            R = contact.frame.reshape(3, 3)
            total += R.T @ f[:3]
    return np.linalg.norm(total)


def simulate(task="ABC", law="trapezoidal", payload=None):
    """Simulate a whole task and return the results in a dictionary."""
    if payload is None:
        payload = 0.5 if task == "ABC" else 0.0     # in ADE nothing is carried
    model, data = load_model(task, payload)
    dt = model.opt.timestep
    t, path, q_plan, visor_plan = plan(task, law, dt)

    n = len(t)
    q = np.zeros((n, 4))
    dq = np.zeros((n, 4))
    ddq = np.zeros((n, 4))
    torque = np.zeros((n, 4))
    tip = np.zeros((n, 3))
    visor = np.zeros(n)
    force = np.zeros(n)

    data.qpos[:4] = q_plan[0]
    q_ref = q_plan[0].copy()
    dq_ref = np.zeros(4)

    for k in range(n):
        # second order filter on the reference, because the trapezoidal law
        # has steps in the acceleration
        ddq_ref = (q_plan[k] - q_ref - 2*T_FILTER*dq_ref)/T_FILTER**2

        # computed torque: M*(ddq_ref + KP*e + KD*de) + gravity and Coriolis
        mujoco.mj_step1(model, data)
        acc = np.zeros(model.nv)        # 5 joints, the last one is the visor
        acc[:4] = ddq_ref + KP*(q_ref - data.qpos[:4]) + KD*(dq_ref - data.qvel[:4])
        M_acc = np.zeros(model.nv)
        mujoco.mj_mulM(model, data, M_acc, acc)
        data.ctrl[:] = M_acc[:4] + data.qfrc_bias[:4]

        q[k] = data.qpos[:4]
        dq[k] = data.qvel[:4]
        visor[k] = data.qpos[4]
        torque[k] = data.ctrl
        tip[k] = data.site(task).xpos

        mujoco.mj_step2(model, data)
        ddq[k] = data.qacc[:4]
        force[k] = contact_force(model, data)

        dq_ref = dq_ref + dt*ddq_ref
        q_ref = q_ref + dt*dq_ref

    error = np.linalg.norm(tip - path, axis=1)
    return {"task": task, "law": law, "payload": payload, "t": t,
            "q": q, "dq": dq, "ddq": ddq, "torque": torque,
            "path": path, "tip": tip, "error": error,
            "visor": visor, "visor_plan": visor_plan, "force": force}


def set_position(model, data, res, k):
    """Put the robot and the visor where they were at the step k, to draw them."""
    data.qpos[:4] = res["q"][k]
    data.qpos[4] = res["visor"][k]
    mujoco.mj_forward(model, data)
