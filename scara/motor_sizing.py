# Choice of motor and reduction ratio with the alpha-beta method.
#   alpha = Cn^2/Jm                              depends only on the motor
#   beta = 2*(ddq_rms*C_rms + mean(ddq*C))       depends only on the load
# The motor can work only if alpha > beta, with tau = 1/N between tau_min and tau_max.
import numpy as np

EFFICIENCY = 0.95   # toothed belts (assumed)
MARGIN = 0.7        # the rms torque must stay below 70% of the rated one

# Mitsubishi HG-MR, from the datasheet:
# name, rated torque [Nm], max torque [Nm], inertia [kg m^2], max speed [rpm]
MOTORS = [
    ("HG-MR13", 0.32, 0.95, 0.03e-4, 6000),
    ("HG-MR23", 0.64, 1.90, 0.0865e-4, 6000),
]


def mean(t, x):
    return np.trapezoid(x, t)/(t[-1] - t[0])


def rms(t, x):
    return np.sqrt(mean(t, x**2))


def choose_ratio(motor, t, C, dq, ddq):
    """Smallest integer N that works with this motor, None if there isn't one.

    The optimal ratio would be very high because the robot is slow, so the
    smallest one is taken, it is easier to build.
    """
    name, Cn, Cmax, Jm, rpm_max = motor
    C_rms = rms(t, C)
    ddq_rms = rms(t, ddq)

    alpha = Cn**2/Jm
    beta = 2*(ddq_rms*C_rms + mean(t, ddq*C))
    if alpha < beta:
        return None
    root1 = np.sqrt(alpha - beta + 4*ddq_rms*C_rms)
    root2 = np.sqrt(alpha - beta)
    tau_min = np.sqrt(Jm)/(2*C_rms)*(root1 - root2)
    tau_max = np.sqrt(Jm)/(2*C_rms)*(root1 + root2)

    # limit on the motor speed
    w_max = rpm_max*2*np.pi/60
    tau_min = max(tau_min, np.max(np.abs(dq))/w_max)

    N = max(1, int(np.ceil(1/tau_max)))
    while N <= 1/tau_min:
        Cm = C/N + Jm*ddq*N
        if rms(t, Cm) <= MARGIN*Cn and np.max(np.abs(Cm)) <= Cmax:
            return N
        N += 1
    return None


def size_joint(results, j):
    """Motor and ratio of the joint j, for the simulation with the highest rms torque."""
    worst = results[0]
    for res in results:
        if rms(res["t"], res["torque"][:, j]) > rms(worst["t"], worst["torque"][:, j]):
            worst = res
    t = worst["t"]
    C = worst["torque"][:, j]/EFFICIENCY
    dq = worst["dq"][:, j]
    ddq = worst["ddq"][:, j]

    for motor in MOTORS:        # from the smallest one
        N = choose_ratio(motor, t, C, dq, ddq)
        if N is not None:
            name, Cn, Cmax, Jm, rpm_max = motor
            Cm = C/N + Jm*ddq*N
            return {"run": f"{worst['task']} {worst['payload']:g} kg",
                    "rms": rms(t, C), "peak": np.max(np.abs(C)),
                    "motor": name, "N": N,
                    "rms_ratio": rms(t, Cm)/Cn, "peak_ratio": np.max(np.abs(Cm))/Cmax}
    raise ValueError(f"no motor is strong enough for q{j + 1}")
