# Torques of the joints in the different cases, and choice of motors and reduction ratios.
import argparse

import numpy as np

from scara.motor_sizing import size_joint
from scara.simulation import simulate
from scara.trajectory import LAWS

parser = argparse.ArgumentParser()
parser.add_argument("--law", choices=LAWS, default="trapezoidal")
args = parser.parse_args()

# in ADE the robot does not carry anything
results = [simulate("ABC", args.law, 0.5),
           simulate("ABC", args.law, 1.0),
           simulate("ADE", args.law, 0.0)]

print("joint torques [N m]    q1     q2     q3     q4")
for res in results:
    C = res["torque"]
    C_rms = np.sqrt(np.mean(C**2, axis=0))
    C_peak = np.max(np.abs(C), axis=0)
    name = f"{res['task']} {res['payload']:g} kg"
    print(f"{name:12} rms  {C_rms[0]:6.2f} {C_rms[1]:6.2f} {C_rms[2]:6.2f} {C_rms[3]:6.2f}")
    print(f"{'':12} peak {C_peak[0]:6.2f} {C_peak[1]:6.2f} {C_peak[2]:6.2f} {C_peak[3]:6.2f}")

print()
print("Worst case and choice for each joint (torques divided by the efficiency)")
print("joint  worst case   rms [N m]  peak [N m]  motor     N   rms/rated  peak/max")
for j in range(4):
    m = size_joint(results, j)
    print(f"q{j + 1}     {m['run']:<11}  {m['rms']:9.2f}  {m['peak']:10.2f}  {m['motor']}  {m['N']:2d}"
          f"  {m['rms_ratio']:9.0%}  {m['peak_ratio']:8.0%}")
