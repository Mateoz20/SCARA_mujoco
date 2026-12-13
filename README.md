# 4-DOF robot arm for helmet-visor handling (MuJoCo)

A 4-axis robot arm that pushes open the visor of a helmet, then inspects the side of the helmet. The visor is free on its hinge: it moves only because the gripper touches it. The arm was designed in SolidWorks; here it is simulated in MuJoCo with Python, from the planned path to the choice of the motors.

![The arm opens the visor](media/abc.gif)

## Installation and usage

MuJoCo does not have to be downloaded separately: it is a Python package and is installed at step 5.

**1. Install Python** 3.10 or later from [python.org](https://www.python.org/downloads/). On Windows, tick *Add python.exe to PATH* in the installer. Check it in a terminal:

```
python --version
```

**2. Download the project.** On the GitHub page press *Code*, then *Download ZIP*, and extract it. Or, with git:

```
git clone https://github.com/Mateoz20/scara-helmet-mujoco.git
```

**3. Open a terminal in the project folder**, the one with `run_simulation.py`. On Windows, open the folder in File Explorer, click on the address bar, type `cmd` and press Enter. On macOS and Linux, open a terminal and type `cd` followed by the path of the folder.

**4. Create a virtual environment** (optional, it keeps the packages of this project separate from the others):

```
python -m venv .venv
```

Then activate it, on Windows with

```
.venv\Scripts\activate.bat
```

and on macOS and Linux with

```
source .venv/bin/activate
```

The environment has to be activated again in every new terminal.

**5. Install MuJoCo and the other packages** (only the first time):

```
python -m pip install -r requirements.txt
```

**6. Run the simulation:**

```
python run_simulation.py
```

After a few seconds the results are printed and a 3D window opens, where the robot repeats the task until you close it.

| Command | What it does |
|---|---|
| `python run_simulation.py` | opens the visor (task ABC) with 0.5 kg on the gripper |
| `python run_simulation.py --payload 1` | same task with 1 kg |
| `python run_simulation.py --task ADE` | inspects the side of the helmet, without payload |
| `python run_simulation.py --law quintic` | other motion law (`trapezoidal`, `cycloidal` or `quintic`) |
| `python run_simulation.py --no-viewer --save results` | no window, saves plots and data in the folder `results` |
| `python size_motors.py` | prints the joint torques and chooses motor and gear ratio of every joint |

In the 3D window, drag with the left mouse button to turn the view and with the right button to move it. Use the wheel to zoom.

### If something does not work

- **`python` is not recognized**: on Windows try `py` instead of `python`, or install Python again with *Add python.exe to PATH* ticked. On macOS and Linux try `python3`.
- **`pip` is not found**: use `python -m pip` as above (`python3 -m pip` on macOS and Linux).
- **macOS, error about `mjpython`**: there the 3D window must be started with `mjpython run_simulation.py`. The command is installed together with MuJoCo.
- **`No module named mujoco`**: the packages were installed for another Python, or the virtual environment is not active. Repeat steps 4 and 5 in the same terminal.

## The two tasks

| ABC: opening the visor | ADE: side inspection |
|---|---|
| ![Task ABC](media/abc.png) | ![Task ADE](media/ade.png) |
| Straight line of 100 mm to the lower edge of the visor, then a 70° arc of radius 210.9 mm about the hinge, pushing the edge from below. | Line to the front of the helmet, then a quarter circle of radius 250 mm around it. |

Both start with a 2 s move from the home position to point A. The robot stops at every keypoint.

## How it works

1. **Path** (`scara/trajectory.py`): keypoints joined by lines and arcs in Cartesian space, travelled with a trapezoidal, cycloidal or quintic law.
2. **Inverse kinematics** (`scara/kinematics.py`): closed form. Four joints for a point in space leave one free choice, so the wrist angle is imposed: −15°, except in ABC, where the gripper arrives tilted up by 15° and turns down with the visor, to push its edge along the arc.
3. **Simulation** (`scara/simulation.py`): the joints follow the references under computed-torque control, with a time step of 1 ms. The controller compensates gravity, inertia and Coriolis terms of the arm, but it does not know the visor: the push is a disturbance.
4. **Motor sizing** (`scara/motor_sizing.py`): α–β method on the torques of ABC with 0.5 and 1 kg on the gripper and of ADE without payload.

The model in `model/scara4dof.xml` has the masses and inertias of the CAD parts. Frames and covers are drawn see-through, so that motors, belts and pulleys are visible, with the two belt stages of q2 in the turret; for a solid robot set the last number of `rgba` to 1 in the materials `aluminium` and `cover`. The hinge of the visor is the line through the centres of its two side discs.

### Contact

Only simple shapes collide: the bevelled end of the gripper, three capsules along the lower edge of the visor and a block for the chin guard. The other parts pass through each other. The mass of the visor (0.2 kg), the friction of the hinge (0.3 N m, enough to hold the visor where it is left) and the friction coefficient between gripper and visor (0.2, smooth plastic) are assumed values, not measurements. They are in the model file and can be changed there.

## Results

| | ABC | ADE |
|---|---|---|
| Tip error, max / mean | 1.28 / 0.74 mm | 1.47 / 0.63 mm |
| Visor opening, planned / simulated | 70° / 70.1° | – |
| Contact force, max | 4.0 N | – |
| q2 | 0° to 65.3° | −33.4° to 64.5° |
| q3 | −42.4° to 34.7° | −43.2° to 39.2° |
| q4 | −15.3° to 15.0° | −15.0° to 0° |

The values of ABC are with 0.5 kg on the gripper; in ADE the robot carries nothing. The tip error comes from the delay of the filter on the joint references and, in ABC, from the push on the visor.

Joint torques, rms / peak in N m. ABC is checked with the two payloads required by the project. The payload is a mass fixed to the gripper; the visor has its own mass.

| | q1 | q2 | q3 | q4 |
|---|---|---|---|---|
| ABC, 0.5 kg | 0.04 / 0.15 | 1.95 / 3.44 | 3.49 / 4.47 | 0.75 / 0.98 |
| ABC, 1 kg | 0.05 / 0.22 | 2.26 / 5.32 | 5.23 / 6.29 | 1.32 / 1.56 |
| ADE, no payload | 0.03 / 0.08 | 3.00 / 4.55 | 1.32 / 1.36 | 0.00 / 0.00 |

The step in the torques of ABC at about 5.2 s is the visor: the gripper reaches the edge and has to overcome its weight and the friction of the hinge.

![Joint torques of task ABC](media/abc_torques.png)

![Visor opening and contact force](media/abc_contact.png)

![Path, joint angles and tip error of task ABC](media/abc_motion.png)

Motors and gear ratios for the worst case of each joint (ADE for q2, ABC with 1 kg for the others):

| Joint | Motor | Gear ratio | rms / rated torque |
|---|---|---|---|
| q1 base | Mitsubishi HG-MR13 | 1 | 18 % |
| q2 shoulder | Mitsubishi HG-MR13 | 15 | 66 % |
| q3 elbow | Mitsubishi HG-MR13 | 25 | 69 % |
| q4 wrist | Mitsubishi HG-MR13 | 7 | 62 % |

Dexterity in the vertical plane of the arm (1 is isotropic, 0 is singular), with the path of task ABC:

<img src="media/workspace.png" alt="Dexterity map of the workspace" width="480">

## Files

```
run_simulation.py     run a task and show it
size_motors.py        choose motors and gear ratios
render_media.py       render the pictures in media/
scara/                kinematics, trajectories, simulation, motor sizing, plots
model/                MuJoCo model and meshes
```

## License

Code, model and robot meshes are released under the [MIT License](LICENSE). The helmet (`model/meshes/helmet_shell.stl`, `helmet_visor.stl`) was downloaded from GrabCAD; it belongs to its original author and is not covered by the MIT licence.

## Author

**Mateo Zeneli**, Industrial Robotics course project, Politecnico di Milano.
