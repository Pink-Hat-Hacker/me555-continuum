# ME555 Continuum Robotics

## Multi-tendon Retractable Continuum Robot
A three-tendon, 3D-printed (TPU 95A) continuum arm: CAD analysis, MuJoCo simulation, and ST3215 servo control.
*Design based on [SpiRobs](https://arxiv.org/pdf/2303.09861)*

## Team
- Dylan | [LinkedIn](https://www.linkedin.com/in/dylan-venditti) | [Github](https://github.com/dvendi1) | Subsystem: Arm, Housing
- Jarvis | [LinkedIn](https://www.linkedin.com/in/boyan-jiang-50385235a/) | [Github](https://github.com/jby17) | Subsystem: Arm
- Kevin | [LinkedIn](https://www.linkedin.com/in/kevinrivera1975) | [Github](https://github.com/Kreaver) | Subsystem: Arm
- Zoë | [LinkedIn](https://www.linkedin.com/in/zoe-yoyo-valladares/) | [Github](https://github.com/Pink-Hat-Hacker) | Subsystem: Modeling, Controls

## Repository

| Folder | Contents |
|---|---|
| [`matlab/`](matlab/) | STL geometry, log-spiral comparison, kinematics and tendon-force scripts |
| [`simulations/mujoco-1/`](simulations/mujoco-1/) | Standalone MuJoCo model of the arm (`cr_v19.xml`) |
| [`simulations/mujoco-2/opencr-mujoco/`](simulations/mujoco-2/opencr-mujoco/README.md) | SpiRob V20 teleoperation in sim and on hardware, built on [OpenCR-MuJoCo](https://github.com/ContinuumRoboticsLab/opencr-mujoco) |
| [`st3215_tendon_control/`](st3215_tendon_control/README.md) | Servo tension control, gamepad teleop and logs |
| [`creep_test/`](creep_test/readme.md) | Arduino rig for measuring TPU creep under repeated compression |

## Setup
Requires Python 3.12+. Run from the repository root.

**macOS / Linux**

1. Create the virtual environment: `python3 -m venv .venv`
2. Activate it: `source .venv/bin/activate`
3. Install dependencies: `python -m pip install -r requirements.txt`
4. Install the teleop package: `python -m pip install -e simulations/mujoco-2/opencr-mujoco`

**Windows (PowerShell)**

1. Create the virtual environment: `py -m venv .venv`
2. Activate it: `.\.venv\Scripts\Activate.ps1`
3. Install dependencies: `python -m pip install -r requirements.txt`
4. Install the teleop package: `python -m pip install -e simulations/mujoco-2/opencr-mujoco`

## Run

**Simulation viewer** (change tendon values in the Control panel)
```
cd simulations/mujoco-1
python -m mujoco.viewer --mjcf cr_v19.xml
```

**Keyboard teleop, simulated** (on macOS, use `mjpython` for the second command)
```
cd simulations/mujoco-2/opencr-mujoco
python make_spirob_model.py
python teleop.py --config spirob_v20_keyboard
```
Add `--with-real` to drive the physical arm.

**Servo teleop** (remove `--dry-run` to drive the servos)
```
cd st3215_tendon_control
python spirob_teleop.py --dry-run
```
Assign servo IDs first: see [`howto.md`](st3215_tendon_control/howto.md).
