# RAPC-learning

RAPC-learning means **Robotic Arm Planning and Control Learning**. This repository records the learning process for robotic-arm planning and control based on the PlaCo vehicle-arm project.

The first stage uses small, understandable experiments to connect end-effector targets, forward kinematics, Jacobians, numerical inverse kinematics, constraints, trajectory timing, collision checks, posture selection, and disturbance compensation. Later stages will return to the original PlaCo C++ experiment and read its `KinematicsSolver`, wheel tasks, frame tasks, and QP formulation in detail.

## Repository contents

| Path | Purpose |
| --- | --- |
| `Placo/` | PlaCo source code, documentation, URDF models, and vehicle-arm experiments |
| `arm_ik_demo.py` | Fixed-base end-effector IK exercise using Pinocchio |
| `arm_collision_demo.py` | TCP protection-ball and box collision exercise |
| `arm_disturbance_demo.py` | Single-frame base-offset compensation exercise |
| `arm_tracking_demo.py` | Continuous base motion, delay, prediction, and joint-speed exercises |
| `*_trajectory.json` | Generated trajectories and replay data |
| `机械臂仿真学习笔记.md` | Ongoing learning notes, experiments, results, and source-reading plan |

The two original Word documents used as background material are kept outside this repository.

## Environment

The current workflow uses:

- WSL 2 Ubuntu for Pinocchio-based calculations and PlaCo C++ builds
- Python 3.10 in the WSL `placo_rpc` environment
- Pinocchio, NumPy, and SciPy for the learning scripts
- Windows Python with NumPy and Meshcat for browser playback
- CMake, Ninja, a C++17 compiler, Eigen, eiquadprog, JSONCPP, Boost, and PlaCo dependencies for the C++ experiments

The learning scripts load the robot model from:

```text
Placo/experiments/vehicle_arm/vehicle_arm.urdf
```

Keep this path when moving the repository. The scripts use paths relative to the repository root.

## Python playback environment on Windows

The existing local environment can be used for Meshcat playback:

```powershell
cd D:\EAI\RPC
.\.venv-meshcat\Scripts\python.exe -m pip install numpy meshcat scipy
```

## Run the learning exercises

Generate an IK trajectory in WSL:

```powershell
cd D:\EAI\RPC
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B /mnt/d/EAI/RPC/arm_ik_demo.py'
```

Play it in Meshcat:

```powershell
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\arm_ik_trajectory.json --speed 0.5
```

Run the collision exercise:

```powershell
.\.venv-meshcat\Scripts\python.exe -X utf8 .\arm_collision_demo.py --view
```

Generate the single-frame disturbance replay:

```powershell
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B /mnt/d/EAI/RPC/arm_disturbance_demo.py --export-replay'
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\arm_disturbance_replay.json
```

Run the continuous tracking comparison:

```powershell
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B /mnt/d/EAI/RPC/arm_tracking_demo.py'
```

Export the bounded-velocity replay and open it in Meshcat:

```powershell
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B /mnt/d/EAI/RPC/arm_tracking_demo.py --export-replay bounded'
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\arm_tracking_bounded_replay.json
```

## Build and run the original PlaCo baseline

The original C++ vehicle-arm experiment is built with PlaCo and its dependencies. The repository README and experiment README contain the general build instructions. The local verified build used a separate WSL environment with Eigen 3.4 and Pinocchio 3.8.

After configuring the WSL build environment, run:

```bash
export LD_LIBRARY_PATH="$HOME/.cache/placo-rpc-env/lib"
"$HOME/.cache/placo-rpc-build-eigen3/vehicle_arm_experiment" \
  /mnt/d/EAI/RPC/Placo/experiments/vehicle_arm/vehicle_arm.urdf \
  /mnt/d/EAI/RPC/placo_vehicle_arm_baseline.json
```

Then play the exported trajectory from Windows:

```powershell
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\placo_vehicle_arm_baseline.json --speed 0.25
```

The baseline experiment runs a 1 kHz solver loop and exports every tenth solver step. It checks the unified model layout, wheel motion, arm compensation, TCP tracking, planar base motion, and wheel constraint closure.

## Learning progress

The current progress and the next source-reading tasks are maintained in [机械臂仿真学习笔记.md](机械臂仿真学习笔记.md).

The first week focused on basic concepts and small experiments. The next stage starts from the PlaCo vehicle-arm straight-line experiment and follows one solver cycle into `KinematicsSolver`, `WheelTask`, `FrameTask`, joint limits, velocity limits, and the QP formulation.
