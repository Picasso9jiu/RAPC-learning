# Experiment 1: unified vehicle-arm URDF model

This standalone C++ experiment verifies a single PlaCo kinematic chain made of:

- a PlaCo-provided six-DoF free-flyer for the vehicle body;
- four continuous wheel joints;
- a six-DoF serial arm;
- a red `torch` body followed by an explicit green `tcp` frame at its physical tip.

The experiment commands equal wheel speeds and applies four rolling/no-slip
`WheelTask` instances, making the vehicle move in a straight line along world
`+X`. At the same time, a time-varying `FrameTask` commands the TCP to move
along the world-frame displacement `(0.50, 0.10, 0.20) m` while keeping its
orientation. The TCP path therefore maintains a fixed nonzero angle to the
vehicle's `+X` path. With the default parameters the vehicle travels `0.50 m`;
the arm supplies the relative `(0.00, 0.10, 0.20) m` Cartesian motion.

The second and third arm links are lengthened to `0.36 m` and `0.34 m`.
Together with the explicit TCP at the end of the `0.15 m` torch, this places
the initial tool point outside the chassis footprint. The initial `joint1`
value is `-pi/2 rad` (`-90 deg`, clockwise when viewed from `+Z`), so the arm
points toward vehicle `-Y` and the TCP starts beyond the chassis side edge.

## Build

From the repository root:

```bash
cmake -S . -B build \
  -DPLACO_BUILD_EXPERIMENTS=ON \
  -DCMAKE_PREFIX_PATH=/path/to/placo/dependencies
cmake --build build --target vehicle_arm_experiment -j
```

## Run

The compiled-in URDF path is used by default:

```bash
./build/vehicle_arm_experiment
```

An alternate URDF can be passed explicitly:

```bash
./build/vehicle_arm_experiment \
  /absolute/path/to/vehicle_arm.urdf \
  /tmp/vehicle_arm_trajectory.json
```

The program returns zero only when all model, base-motion, arm-compensation,
TCP-pose, planar-motion, and wheel-closure checks pass.

The optional second argument is a JSON trajectory containing the complete
Pinocchio configuration vector and the exact world pose of every visual link
for each sampled frame.

## Visualization

The standalone Meshcat player in this directory reads primitive geometry
directly from the URDF and replays the link poses exported by the C++ program.
It renders the complete vehicle-arm model, ground, vehicle path, planned TCP
target path (orange), moving TCP target (yellow), and the physical TCP's actual
path (green). It does not load the PlaCo Python extension.

The only Python-side runtime dependencies are NumPy and Meshcat:

```bash
python -m pip install numpy meshcat
```

One-command build, simulation, and visualization:

```bash
./experiments/vehicle_arm/run_visualization.sh
```

Meshcat prints a Viewer URL; open it in a browser. The animation loops until
`Ctrl+C`. Play once or change speed with:

```bash
./experiments/vehicle_arm/run_visualization.sh --once --speed 0.5
```

Without starting Meshcat, validate the generated trajectory with:

```bash
python experiments/vehicle_arm/visualize.py \
  --trajectory experiments/vehicle_arm/vehicle_arm_trajectory.json \
  --check
```

## Modeling note

`RobotWrapper` always adds a Pinocchio free-flyer before the URDF root. For
that reason `base_link`, rather than an explicit `world` link, is the root of
this URDF.

Four coplanar ideal wheels produce redundant no-slip equations. PlaCo's hard
equality rewrite expects independent rows, so all four wheel tasks use a high
soft weight and the experiment checks their residual numerically.
