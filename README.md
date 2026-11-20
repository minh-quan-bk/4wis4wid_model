# Robot Research - 4WIS4WID Model Project

## Overview

This repository contains a MATLAB/Simulink model for robotic vehicle control, specifically implementing the **4 Wheel Independent Steering (4WIS)** and **4 Wheel Independent Drive (4WID)** control system.

## Project Structure

```
new_model/
├── .gitignore              # Git ignore rules for Simulink projects
├── README.md               # This file
├── slprj/                  # Simulink project directory (not committed)
│   ├── _jitprj/           # JIT compilation artifacts
│   ├── _sfprj/            # Solver configuration
│   └── sim/               # Simulation results
├── .slx files/             # Compiled Simulink models:
│   ├── Lee_4WIS4WID.slx     # Main model
│   ├── Lee_4WIS4WID_straight_a.slx
│   ├── Lee_4WIS4WID_straight_b.slx
│   ├── Lee_4WIS4WID_straight_c.slx
│   └── Lee_4WIS4WID_straight_d.slx
├── .m files/               # MATLAB scripts and functions:
│   ├── init_4WIS4WID.m     # Model initialization script
│   ├── build_4WIS4WID_model.m  # Model building script
│   ├── run_all_cases.m     # Runs all simulation cases
│   └── [*.m]               # Additional MATLAB functions
```

## Components

### Control Strategies
- **DynamicControllerPI.m** - PI (Proportional-Integral) controller
- **DynamicControllerSMC.m** - Sliding Mode Controller (SMC)
- **DynamicController.m** - General dynamic controller
- **KinematicControlLaw.m** - Kinematic control law implementation
- **Disturbance.m** - Disturbance handling

### Plant Model
- **PlantODE.m** - System differential equations
- **robotModel.m** - Robot kinematic/dynamic model

## Getting Started

1. Open MATLAB and navigate to this directory
2. Run `init_4WIS4WID.m` to initialize the model
3. Use `run_all_cases.m` to execute all simulation cases

## Simulation Scenarios

Select with `sim_case = '<name>'; init_4WIS4WID; out = sim('Lee_4WIS4WID');`

| `sim_case` | Description |
|---|---|
| `straight_a` … `straight_d` | Paper Fig. 4/5, straight line from 4 initial poses |
| `circle`, `circle_pi` | Paper Fig. 6/8, SMC vs PI |
| `rose` | Paper Fig. 7 |
| `square` | 4 × 4 m square, sharp 90° corners (stop on the vertex, turn the body, go), 2 laps |
| `zigzag` | Open zig-zag, 106° turns, 0.25 m fillets |
| `warehouse` | Serpentine pick route through 3 rack aisles (heading follows the path) |
| `warehouse_crab` | Same route with constant heading: pure 4WIS crab motion |
| `racing` | Closed circuit (sweeper, hairpin, chicane), up to 2.5 m/s, 2 laps |

The extra scenarios are produced by `pathTrajectory.m`: waypoints → corner
fillets → curvature/acceleration-limited speed profile → Gaussian smoothing in
time, which yields consistent `qd`, `qd_dot`, `qd_ddot` (including
θ̈_d for the Eq. 28 feed-forward). To add your own, add a `case` in
`init_4WIS4WID.m` with a `spec` struct (see the help of `pathTrajectory`).
`run_all_cases.m` runs them (`run_extra = true`) and prints RMS tracking errors.

## Build Instructions

To rebuild the Simulink model:
```matlab
addpath('full/path/to/new_model');
build_4WIS4WID_model;
```

## Notes for Git Users

- **DO NOT commit:** `.slx` files, `slprj/` contents, `.mat` files, generated plots
- **DO commit:** `.m` MATLAB scripts, configuration files, documentation
- The `.gitignore` file is configured to exclude compiled artifacts while preserving source code

## License

Copyright 2024. All rights reserved.
