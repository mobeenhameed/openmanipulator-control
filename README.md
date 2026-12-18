# OpenManipulator-X motion control and dynamics

Analytical motion control for a four-joint ROBOTIS arm, with saved simulation and physical feedback runs. The project studies how Cartesian tracking and manipulability interact, and how identified dynamics inform joint control.

![Simulated OpenManipulator-X configuration from the saved MATLAB replay](task2_output/07_arm_preview.png)

## Experiments

| Experiment | What to inspect |
| --- | --- |
| Cartesian position control | [Controller](problem1_position_control.m) and [recorded Cartesian tracking](robot_output_task1/task1_20261110_160301_03_cartesian_position.png) |
| Null-space manipulability | [Controller](problem2_manipulability_control.m), [analytical derivation](ANALYTICAL_DERIVATION.md), and [comparison data](task2_output/comparison_summary.csv) |
| Measured feedback | [Position error from the physical run](robot_output_task2/task2_20261110_155821_04_position_error.png) and [setup notes](docs/upstream-readme.md) |
| Computed torque and robust joint control | The later local experiments used an identified model, simulated inertia mismatch, and instrumented hardware runs. The chart below is one archived computed-torque run; that later implementation is outside this snapshot. |

In the saved matched simulation, final manipulability was **0.00971 m³** with position-only control and **0.01102 m³** with the secondary objective. These are simulation results.

![Recorded joint tracking error from a separate computed-torque hardware run](docs/portfolio/manipulator-tracking.webp)

## Start in simulation

Run `problem1_position_control` or `problem2_manipulability_control` from the repository directory in MATLAB. The arm animation uses Robotics System Toolbox and the ROBOTIS models submodule. See the [simulation notes](TASK2_README.md) and [archived setup](docs/upstream-readme.md) for details.

For hardware, set DYNAMIXEL_SDK_ROOT to the DynamixelSDK checkout. For parameter identification, add CasADi to the MATLAB path or set CASADI_ROOT to its MATLAB package folder.

For hardware, set DYNAMIXEL_SDK_ROOT to the DynamixelSDK checkout. For parameter identification, add CasADi to the MATLAB path or set CASADI_ROOT to its MATLAB package folder.

The separate [ROS 2 project](https://github.com/mobeenhameed/openmanipulator-ros2) covers the team’s ROS packages and hardware integration. The MATLAB work builds on the [course starter repository](https://github.com/lfrecalde1/OpenManipulator-X).

## Credits

The original Git history credits fer, Benjamin Orr, Yami1106 and Mobeen Hameed.
