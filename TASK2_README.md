# Task 2 MATLAB simulation

Open this folder in MATLAB and run `problem2_manipulability_control`.
After the plots, the animated arm replays automatically when Robotics
System Toolbox is available. Run `view_robot_task2` to replay the saved
results without rerunning the simulation. Close the replay window to stop.
The script implements the professor's controller:

`qdot = Jplus*Kp*(desired-position) + kw*(eye(4)-Jplus*J)*gradient`.

The position Jacobian, its four derivatives, and the manipulability gradient
are analytical in `openmanipulator_task2_model.m`. No additional toolbox is
needed for this simulation. It does not command the physical robot.

The script saves `task2_results.mat` in this folder and six plots, each in
PNG and vector PDF format, plus `comparison_summary.csv` in `task2_output`.
The comparison reruns the Task 1 control law with identical integration,
initial conditions and primary gain. Existing Task 1 files remain intact.

Defaults: initial joints all zero, target [0.2; 0.2; 0.15] meters, primary
gain 5, secondary gain 1000, duration 10 seconds. The secondary gain is
large numerically because manipulability is measured in cubic meters.
Integration uses ode45 with tight tolerances and a maximum step of 0.02 s.

Run `verify_task2` after the simulation to check analytical derivatives,
null-space decoupling, position-error dynamics and final manipulability.
Finite differences appear only in this independent verification function.

## Compliance with the professor's Jacobian clarification

Both task controllers use manually derived, explicitly coded formulas.
Neither uses `syms`, `sym`, `jacobian`, `matlabFunction`, symbolic
substitution, or a toolbox Jacobian to calculate the control law.
See `ANALYTICAL_DERIVATION.md` for the time-derivative derivation and
the connection between the equations and the implementation.

The existing repository's dynamics-generation scripts contain symbolic
code, but they are not dependencies of either task controller. Do not
include those unrelated scripts as the implementation of this assignment.
`verify_task2.m` is an optional development check, not a controller
dependency or a numerical Jacobian used by either simulation. It need
not be included in the submitted controller files.

The proof assumes a full-row-rank Jacobian and ideal velocity execution.
The implementation stops near a singularity rather than silently changing
the derived controller. No joint-limit or velocity-saturation model is
included. Manipulability need not rise monotonically during the position
transient, and gradient ascent does not guarantee a global optimum.
