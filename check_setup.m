%% check_setup.m - hardware check for the OpenManipulator-X (written by setup_robot.sh)
% Run from the repo root with the robot powered and plugged in.
% Steps 1-3 do not move the robot. Step 4 switches to velocity mode
% (torque turns off for a moment, so SUPPORT THE ARM) and sends zero velocities.
clc; clear; close all;

%% 1) Libraries
run('init_libraries.m');
addpath('Communication_Code');
assert(~isempty(which('dynamixel_sdk.h')), 'dynamixel_sdk.h not on path: check init_libraries.m');
assert(~isempty(which('libdxl_x64_c.so')), 'libdxl_x64_c.so not found: rerun setup_robot.sh');
fprintf('[ok] SDK found\n');

%% 2) Serial port
ports = serialportlist("available"); disp(ports);
assert(any(contains(ports, "/dev/ttyUSB")), ...
    'No /dev/ttyUSB* port: check USB cable and robot power (and log out/in once after setup)');
fprintf('[ok] serial port found\n');

%% 3) Connect and read (no motion)
robot = Robot();
r = robot.getJointsReadings();
fprintf('[ok] connected. Joint angles (deg): %s\n', mat2str(r(1,:), 4));

%% 4) Timing of one control cycle (read + zero-velocity write)
input('Hold the arm, then press Enter to switch to velocity mode...', 's');
robot.writeMode('v');
cleanup = onCleanup(@() robot.writeVelocities([0 0 0 0]));
N = 200; dt = zeros(1, N);
for k = 1:N
    t0 = tic;
    r = robot.getJointsReadings();
    robot.writeVelocities([0 0 0 0]);
    dt(k) = toc(t0);
end
fprintf('[ok] read+write cycle: mean %.1f ms, max %.1f ms\n', 1e3*mean(dt), 1e3*max(dt));
fprintf('     use a sample time above the max, e.g. %.0f ms\n', 1e3*ceil(1.5*max(dt)/0.005)*0.005);
