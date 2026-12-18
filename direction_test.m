%% direction_test.m - check that the robot moves the way the model expects
% Part A (position mode): moves ONE joint at a time to +15 deg and back.
%   Watch the arm and compare with the expected motion printed for each joint.
% Part B (velocity mode): commands +10 deg/s on ONE joint for 1 s, then -10 deg/s
%   for 1 s, and checks that the measured angle really went up by about +10 deg.
% Small motions only. Keep a hand near the power switch.
clc; clear all; close all;
run('init_libraries.m'); addpath('Communication_Code');
robot = Robot();
cleanup = onCleanup(@() robot.writeVelocities([0 0 0 0]));

expect = { ...
  'base turns COUNTER-clockwise seen from above (arm swings to the robot''s LEFT)', ...
  'shoulder tilts the whole arm FORWARD / DOWN', ...
  'elbow tilts the forearm DOWN', ...
  'wrist tips the gripper DOWN'};

%% Part A: position mode
input('SUPPORT THE ARM (position mode switch), press Enter...', 's');
robot.writeMode('p'); robot.writeTime(1.5); robot.writeMotorState(true);
robot.writeJoints([0 0 0 0]); pause(2);
pA = zeros(3,4);
for j = 1:4
    goal = [0 0 0 0]; goal(j) = 15;
    fprintf('\nJoint %d -> +15 deg. EXPECTED: %s\n', j, expect{j});
    robot.writeJoints(goal); pause(2);
    r = robot.getJointsReadings();
    q = deg2rad(r(1,:)');
    p = openmanipulator_task2_model(q);
    fprintf('  measured q = %s deg,  model p = [%.3f %.3f %.3f] m\n', mat2str(r(1,:),3), p);
    a = input('  Did the arm move as EXPECTED? (y/n): ', 's');
    pA(:,j) = p; okA(j) = strcmpi(a, 'y'); %#ok<SAGROW>
    robot.writeJoints([0 0 0 0]); pause(2);
end

%% Part B: velocity mode
input(sprintf('\nSUPPORT THE ARM (velocity mode switch), press Enter...'), 's');
robot.writeMode('v'); robot.writeVelocities([0 0 0 0]); robot.writeTime(0, 0);
fprintf('You can let go.\n');
for j = 1:4
    r0 = robot.getJointsReadings();
    v = [0 0 0 0]; v(j) = 10;
    robot.writeVelocities(v);  pause(1.0);
    r1 = robot.getJointsReadings();
    robot.writeVelocities(-v); pause(1.0);
    robot.writeVelocities([0 0 0 0]); pause(0.3);
    dq = r1(1,j) - r0(1,j);
    fprintf('Joint %d: commanded +10 deg/s for 1 s -> measured change %+.1f deg (expect about +10)\n', j, dq);
    okB(j) = dq > 5; %#ok<SAGROW>
end
robot.writeVelocities([0 0 0 0]);

fprintf('\nSUMMARY  (position direction matches model / velocity mode works)\n');
for j = 1:4
    fprintf('  joint %d: %s / %s\n', j, string(okA(j)), string(okB(j)));
end
