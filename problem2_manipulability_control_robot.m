%% phase 2: Task 2 on the robot
% task 2 control law but q is measured from the robot at every sample, and qdot is sent with
% writeVelocities in velocity mode
clc; clear; close all;

cfg.pd       = [0.20; 0.20; 0.15];  % desired position 
cfg.Kp       = 5;                   % gain
cfg.kw       = 1000;                % null-space gain
cfg.dt       = 0.04;                % sample time (s)_setup
cfg.T        = 10;                  % run length (s)
cfg.qdotMax  = 0.5;                 % joint speed limit (rad/s) = 28.6 deg/s
cfg.accTime  = 0;                   % servo acceleration time in velocity mode (s), 0 = off
cfg.homeTime = 2;                   % time to move to home in position mode (s)
cfg.dryRun   = false;               

R = run_dik_robot(2, cfg);
