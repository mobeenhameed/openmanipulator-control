%% phase 2: task 1 on the robot
% task 1 control law but q is measured from the robot at every sample, and qdot is sent with
% writeVelocities in velocity mode
clc; clear; close all;

cfg.pd       = [0.20; 0.20; 0.15];  % desired position 
cfg.Kp       = 5;                   % gain
cfg.kw       = 0;                   % null-space gain
cfg.dt       = 0.04;                % sample time (s)
cfg.T        = 10;                  % run length (s)
cfg.qdotMax  = 0.5;                 % joint speed limit (rad/s) = 28.6 deg/s
cfg.accTime  = 0;                   % servo acceleration time in velocity mode (s), 0 = off
cfg.homeTime = 2;                   % time to move to home in position mode (s)
cfg.dryRun   = false;               

R = run_dik_robot(1, cfg);
