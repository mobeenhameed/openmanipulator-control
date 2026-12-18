% Task 1, DifferentialInverseKinematicsController.m.
% Simulation 
clc; clear; close all;
cd(fileparts(mfilename('fullpath')));

%% Time Variables
dt = 0.05;
Tfinal = 5;
t = 0:dt:Tfinal;

%% The URDF has 6 movable joints: 4 arm joints + 2 gripper joints.
q = [0; 0; 0; 0];
%% Geometric parameters
params.a0 = 0.012;
params.d1 = 0.0595;
params.a1 = 0.024;
params.d2 = 0.128;
params.a2 = 0.124;
params.ell_e = 0.12;

%% Desired Location of the end effector
x_des = [0.20; 0.20; 0.15];
Kp = 5.0;

qHist = zeros(numel(q), length(t));
qdotHist = zeros(numel(q), length(t));
xHist = zeros(3, length(t));
errHist = zeros(3, length(t));

%% Simulate differential inverse kinematics controller
for k = 1:length(t)
    %% Forward Kinematic
        [x, J] = robotModel(q,params);

    %% Save data
    qHist(:, k) = q;
    xHist(:, k) = x;
    errHist(:, k) = x_des - x;
    %% Control Law
        qdot = pinv(J) * (Kp * (x_des - x));
    qdotHist(:, k) = qdot;

    if k < length(t)
        q = q + dt*qdot;
    end
end

%% Report plots
figure('Name','Joint angles');
plot(t,qHist','LineWidth',1.5); grid on;
xlabel('Time (s)'); ylabel('Joint angle (rad)');
legend('q_1','q_2','q_3','q_4');
figure('Name','Joint velocities');
plot(t,qdotHist','LineWidth',1.5); grid on;
xlabel('Time (s)'); ylabel('Joint velocity (rad/s)');
legend('dq_1/dt','dq_2/dt','dq_3/dt','dq_4/dt');
figure('Name','End-effector coordinates');
labels = {'x','y','z'};
for j = 1:3
    subplot(3,1,j);
    plot(t,xHist(j,:),'LineWidth',1.5); hold on;
    yline(x_des(j),'--'); grid on;
    ylabel([labels{j} ' (m)']); legend('Actual','Desired');
end
xlabel('Time (s)');
errorNorm = vecnorm(errHist,2,1);
figure('Name','Position error');
plot(t,errorNorm,'LineWidth',1.5); grid on;
xlabel('Time (s)'); ylabel('Position error norm (m)');
fprintf('Final position: [%.8f %.8f %.8f] m\n',xHist(:,end));
fprintf('Final position error: %.3e m\n',errorNorm(end));
save('task1_results.mat','t','qHist','qdotHist','xHist','errHist','x_des','Kp');

%% Automatically replay the realistic robot after generating the report plots.
view_robot_task1;

function [p,J] = robotModel(q,params)
    a0 = params.a0; d1 = params.d1; a1 = params.a1;
    d2 = params.d2; a2 = params.a2; le = params.ell_e;
    c1 = cos(q(1)); s1 = sin(q(1));
    c2 = cos(q(2)); s2 = sin(q(2));
    c23 = cos(q(2)+q(3)); s23 = sin(q(2)+q(3));
    c234 = cos(q(2)+q(3)+q(4));
    s234 = sin(q(2)+q(3)+q(4));

    r = a1*c2+d2*s2+a2*c23+le*c234;
    r2 = -a1*s2+d2*c2-a2*s23-le*s234;
    r3 = -a2*s23-le*s234;
    r4 = -le*s234;
    z2 = -a1*c2-d2*s2-a2*c23-le*c234;
    z3 = -a2*c23-le*c234;
    z4 = -le*c234;

    p = [a0+c1*r; s1*r; d1-a1*s2+d2*c2-a2*s23-le*s234];
    % Derivation by taking the time derivative of forward kinematics:
    % rdot = r2*qdot2 + r3*qdot3 + r4*qdot4.
    % xdot = -s1*r*qdot1 + c1*rdot; ydot = c1*r*qdot1 + s1*rdot.
    % zdot = z2*qdot2 + z3*qdot3 + z4*qdot4.
    % Collect coefficients of qdot to obtain J.
    J = [-s1*r, c1*r2, c1*r3, c1*r4;
          c1*r, s1*r2, s1*r3, s1*r4;
             0,    z2,    z3,    z4];
end
