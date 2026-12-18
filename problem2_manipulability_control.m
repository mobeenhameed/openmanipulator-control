% Task 2: pseudoinverse + null-space gradient-ascent controller.
% Simulation. 
clear; clc;
folder=fileparts(mfilename('fullpath'));
addpath(folder);

out=fullfile(folder,'task2_output');
if ~isfolder(out), mkdir(out); end

x_des=[0.2;0.2;0.15];
Kp=5;
kw=1000;

% w has units m^3, so its gradient is small; kw sets secondary speed.
t=(0:0.02:10)';
q0=zeros(4,1);
opts=odeset('RelTol',1e-8,'AbsTol',1e-10,'MaxStep',0.02);

% Recompute Task 1 with identical integration, gains and initial condition
[~,Q]=ode45(@(t,q) control(q,x_des,Kp,kw),t,q0,opts);
[~,Qbase]=ode45(@(t,q) control(q,x_des,Kp,0),t,q0,opts);

task2=record(t,Q,x_des,Kp,kw);
baseline=record(t,Qbase,x_des,Kp,0);

qHist=task2.qHist;
qdotHist=task2.qdotHist;
xHist=task2.xHist;
errHist=task2.errHist;
wHist=task2.wHist;
errorNorm=task2.errorNorm;

save(fullfile(folder,'task2_results.mat'), ...
    't','qHist','qdotHist','xHist','errHist', ...
    'wHist','errorNorm','x_des','Kp','kw','task2','baseline');

%% Joint angles
f=figure('Name','Task 2: joint angles','Color','w');
plot(t,qHist','LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Joint angle (rad)');
legend('q_1','q_2','q_3','q_4');
exportplot(f,out,'01_joint_angles');

%% Joint velocities
f=figure('Name','Task 2: joint velocities','Color','w');
plot(t,qdotHist','LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Joint velocity (rad/s)');
legend('dq_1/dt','dq_2/dt','dq_3/dt','dq_4/dt');
exportplot(f,out,'02_joint_velocities');

%% Cartesian position
f=figure('Name','Task 2: Cartesian position','Color','w');
labels={'x','y','z'};

for i=1:3
    subplot(3,1,i);
    plot(t,xHist(i,:),'LineWidth',1.5);
    hold on;
    yline(x_des(i),'--');
    grid on;
    ylabel([labels{i},' (m)']);
    legend('Actual','Desired');
end

xlabel('Time (s)');
exportplot(f,out,'03_cartesian_position');

%% Position error
f=figure('Name','Task 2: position error','Color','w');
semilogy(t,max(errorNorm,eps),'LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Position error norm (m)');
exportplot(f,out,'04_position_error');

%% Manipulability
f=figure('Name','Task 2: manipulability','Color','w');
plot(t,wHist,'LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Translational manipulability (m^3)');
exportplot(f,out,'05_manipulability');

%% Task 1 vs Task 2
f=figure('Name','Task 1 and Task 2 comparison','Color','w');

subplot(3,1,1);
semilogy(t,max(baseline.errorNorm,eps), ...
         t,max(task2.errorNorm,eps),'LineWidth',1.5);
ylabel('Error (m)');
grid on;
legend('Task 1','Task 2');

subplot(3,1,2);
plot(t,baseline.wHist,t,task2.wHist,'LineWidth',1.5);
ylabel('w (m^3)');
grid on;

subplot(3,1,3);
plot(t,baseline.sigmaMin,t,task2.sigmaMin,'LineWidth',1.5);
ylabel('Minimum singular value');
xlabel('Time (s)');
grid on;

exportplot(f,out,'06_comparison');

%% Summary
summary=table( ...
    [baseline.errorNorm(end);task2.errorNorm(end)], ...
    [baseline.wHist(end);task2.wHist(end)], ...
    [baseline.sigmaMin(end);task2.sigmaMin(end)], ...
    'VariableNames', ...
    {'FinalError_m','FinalManipulability_m3','FinalSigmaMin'}, ...
    'RowNames',{'Task1','Task2'});

disp(summary);

writetable(summary,fullfile(out,'comparison_summary.csv'), ...
    'WriteRowNames',true);

fprintf('Task 1 final joints (rad): %s\n', ...
    mat2str(baseline.qHist(:,end)',6));

fprintf('Task 2 final joints (rad): %s\n', ...
    mat2str(task2.qHist(:,end)',6));

fprintf('Plots saved in %s\n',out);

% Replay the simulated arm with the same meshes from Task 1.
if ~isempty(which('importrobot'))
    view_robot_task2;
else
    fprintf('Arm replay requires Robotics System Toolbox.\n');
end


%% Controller
function dq=control(q,pd,Kp,kw)

    [p,J,~,g]=openmanipulator_task2_model(q);

    Jplus=J'/(J*J');
    P=eye(4)-Jplus*J;

    dq=Jplus*(Kp*(pd-p))+kw*P*g;

end


%% Record simulation results
function R=record(t,Q,pd,Kp,kw)

    R.t=t;
    R.qHist=Q';
    n=length(t);

    R.qdotHist=zeros(4,n);
    R.xHist=zeros(3,n);
    R.wHist=zeros(1,n);
    R.sigmaMin=zeros(1,n);
    R.projectionResidual=zeros(1,n);

    for k=1:n

        q=Q(k,:)';

        [p,J,w,g]=openmanipulator_task2_model(q);

        Jplus=J'/(J*J');
        P=eye(4)-Jplus*J;

        R.xHist(:,k)=p;
        R.wHist(k)=w;

        R.qdotHist(:,k)=Jplus*(Kp*(pd-p))+kw*P*g;

        R.sigmaMin(k)=min(svd(J));

        R.projectionResidual(k)=norm(J*(kw*P*g));

    end

    R.errHist=pd-R.xHist;
    R.errorNorm=vecnorm(R.errHist,2,1);

end


%% Export figures
function exportplot(f,out,name)

    exportgraphics(f,fullfile(out,[name,'.png']), ...
        'Resolution',200);

    exportgraphics(f,fullfile(out,[name,'.pdf']), ...
        'ContentType','vector');

end
