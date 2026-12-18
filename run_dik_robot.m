function R = run_dik_robot(task, cfg)
% RUN_DIK_ROBOT  run the Phase 1 controllers on OpenManipulator-X
%
%   task = 1 : qdot = pinv(J) * Kp * (pd - p(q))                   (problem1_position_control.m)
%   task = 2 : qdot = J# * Kp * (pd - p(q)) + kw * (I - J# J) * grad(w)  (problem2_manipulability_control.m)
%

here = fileparts(mfilename('fullpath'));
addpath(here);
cfg.pd = cfg.pd(:);

% joint limits from open_manipulator_x.urdf
qLim   = [-pi pi; -1.5 1.5; -1.5 1.4; -1.7 1.97];
margin = 0.10;
qLo = qLim(:,1) + margin;
qHi = qLim(:,2) - margin;

%% 1) simulation with identical law, gains, dt and velocity limit
S = simulate(task, cfg);
if any(any(S.q < qLo | S.q > qHi))
    warning('The SIMULATION gets within %.2f rad of a joint limit with these gains.', margin);
end
fprintf('Simulation: final |e| = %.2e m, final m_t = %.4f m^3, peak |qdot| = %.2f rad/s\n', ...
    S.e_norm(end), S.mt(end), max(abs(S.qdot(:))));

%% 2) connect
if cfg.dryRun
    fprintf('\n*** DRY RUN: using FakeRobot (no hardware). Set cfg.dryRun = false at the robot. ***\n\n');
    robot = FakeRobot();
else
    root = here;
    while ~isfile(fullfile(root, 'init_libraries.m'))
        parent = fileparts(root);
        if strcmp(parent, root)
            error('init_libraries.m not found in %s or any parent folder. Put these files inside the repo.', here);
        end
        root = parent;
    end
    run(fullfile(root, 'init_libraries.m'));
    addpath(fullfile(root, 'Communication_Code'));
    robot = Robot();
end
cleanup = onCleanup(@() stopRobot(robot, cfg.dryRun)); %#ok<NASGU>
checkServoErrors(robot, cfg, 'before the run');

%% 3) home configuration q = 0 with position control
askHold(cfg, 'switch to POSITION mode and move to home (q = 0)');
robot.writeMode('p');
robot.writeTime(cfg.homeTime);
robot.writeMotorState(true);
robot.writeJoints([0 0 0 0]);
pause(cfg.homeTime + 0.5);
r = robot.getJointsReadings();
qHome = deg2rad(r(1,:)');
fprintf('Home reached, q = %s deg\n', mat2str(r(1,:), 3));
if any(abs(qHome) > deg2rad(5))
    error('Robot is not at home (some joint is more than 5 deg away). Aborting.');
end

%% 4) velocity mode
askHold(cfg, 'switch to VELOCITY mode');
robot.writeMode('v');
robot.writeVelocities([0 0 0 0]);
robot.writeTime(0, cfg.accTime);
fprintf('Velocity mode active. You can let go of the arm.\n');
if ~cfg.dryRun
    input('Check clearance around the robot, then press Enter to START the controller...', 's');
end

%% 5) control loop
N = round(cfg.T / cfg.dt);
L.t         = zeros(1, N);
L.dt_actual = zeros(1, N);
L.q_meas    = zeros(4, N);
L.qdot_meas = zeros(4, N);
L.qdot_cmd  = zeros(4, N);
L.qdot_raw  = zeros(4, N); 
L.p_meas    = zeros(3, N);
L.mt        = zeros(1, N);
stopReason  = 'completed';
kEnd        = N;

tStart = tic;
for k = 1:N
    tLoop  = tic;
    L.t(k) = toc(tStart);

    % measured state
    r   = robot.getJointsReadings();
    qk  = deg2rad(r(1,:)');
    dqk = deg2rad(r(2,:)');

    % phase 1 control law on the measured q
    [dqRaw, pk, wk] = controlLaw(task, qk, cfg);
    dqCmd = saturate(dqRaw, cfg.qdotMax);

    % stop if a joint is (or is about to be) near a limit
    qNext = qk + cfg.dt * dqCmd;
    if any(qk < qLo | qk > qHi | qNext < qLo | qNext > qHi)
        dqCmd = zeros(4,1);
        bad = find(qNext < qLo | qNext > qHi | qk < qLo | qk > qHi, 1);
        stopReason = sprintf('joint %d near its limit (q = %.2f rad)', bad, qk(bad));
    end

    robot.writeVelocities(rad2deg(dqCmd'));

    % log
    L.q_meas(:,k)    = qk;
    L.qdot_meas(:,k) = dqk;
    L.qdot_cmd(:,k)  = dqCmd;
    L.qdot_raw(:,k)  = dqRaw;
    L.p_meas(:,k)    = pk;
    L.mt(k)          = wk;

    if ~strcmp(stopReason, 'completed')
        kEnd = k;
        break;
    end

    % fixed sample time
    while toc(tLoop) < cfg.dt
    end
    L.dt_actual(k) = toc(tLoop);
end
robot.writeVelocities([0 0 0 0]);
try
    checkServoErrors(robot, cfg, 'during the run');
catch err
    stopReason = err.message;
    warning('%s', err.message);
end
if kEnd < N
    L.dt_actual(kEnd) = toc(tLoop);
end

%% 6) package, save
f = fieldnames(L);
for i = 1:numel(f)
    L.(f{i}) = L.(f{i})(:, 1:kEnd);
end
R = L;
R.e          = cfg.pd - R.p_meas;
R.e_norm     = vecnorm(R.e, 2, 1);
R.task       = task;
R.cfg        = cfg;
R.sim        = S;
R.stopReason = stopReason;
R.dryRun     = cfg.dryRun;

tag = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
if cfg.dryRun, tag = ['dryrun_' tag]; end
outDir = fullfile(here, sprintf('robot_output_task%d', task));
if ~isfolder(outDir), mkdir(outDir); end
matFile = fullfile(outDir, sprintf('task%d_robot_%s.mat', task, tag));
save(matFile, '-struct', 'R');

%% 7) summary + plots
fprintf('\n===== Task %d run: %s =====\n', task, stopReason);
fprintf('Sample time: nominal %.1f ms, achieved mean %.1f ms, max %.1f ms\n', ...
    1e3*cfg.dt, 1e3*mean(R.dt_actual), 1e3*max(R.dt_actual));
fprintf('Final |e|:  robot %.2e m   | sim %.2e m\n', R.e_norm(end), S.e_norm(end));
fprintf('Final m_t:  robot %.4f m^3 | sim %.4f m^3\n', R.mt(end), S.mt(end));
fprintf('Final q (rad): robot %s\n               sim   %s\n', ...
    mat2str(R.q_meas(:,end)', 4), mat2str(S.q(:,end)', 4));
fprintf('Data saved: %s\n', matFile);

plot_robot_run(matFile);
end


%% ---------------------------------------------------------------------
function [dq, p, w] = controlLaw(task, q, cfg)
if task == 1
    [p, J, w] = openmanipulator_task2_model(q);
    dq = pinv(J) * (cfg.Kp * (cfg.pd - p));
else
    [p, J, w, g] = openmanipulator_task2_model(q);
    Jplus = J' / (J*J');
    P = eye(4) - Jplus*J;
    dq = Jplus * (cfg.Kp * (cfg.pd - p)) + cfg.kw * P * g;
end
end

function dq = saturate(dq, qdMax)
% scale the whole vector (keeps the direction of motion) so max|qdot_i| <= qdMax
s = max(abs(dq));
if s > qdMax
    dq = dq * (qdMax / s);
end
end

function S = simulate(task, cfg)
N = round(cfg.T / cfg.dt);
S.t = (0:N-1) * cfg.dt;
S.q = zeros(4, N); S.qdot = zeros(4, N); S.p = zeros(3, N); S.mt = zeros(1, N);
q = zeros(4, 1);
for k = 1:N
    [dq, p, w] = controlLaw(task, q, cfg);
    dq = saturate(dq, cfg.qdotMax);
    S.q(:,k) = q; S.qdot(:,k) = dq; S.p(:,k) = p; S.mt(k) = w;
    q = q + cfg.dt * dq;
end
S.e = cfg.pd - S.p;
S.e_norm = vecnorm(S.e, 2, 1);
end

function checkServoErrors(robot, cfg, when)
if cfg.dryRun, return; end
hw = robot.bulkReadWrite(1, 70);
if any(hw ~= 0)
    error('Servo hardware error %s: joints [1 2 3 4] report %s (32 = overload). Power the robot off for 5 s, check that the joint moves freely, power on and retry.', ...
        when, mat2str(hw));
end
end

function askHold(cfg, what)
if cfg.dryRun, return; end
input(sprintf('\n>> SUPPORT THE ARM: about to %s (torque turns off briefly). Press Enter...', what), 's');
end

function stopRobot(robot, ~)
try
    robot.writeVelocities([0 0 0 0]);
catch
end
fprintf('Robot stopped (zero joint velocities sent).\n');
end
