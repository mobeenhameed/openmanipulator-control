function verify_task2
% Independent derivative checks only: finite differences are never used
% in the controller. Also verify convergence and null-space decoupling.
samples=[zeros(4,1),[0.4;-0.3;0.6;-0.2],[0.8;0.2;-0.4;0.5]];
step=1e-6;
for k=1:size(samples,2)
    q=samples(:,k);
    [~,J,~,g,dJ]=openmanipulator_task2_model(q);
    for i=1:4
        delta=zeros(4,1); delta(i)=step;
        [pp,Jp,wp]=openmanipulator_task2_model(q+delta);
        [pm,Jm,wm]=openmanipulator_task2_model(q-delta);
        assert(norm((pp-pm)/(2*step)-J(:,i))<1e-8);
        assert(norm((Jp-Jm)/(2*step)-dJ(:,:,i),'fro')<1e-8);
        assert(abs((wp-wm)/(2*step)-g(i))<1e-9);
    end
    P=eye(4)-(J'/(J*J'))*J;
    assert(norm(J*P,'fro')<1e-12);
    assert(norm(P-P','fro')<1e-12);
end
folder=fileparts(mfilename('fullpath'));
R=load(fullfile(folder,'task2_results.mat'));
assert(R.task2.errorNorm(end)<1e-6,'Task 2 did not reach target.');
assert(max(R.task2.projectionResidual)<1e-10);
assert(R.task2.wHist(end)>R.baseline.wHist(end));
expected=R.task2.errHist(:,1)*exp(-R.Kp*R.t');
assert(max(abs(R.task2.errHist-expected),[],'all')<1e-6);
fprintf('PASS: analytical derivatives, null-space projection, error dynamics, convergence and improved final manipulability.\n');
end
