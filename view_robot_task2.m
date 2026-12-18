function view_robot_task2
% Replay Task 2 using the official robot meshes.
% Requires MathWorks Robotics System Toolbox and task2_results.mat.
folder = fileparts(mfilename('fullpath'));
addpath(folder);
if isempty(which('importrobot'))
    error('Install Robotics System Toolbox in MATLAB Add-Ons, then restart MATLAB.');
end
resultFile = fullfile(folder,'task2_results.mat');
if ~isfile(resultFile)
    error('Run problem2_manipulability_control first to create task2_results.mat.');
end
R = load(resultFile);
robot = createRigidBodyTree;
robot.DataFormat = 'column';
qFull = homeConfiguration(robot);
qFull(:) = 0;
fig = figure('Name','OpenManipulator-X: Task 2 replay','Color','w');
ax = axes('Parent',fig);
for k = 1:numel(R.t)
    if ~isgraphics(fig), break; end
    qFull(1:4) = R.qHist(:,k);
    cla(ax);
    show(robot,qFull,'Parent',ax,'PreservePlot',false,'Frames','off', ...
        'Visuals','on','Collisions','off');
    hold(ax,'on');
    plot3(ax,R.xHist(1,1:k),R.xHist(2,1:k),R.xHist(3,1:k), ...
        'Color',[0 0.6 0.4],'LineWidth',2);
    plot3(ax,R.x_des(1),R.x_des(2),R.x_des(3),'rp', ...
        'MarkerSize',16,'MarkerFaceColor','r');
    hold(ax,'off');
    axis(ax,'equal'); axis(ax,[-0.08 0.38 -0.08 0.32 -0.02 0.35]);
    view(ax,45,25); grid(ax,'on');
    xlabel(ax,'x (m)'); ylabel(ax,'y (m)'); zlabel(ax,'z (m)');
    title(ax,sprintf('OpenManipulator-X | t = %.2f s',R.t(k)));
    drawnow;
    if k < numel(R.t), pause(R.t(k+1)-R.t(k)); end
end
if isgraphics(fig), rotate3d(fig,'on'); end

end
