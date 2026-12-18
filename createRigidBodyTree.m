function [robot,homeConfig] = createRigidBodyTree
% Creates a robotics.RigidBodyTree object to be used by the
% forward and inverse kinematics blocks.

% Copyright 2017-2018 The MathWorks, Inc.

% Import the robot description from the URDF file
try
    modelFolder = fileparts(mfilename('fullpath'));
    meshFolder = fullfile(modelFolder,'robotis_models', ...
        'open_manipulator_description','meshes','open_manipulator_x');
    robot = importrobot(fullfile(modelFolder,'open_manipulator_x.urdf'), ...
        'MeshPath',meshFolder);

    % Add gravity
    gravityVec = [0 0 -9.80665];
    robot.Gravity = gravityVec;

    % Add another massless coordinate frame for the end effector
    eeOffset = 0.12;
    eeBody = rigidBody('end_effector');
    eeBody.Mass = 0;
    eeBody.Inertia = [0 0 0 0 0 0];
    setFixedTransform(eeBody.Joint,trvec2tform([eeOffset 0 0]));
    addBody(robot,eeBody,'link5');

% The repository does not ship the STL meshes or the old MAT-file backup.
% Build the same position kinematics with simple visuals if import fails.
catch importError
    warning('OpenManipulator:URDFFallback', ...
        'URDF import failed: %s\nUsing a simplified robot model instead.', ...
        importError.message);
    robot = simplifiedRobot();
end

% Return its home configuration
homeConfig = homeConfiguration(robot);
end

function robot = simplifiedRobot()
% Joint axes and offsets match the assignment and the repository URDF.
robot = rigidBodyTree('DataFormat','column');
robot.Gravity = [0 0 -9.80665];
offsets = [0.012 0 0; 0 0 0.0595; 0.024 0 0.128; 0.124 0 0];
axes = [0 0 1; 0 1 0; 0 1 0; 0 1 0];
parent = robot.BaseName;
for k = 1:4
    body = rigidBody(sprintf('arm_link_%d',k));
    joint = rigidBodyJoint(sprintf('joint%d',k),'revolute');
    joint.JointAxis = axes(k,:);
    setFixedTransform(joint,trvec2tform(offsets(k,:)));
    body.Joint = joint;
    addVisual(body,'Sphere',0.012);
    % Draw the fixed offset leading to the next joint (or the tool).
    if k < 4
        displacement = offsets(k+1,:);
    else
        displacement = [0.12 0 0];
    end
    if displacement(1) > 0
        addVisual(body,'Box',[displacement(1) 0.012 0.012], ...
            trvec2tform([displacement(1)/2 0 displacement(3)]));
    end
    if displacement(3) > 0
        addVisual(body,'Box',[0.012 0.012 displacement(3)], ...
            trvec2tform([0 0 displacement(3)/2]));
    end
    addBody(robot,body,parent);
    parent = body.Name;
end
tool = rigidBody('end_effector');
setFixedTransform(tool.Joint,trvec2tform([0.12 0 0]));
addVisual(tool,'Sphere',0.008);
addBody(robot,tool,parent);
end
