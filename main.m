%% Setup
clc, close all

% Start timing
tic; 

% Load PUMA robot model
puma = loadrobot('puma560', 'DataFormat', 'row');
eeName = 'link7';
angleThreshold = 0.0001;

% Define IK
ik = inverseKinematics('RigidBodyTree', puma);
ikWeights = [0 0 0 1 1 1];
ikInitGuess = puma.homeConfiguration;
numJoints = numel(puma.homeConfiguration);

% Simulation parameters
dt = 0.01; 
desiredSpeed = 1; 
timeVector = 0:dt:desiredSpeed; 
obstacleCaught = false; 
% Trajectory type
trajectoryTypes = {'clamped', 'second', 'periodic', 'variational', 'not-a-knot'};
typeIdx = 2; 
selectedType = trajectoryTypes{typeIdx};

% Initial waypoints
startPoint = [0.6; -0.2; 0.6];
endPoint = [-0.5; -0.5; 0.65];
waypoints = [startPoint, endPoint];
intersectwaypoints = [];
intersectwaypointTimes = [];

% simulation detections parameters
detection_distance=0.3;
safeditance = 3 * obstacle.Radius;

% Define obstacle
obstacle.Radius=0.05;
obstacle = collisionSphere(obstacle.Radius); 
obstacle.Pose = trvec2tform([-0.1, -0.4, 0.6]); 
imagnaryobstacle = collisionSphere(detection_distance); 
imagnaryobstacle.Pose = trvec2tform([-0.1, -0.4, 0.6]); 
rowsToCheck = [2, 3]; 
colsToCheck = [7, 8]; 
colseToCollision = 0;
%% Generate a smooth trajectory between start and end points
[taskPos, taskVel, taskAcc] = quinticpolytraj([startPoint, endPoint], [0, desiredSpeed], timeVector);


%% Visualization setup

[config, info] = ik(eeName, trvec2tform(taskPos(:, 1)'), ikWeights, ikInitGuess);
ikInitGuess = config;

figure;
show(puma, puma.homeConfiguration, "Visuals", "on", "Collisions", "off", 'Frames', 'off', 'PreservePlot', false);
hold on;
show(obstacle);
plot3(taskPos(1, :), taskPos(2, :), taskPos(3, :), 'b-', 'LineWidth', 1.5);
xlim([-1 1]), ylim([-1 1]), zlim([0 1.2]);
title('PUMA Robot Dynamic Trajectory');
grid on;

% Initialize variables for joint configurations
jointConfigs = zeros(numel(timeVector), numJoints);
jointVelocities = zeros(numel(timeVector), numJoints);
jointAccelerations = zeros(numel(timeVector), numJoints);
jointJerks = zeros(numel(timeVector), numJoints);

%% Main Loop: Dynamic Trajectory Update
for tIdx = 1:numel(timeVector)
    tgtPose = trvec2tform(taskPos(:, tIdx)');
    [config, info] = ik(eeName, tgtPose, ikWeights, ikInitGuess);

    % Check for collisions
    if colseToCollision == 0
        [isCollision, sepDist, witnessPts] = checkCollision(puma, config, {imagnaryobstacle}, 'Exhaustive', 'on', 'SkippedSelfCollisions', 'adjacent');
    else
        [isCollision, sepDist, witnessPts] = checkCollision(puma, config, {obstacle}, 'Exhaustive', 'on', 'SkippedSelfCollisions', 'adjacent');
    end

    subMatrix = sepDist(rowsToCheck(:, 2), colsToCheck(:, 2));
    hasNaN = any(isnan(subMatrix), 'all');

    % Handle collision detection 
    [taskPos, taskVel, taskAcc, intersectwaypoints, intersectwaypointTimes, colseToCollision] = ...
        handleCollisionAvoidance(isCollision, hasNaN, tIdx, puma, jointConfigs, eeName, ...
                                 colseToCollision, imagnaryobstacle, obstacle, config, ...
                                 rowsToCheck, colsToCheck, endPoint, ...
                                 taskPos, taskVel, taskAcc, intersectwaypoints, ...
                                 intersectwaypointTimes, timeVector, selectedType, safeditance);

    % Update robot states and visualize
    [ikInitGuess, jointConfigs, jointVelocities, jointAccelerations, jointJerks] = ...
        updateRobotStateAndPlot(info, config, ikInitGuess, jointConfigs, ...
                                jointVelocities, jointAccelerations, jointJerks, ...
                                tIdx, dt, puma, obstacle, taskPos, timeVector);
end

%% Plot Results
elapsedTime = toc; 
disp(['Total Execution Time: ', num2str(elapsedTime), ' seconds']);

PlotDynamicTrajectoriesNumericalDifferentiation(puma, jointConfigs', timeVector, eeName, angleThreshold, intersectwaypoints, intersectwaypointTimes);




