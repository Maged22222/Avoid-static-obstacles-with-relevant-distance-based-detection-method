%% Setup
clear, clc, close all

% Start timing
tic; % Start the timer

% Load PUMA robot model
puma = loadrobot('puma560', 'DataFormat', 'row');

% Define end effector name
eeName = 'link7';

% Define threshold for small angles
angleThreshold = 0.000001;

% Define IK
ik = inverseKinematics('RigidBodyTree', puma);
ikWeights = [0 0 0 1 1 1];
ikInitGuess = puma.homeConfiguration;
numJoints = numel(puma.homeConfiguration);

% Simulation parameters
dt = 0.01; % Time step
desiredSpeed = 1; % Desired speed (m/s)
timeVector = 0:dt:desiredSpeed; % Initial time vector
changValues = 30;

% Initial waypoints
startPoint = [0.6; -0.2; 0.6];
endPoint = [-0.5; -0.5; 0.65];
waypoints = [startPoint, endPoint];
intersectwaypoints = [];
intersectwaypointTimes = [];

newwaypoints(:, 1) = [0.307808752400732; -0.279688522072528; 0.633524559646064];
newwaypoints(:, 2) = [0.111111111111111; -0.333333333333333; 0.708824762600666];
newWaypoint = [-0.5; -0.3; 0.65];

% Define obstacle
obstacle = collisionSphere(0.05); % Example: a sphere with radius 0.05
obstacle.Pose = trvec2tform([-0.1, -0.4, 0.6]); % Set obstacle position

imagnaryobstacle = collisionSphere(0.3); % Example: a sphere with radius 0.05
imagnaryobstacle.Pose = trvec2tform([-0.1, -0.4, 0.6]); % Set obstacle position

 rowsToCheck = [2, 3]; % Rows to check
  colsToCheck = [7, 8]; % Columns to check

% Add collision objects to the robot links
boxDimensions = [0.3, 0.1, 0.2]; % Length, width, height of the box
boxTransform = trvec2tform([0.25, 0, -0.05]); % Position of the box in the local frame
%addCollision(puma.Bodies{3}, 'box', boxDimensions, boxTransform);
colseToCollision=0;
% Initialize trajectory
%% Generate a smooth trajectory between start and end points
[taskPos, taskVel, taskAcc] = quinticpolytraj([startPoint, endPoint], [0, desiredSpeed], timeVector);

%% Visualization setup

[config, info] = ik(eeName, trvec2tform(taskPos(:, 1)'), ikWeights, ikInitGuess);
ikInitGuess = config;

figure;
show(puma, puma.homeConfiguration, "Visuals", "on", "Collisions", "on", 'Frames', 'off', 'PreservePlot', false);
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
    % Simulate waypoint change (for demonstration purposes)
    if tIdx == changValues
        % Change waypoints dynamically
        disp('Waypoints updated!');
        waypoints = [taskPos(:, tIdx), newwaypoints(:,2),endPoint]; % Update waypoints

        %updateintersectwaypoints
           intersectwaypoints=[intersectwaypoints, waypoints(:,1)];
           intersectwaypointTimes=[ intersectwaypointTimes,timeVector(tIdx)];
        
        % Recompute trajectory
        [ taskPos,taskVel,taskAcc] = recomputeTrajectory13(taskPos, taskVel, taskAcc, waypoints,  timeVector(tIdx:end),tIdx,timeVector);
         
        

    elseif tIdx == 1 || tIdx == numel(timeVector)
        % Update intersect waypoints
        intersectwaypoints = [intersectwaypoints, taskPos(:, tIdx)];
        intersectwaypointTimes = [intersectwaypointTimes, timeVector(tIdx)];
    end


    % Compute target pose
    tgtPose = trvec2tform(taskPos(:, tIdx)');

    % Solve IK
    [config, info] = ik(eeName, tgtPose, ikWeights, ikInitGuess);

   % Check for collisions
   if colseToCollision==0
         [isCollision, sepDist, witnessPts] = checkCollision(puma, config, {imagnaryobstacle}, 'Exhaustive', 'on','SkippedSelfCollisions', 'adjacent');
   else
         [isCollision, sepDist, witnessPts] = checkCollision(puma, config, {obstacle}, 'Exhaustive', 'on','SkippedSelfCollisions', 'adjacent');
   end
     % Extract the submatrix for the specified rows and columns
     subMatrix = sepDist(rowsToCheck(:,2), colsToCheck(:,2));

    % Check if there are any NaN values in the submatrix
    hasNaN = any(isnan(subMatrix), 'all');
     if any(isCollision) &&  hasNaN
           warning('Collision detected at time step %d. Adjusting trajectory...', tIdx);
         
           tragetPosition=[-0.2, -0.55, 0.5];
          tformcollision = getTransform(puma,jointConfigs(tIdx-1, :), eeName);
          % Check for collisions
           if colseToCollision==0
                 [isCollision2, sepDist, witnessPts2] = checkCollision(puma, jointConfigs(tIdx-1, :), {imagnaryobstacle}, 'Exhaustive', 'on','SkippedSelfCollisions', 'adjacent');
           else
                  [isCollision2, sepDist, witnessPts2] = checkCollision(puma, jointConfigs(tIdx-1, :), {obstacle}, 'Exhaustive', 'on','SkippedSelfCollisions', 'adjacent');

           end 

          newLinkEndpoint = calculateNewLinkEndpoint(puma, config, witnessPts2, rowsToCheck, colsToCheck, tragetPosition,obstacle.Pose);
            waypoints = [taskPos(:, tIdx), newLinkEndpoint',newWaypoint]; % Update waypoints
            
             plot3(  waypoints(1),   waypoints(2),   waypoints(3), 'ro', 'MarkerSize', 10, 'LineWidth', 10);

        %updateintersectwaypoints
           intersectwaypoints=[intersectwaypoints, waypoints(:,1)];
           intersectwaypointTimes=[ intersectwaypointTimes,timeVector(tIdx)];
        
         % Recompute trajectory
        [ taskPos,taskVel,taskAcc] = recomputeTrajectory13(taskPos, taskVel, taskAcc, waypoints,  timeVector(tIdx:end),tIdx,timeVector);
          colseToCollision=1;
      end


if strcmp(info.Status, 'success')
        ikInitGuess = config; % Update initial guess for next step
        jointConfigs(tIdx, :) = config;
        if tIdx > 1
            jointVelocities(tIdx, :) = (jointConfigs(tIdx, :) - jointConfigs(tIdx - 1, :)) / dt;
            jointAccelerations(tIdx, :) = (jointVelocities(tIdx, :) - jointVelocities(tIdx - 1, :)) / dt;
            % Compute joint jerks
            jointJerks(tIdx, :) = (jointAccelerations(tIdx, :) - jointAccelerations(tIdx - 1, :)) / dt;
        end

        % Visualize robot
        show(puma, config, "Visuals", "off", "Collisions", "on", 'Frames', 'off', 'PreservePlot', false);
        hold on;
        show(obstacle);

        plot3(taskPos(1, 1:tIdx), taskPos(2, 1:tIdx), taskPos(3, 1:tIdx), '-', 'LineWidth', 1.5);
        grid on;
        title(['Time: ', num2str(timeVector(tIdx)), ' s']);
        drawnow;
    else
        warning('IK solver failed at time step %d', tIdx);
        jointConfigs(tIdx, :) = ikInitGuess; % Use last valid config
 end
end

%% Plot Results




% Stop timing
elapsedTime = toc; % Stop the timer and get the elapsed time
disp(['Total Execution Time: ', num2str(elapsedTime), ' seconds']);



PlotDynamicTrajectoriesNumericalDifferentiation(puma, jointConfigs', timeVector, eeName, angleThreshold, intersectwaypoints, intersectwaypointTimes)
