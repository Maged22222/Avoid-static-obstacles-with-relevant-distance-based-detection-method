function [taskPos, taskVel, taskAcc, intersectwaypoints, intersectwaypointTimes, colseToCollision] = ...
    handleCollisionAvoidance(isCollision, hasNaN, tIdx, puma, jointConfigs, eeName, ...
                             colseToCollision, imagnaryobstacle, obstacle, config, ...
                             rowsToCheck, colsToCheck, endPoint, ...
                             taskPos, taskVel, taskAcc, intersectwaypoints, ...
                             intersectwaypointTimes, timeVector)
% HANDLECOLLISIONAVOIDANCE Detects collision proximity and adjusts trajectory
%
% Inputs:
%   isCollision            - Collision flags from checkCollision
%   hasNaN                 - Flag indicating NaN separation distance (contact/overlap)
%   tIdx                   - Current time step index
%   puma                   - RigidBodyTree robot model
%   jointConfigs           - History of joint configurations (N x numJoints)
%   eeName                 - End-effector body name
%   colseToCollision       - Flag tracking collision alert state (0 or 1)
%   imagnaryobstacle       - Expanded collision sphere for early warning
%   obstacle               - Actual collision obstacle

%   rowsToCheck            - Body indices to check in collision result
%   colsToCheck            - Obstacle indices to check in collision result
%   newWaypoint            - Safe recovery destination waypoint
%   taskPos                - Task-space position trajectory (3 x N)
%   taskVel                - Task-space velocity trajectory (3 x N)
%   taskAcc                - Task-space acceleration trajectory (3 x N)
%   intersectwaypoints     - Log of intersection waypoints
%   intersectwaypointTimes - Log of intersection waypoint times
%   timeVector             - Full simulation time vector
%
% Outputs:
%   taskPos                - Adjusted task-space positions
%   taskVel                - Adjusted task-space velocities
%   taskAcc                - Adjusted task-space accelerations
%   intersectwaypoints     - Updated log of intersection waypoints
%   intersectwaypointTimes - Updated log of intersection waypoint times
%   colseToCollision       - Updated collision state flag (set to 1 on collision)

    if any(isCollision) && hasNaN
        warning('Collision detected at time step %d. Adjusting trajectory...', tIdx);

        % Check for collisions
        if colseToCollision == 0
            [isCollision2, sepDist, witnessPts2] = checkCollision(puma, jointConfigs(tIdx-1, :), {imagnaryobstacle}, 'Exhaustive', 'on', 'SkippedSelfCollisions', 'adjacent');
        else
            [isCollision2, sepDist, witnessPts2] = checkCollision(puma, jointConfigs(tIdx-1, :), {obstacle}, 'Exhaustive', 'on', 'SkippedSelfCollisions', 'adjacent');
        end

        %tragetPosition = [-0.2, -0.55, 0.5];
        %tragetPosition = calculateDynamicTargetPosition(puma, config, witnessPts2, rowsToCheck, colsToCheck, obstacle.Pose, endPoint);
        tragetPosition = calculateDynamicTargetPosition2(puma, config, witnessPts2, rowsToCheck, colsToCheck, obstacle.Pose, endPoint);

        newLinkEndpoint = calculateNewLinkEndpoint(puma, config, witnessPts2, rowsToCheck, colsToCheck, tragetPosition, obstacle.Pose);
        % Update waypoints
        waypoints = [taskPos(:, tIdx), newLinkEndpoint', endPoint]; 

        plot3(waypoints(1), waypoints(2), waypoints(3), 'ro', 'MarkerSize', 10, 'LineWidth', 10);
        intersectwaypoints = [intersectwaypoints, waypoints(:, 1)];
        intersectwaypointTimes = [intersectwaypointTimes, timeVector(tIdx)];

        % Recompute trajectory
        [taskPos, taskVel, taskAcc] = recomputeTrajectory(taskPos, taskVel, taskAcc, waypoints, timeVector(tIdx:end), tIdx, timeVector);
        colseToCollision = 1;
    end
end
