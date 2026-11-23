function [taskPos, taskVel, taskAcc, intersectwaypoints, intersectwaypointTimes, obstacleCaught] = ...
    updateDynamicWaypoints(tIdx, imagnaryobstacle, obstacleCaught, taskPos, taskVel, taskAcc, ...
                           newwaypoints, endPoint, intersectwaypoints, intersectwaypointTimes, timeVector, eeName)
% UPDATEDYNAMICWAYPOINTS Dynamically catches obstacles for eeName ('link7') and recomputes trajectory

    if nargin < 12 || isempty(eeName)
        eeName = 'link7';
    end

    % Extract obstacle center and radius
    obsCenter = imagnaryobstacle.Pose(1:3, 4);
    obsRadius = imagnaryobstacle.Radius;

    % Compute distance from current end-effector position (eeName) to obstacle center
    currentEEPos = taskPos(:, tIdx);
    distToObstacle = norm(currentEEPos - obsCenter);

    % Catch obstacle if end-effector (eeName) intersects imaginary obstacle sphere
    if ~obstacleCaught && (distToObstacle <= obsRadius)
        disp(['Obstacle dynamically caught for end-effector (', eeName, ') at t = ', ...
              num2str(timeVector(tIdx)), ' s (dist = ', num2str(distToObstacle, '%.3f'), ...
              ' m <= radius = ', num2str(obsRadius, '%.3f'), ' m)! Waypoints updated.']);

        obstacleCaught = true;
        waypoints = [taskPos(:, tIdx), newwaypoints(:, 2), endPoint]; % Update waypoints

        % Update intersect waypoints
        intersectwaypoints = [intersectwaypoints, waypoints(:, 1)];
        intersectwaypointTimes = [intersectwaypointTimes, timeVector(tIdx)];

        % Recompute trajectory
        [taskPos, taskVel, taskAcc] = recomputeTrajectory(taskPos, taskVel, taskAcc, ...
            waypoints, timeVector(tIdx:end), tIdx, timeVector);

    elseif tIdx == 1 || tIdx == numel(timeVector)
        % Update intersect waypoints at start and final steps
        intersectwaypoints = [intersectwaypoints, taskPos(:, tIdx)];
        intersectwaypointTimes = [intersectwaypointTimes, timeVector(tIdx)];
    end
end
