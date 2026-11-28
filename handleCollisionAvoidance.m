function [taskPos, taskVel, taskAcc, intersectwaypoints, intersectwaypointTimes, colseToCollision] = ...
    handleCollisionAvoidance(isCollision, hasNaN, tIdx, puma, jointConfigs, eeName, ...
                             colseToCollision, imagnaryobstacle, obstacle, config, ...
                             rowsToCheck, colsToCheck, endPoint, ...
                             taskPos, taskVel, taskAcc, intersectwaypoints, ...
                             intersectwaypointTimes, timeVector,selectedType)


    if any(isCollision) && hasNaN
        warning('Collision detected at time step %d. Adjusting trajectory...', tIdx);

        % Check for collisions
        if colseToCollision == 0
            [isCollision2, sepDist, witnessPts2] = checkCollision(puma, jointConfigs(tIdx-1, :), {imagnaryobstacle}, 'Exhaustive', 'on', 'SkippedSelfCollisions', 'adjacent');
        else
            [isCollision2, sepDist, witnessPts2] = checkCollision(puma, jointConfigs(tIdx-1, :), {obstacle}, 'Exhaustive', 'on', 'SkippedSelfCollisions', 'adjacent');
        end

        tragetPosition = calculateDynamicTargetPosition(puma, config, witnessPts2, rowsToCheck, colsToCheck, obstacle.Pose, endPoint);

        %newLinkEndpoint = calculateNewLinkEndpoint(puma, config, witnessPts2, rowsToCheck, colsToCheck, tragetPosition, obstacle.Pose);
        
        % Update waypoints
        waypoints = [taskPos(:, tIdx), tragetPosition', endPoint]; 

        plot3(waypoints(1), waypoints(2), waypoints(3), 'ro', 'MarkerSize', 10, 'LineWidth', 10);
        intersectwaypoints = [intersectwaypoints, waypoints(:, 1)];
        intersectwaypointTimes = [intersectwaypointTimes, timeVector(tIdx)];

        % Recompute trajectory
        [taskPos, taskVel, taskAcc] = recomputeTrajectory(taskPos, taskVel, taskAcc, waypoints, timeVector(tIdx:end), tIdx, timeVector,selectedType);
        colseToCollision = 1;
    end
end
