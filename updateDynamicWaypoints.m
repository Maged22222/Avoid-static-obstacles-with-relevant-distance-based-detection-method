function [taskPos, taskVel, taskAcc, intersectwaypoints, intersectwaypointTimes] = ...
    updateDynamicWaypoints(tIdx, changValues, taskPos, taskVel, taskAcc, ...
                           newwaypoints, endPoint, intersectwaypoints, ...
                           intersectwaypointTimes, timeVector)
% UPDATEDYNAMICWAYPOINTS Updates waypoints dynamically and recomputes trajectory
%
% Inputs:
%   tIdx                   - Current time step index
%   changValues            - Time step at which to trigger dynamic waypoint change
%   taskPos                - Task-space position trajectory (3 x N)
%   taskVel                - Task-space velocity trajectory (3 x N)
%   taskAcc                - Task-space acceleration trajectory (3 x N)
%   newwaypoints           - Matrix of predefined candidate new waypoints
%   endPoint               - Target end position (3 x 1)
%   intersectwaypoints     - Log of intersection waypoints
%   intersectwaypointTimes - Log of intersection waypoint times
%   timeVector             - Full simulation time vector
%
% Outputs:
%   taskPos                - Updated task-space positions
%   taskVel                - Updated task-space velocities
%   taskAcc                - Updated task-space accelerations
%   intersectwaypoints     - Updated log of intersection waypoints
%   intersectwaypointTimes - Updated log of intersection waypoint times

    % Simulate waypoint change (for demonstration purposes)
    if tIdx == changValues
        % Change waypoints dynamically
        disp('Waypoints updated!');
        waypoints = [taskPos(:, tIdx), newwaypoints(:, 2), endPoint]; % Update waypoints

        % Update intersect waypoints
        intersectwaypoints = [intersectwaypoints, waypoints(:, 1)];
        intersectwaypointTimes = [intersectwaypointTimes, timeVector(tIdx)];
        
        % Recompute trajectory
        [taskPos, taskVel, taskAcc] = recomputeTrajectory13(taskPos, taskVel, taskAcc, waypoints, timeVector(tIdx:end), tIdx, timeVector);

    elseif tIdx == 1 || tIdx == numel(timeVector)
        % Update intersect waypoints
        intersectwaypoints = [intersectwaypoints, taskPos(:, tIdx)];
        intersectwaypointTimes = [intersectwaypointTimes, timeVector(tIdx)];
    end
end
