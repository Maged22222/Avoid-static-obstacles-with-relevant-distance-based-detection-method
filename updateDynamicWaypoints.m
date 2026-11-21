function [taskPos, taskVel, taskAcc, intersectwaypoints, intersectwaypointTimes, obstacleCaught] = ...
    updateDynamicWaypoints(tIdx, obstacleOrChang, varargin)
% UPDATEDYNAMICWAYPOINTS Dynamically catches obstacles and recomputes trajectory
%
% Dynamically checks if the end-effector position intersects with the imaginary
% obstacle sphere (distance <= imagnaryobstacle.Radius). When intersection occurs,
% waypoints are updated dynamically and trajectory replanning is triggered.
%
% Call signatures:
%   [taskPos, taskVel, taskAcc, intersectwaypoints, intersectwaypointTimes, obstacleCaught] = ...
%       updateDynamicWaypoints(tIdx, imagnaryobstacle, obstacleCaught, taskPos, taskVel, taskAcc, ...
%                              newwaypoints, endPoint, intersectwaypoints, intersectwaypointTimes, timeVector)
%
%   Legacy / Manual signature:
%   [taskPos, taskVel, taskAcc, intersectwaypoints, intersectwaypointTimes] = ...
%       updateDynamicWaypoints(tIdx, changValues, taskPos, taskVel, taskAcc, ...
%                              newwaypoints, endPoint, intersectwaypoints, intersectwaypointTimes, timeVector)

    % Parse inputs depending on call signature
    if nargin >= 11
        imagnaryobstacle       = obstacleOrChang;
        obstacleCaught         = varargin{1};
        taskPos                = varargin{2};
        taskVel                = varargin{3};
        taskAcc                = varargin{4};
        newwaypoints           = varargin{5};
        endPoint               = varargin{6};
        intersectwaypoints     = varargin{7};
        intersectwaypointTimes = varargin{8};
        timeVector             = varargin{9};
    elseif nargin == 10
        if isnumeric(obstacleOrChang) && isscalar(obstacleOrChang)
            % Manual step threshold fallback
            changValues            = obstacleOrChang;
            imagnaryobstacle       = [];
            obstacleCaught         = false;
        else
            imagnaryobstacle       = obstacleOrChang;
            persistent pObstacleCaught;
            if tIdx == 1 || isempty(pObstacleCaught)
                pObstacleCaught = false;
            end
            obstacleCaught = pObstacleCaught;
        end
        taskPos                = varargin{1};
        taskVel                = varargin{2};
        taskAcc                = varargin{3};
        newwaypoints           = varargin{4};
        endPoint               = varargin{5};
        intersectwaypoints     = varargin{6};
        intersectwaypointTimes = varargin{7};
        timeVector             = varargin{8};
    else
        error('Invalid number of input arguments to updateDynamicWaypoints.');
    end

    triggerUpdate = false;

    % Dynamic obstacle catching via imaginary obstacle radius
    if ~isempty(imagnaryobstacle)
        % Extract obstacle center
        if isprop(imagnaryobstacle, 'Pose') || isfield(imagnaryobstacle, 'Pose')
            obsCenter = imagnaryobstacle.Pose(1:3, 4);
        elseif isprop(imagnaryobstacle, 'Position') || isfield(imagnaryobstacle, 'Position')
            obsCenter = imagnaryobstacle.Position(:);
        else
            obsCenter = [0; 0; 0];
        end

        % Extract obstacle radius
        if isprop(imagnaryobstacle, 'Radius') || isfield(imagnaryobstacle, 'Radius')
            obsRadius = imagnaryobstacle.Radius;
        elseif isprop(imagnaryobstacle, 'radius') || isfield(imagnaryobstacle, 'radius')
            obsRadius = imagnaryobstacle.radius;
        else
            obsRadius = 0;
        end

        % Compute distance from current end-effector position to obstacle center
        currentEEPos = taskPos(:, tIdx);
        distToObstacle = norm(currentEEPos - obsCenter);

        % Catch obstacle if end-effector intersects the imaginary obstacle sphere
        if ~obstacleCaught && (distToObstacle <= obsRadius)
            triggerUpdate = true;
            obstacleCaught = true;
            if exist('pObstacleCaught', 'var')
                pObstacleCaught = true;
            end
            disp(['Obstacle dynamically caught at t = ', num2str(timeVector(tIdx)), ...
                  ' s (dist = ', num2str(distToObstacle, '%.3f'), ...
                  ' m <= radius = ', num2str(obsRadius, '%.3f'), ' m)! Waypoints updated.']);
        end
    else
        % Fallback manual step check
        if tIdx == changValues
            triggerUpdate = true;
            disp('Waypoints updated manually!');
        end
    end

    % Trajectory replanning upon trigger
    if triggerUpdate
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
