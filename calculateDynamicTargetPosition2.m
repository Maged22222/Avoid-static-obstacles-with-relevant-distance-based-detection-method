function tragetPosition = calculateDynamicTargetPosition2(puma, config, witnessPts2, rowsToCheck, colsToCheck, obstaclePose, endPoint)
% CALCULATEDYNAMICTARGETPOSITION2 Generates a dynamic target position using distanceObstacle
%
% Computes:
%   1) distanceObstacle = norm(joint7Position - obsCenter)
%   2) A perpendicular line starting from obstacle center with length equal to distanceObstacle
%   3) tragetPosition as the end of this perpendicular line

    % Extract robot contact point from witness points
    robotContactPoint = zeros(1, 3);
    for i = 1:3
        robotContactPoint(:, i) = witnessPts2((3 * rowsToCheck(:, 2) - 2) + (i - 1), (2 * colsToCheck(:, 2) - 1));
    end

    % Get joint 7 (link7) position in the world frame
    joint7Transform = getTransform(puma, config, 'link7');
    joint7Position = tform2trvec(joint7Transform);

    % Center of the obstacle
    obsCenter = obstaclePose(1:3, 4)';

    % Fallback if witness points contain NaN (penetration condition)
    if any(isnan(robotContactPoint))
        robotContactPoint = obsCenter;
    end

    % Step 1: Calculate distanceObstacle (distance from joint 7 to obstacle center)
    distanceObstacle = norm(joint7Position - obsCenter);
    if distanceObstacle == 0 || isnan(distanceObstacle)
        distanceObstacle = 0.3; % Safe default offset if at obstacle center
    end

    % Step 2: Vector representing the reference direction
    v = joint7Position - robotContactPoint;
    if norm(v) == 0 || any(isnan(v))
        v = joint7Position - obsCenter;
        if norm(v) == 0 || any(isnan(v))
            v = [1, 0, 0];
        end
    end

    % Compute perpendicular direction
    u_perp = cross(v, [0, 0, 1]);
    if norm(u_perp) < 1e-6
        u_perp = cross(v, [0, 1, 0]);
    end
    u_perp = u_perp / norm(u_perp);

    % Step 3: Line from the center of obstacle with total length equal to distanceObstacle
    cand1 = obsCenter + distanceObstacle * u_perp;
    cand2 = obsCenter - distanceObstacle * u_perp;

    % Select the candidate direction that advances towards endPoint
    if norm(cand1 - endPoint(:)') <= norm(cand2 - endPoint(:)')
        tragetPosition = cand1;
    else
        tragetPosition = cand2;
    end

    % Visualize the perpendicular line from obstacle center to target position
    plot3([obsCenter(1), tragetPosition(1)], ...
          [obsCenter(2), tragetPosition(2)], ...
          [obsCenter(3), tragetPosition(3)], 'm--', 'LineWidth', 2);
    plot3(tragetPosition(1), tragetPosition(2), tragetPosition(3), 'mp', ...
          'MarkerSize', 14, 'MarkerFaceColor', 'y', 'LineWidth', 2);
    text(tragetPosition(1), tragetPosition(2), tragetPosition(3) + 0.04, ...
         ' dynamicTarget2', 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'm');
end
