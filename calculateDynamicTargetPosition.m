function tragetPosition = calculateDynamicTargetPosition(puma, config, witnessPts2, rowsToCheck, colsToCheck, obstaclePose, endPoint)
% CALCULATEDYNAMICTARGETPOSITION Generates a dynamic target position for collision avoidance
%
% Computes:
%   1) distanceRobot = norm(joint7Position - robotContactPoint)
%   2) A perpendicular line starting from obstacle center with length equal to distanceRobot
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

    % Step 1: Calculate distanceRobot
    distanceRobot = norm(joint7Position - robotContactPoint);
    if distanceRobot == 0 || isnan(distanceRobot)
        distanceRobot = 0.2; % Safe default offset if touching obstacle center
    end

    % Step 2: Vector representing distanceRobot direction
    v = joint7Position - robotContactPoint;
    if norm(v) == 0 || any(isnan(v))
        v = [1, 0, 0];
    end

    % Compute perpendicular direction
    u_perp = cross(v, [0, 0, 1]);
    if norm(u_perp) < 1e-6
        u_perp = cross(v, [0, 1, 0]);
    end
    u_perp = u_perp / norm(u_perp);

    % Step 3: Line from the center of obstacle with total length equal to distanceRobot
    cand1 = obsCenter + distanceRobot * u_perp;
    cand2 = obsCenter - distanceRobot * u_perp;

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
         ' dynamicTarget', 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'm');
end
