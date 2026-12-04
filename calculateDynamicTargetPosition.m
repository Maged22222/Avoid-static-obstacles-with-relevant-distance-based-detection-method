function tragetPosition = calculateDynamicTargetPosition(puma, config, witnessPts2, rowsToCheck, colsToCheck, obstacle, endPoint, safeditance)

    robotContactPoint = zeros(1, 3);
    for i = 1:3
        robotContactPoint(:, i) = witnessPts2((3 * rowsToCheck(:, 2) - 2) + (i - 1), (2 * colsToCheck(:, 2) - 1));
    end

    if isobject(obstacle) || isstruct(obstacle)
        obsCenter = obstacle.Pose(1:3, 4)';
        obstacleRadius = obstacle.Radius;
    else
        obsCenter = obstacle(1:3, 4)';
        obstacleRadius = 0.05;
    end

    if any(isnan(robotContactPoint))
        robotContactPoint = obsCenter;
    end

    joint7Transform = getTransform(puma, config, 'link7');
    joint7Position = tform2trvec(joint7Transform);
    vecX = joint7Position - obsCenter;

    if norm(vecX) < 1e-6 || any(isnan(vecX))
        vecX = [1, 0, 0];
    end

    u_perp = cross(vecX, [0, 0, 1]);
    if norm(u_perp) < 1e-6
        u_perp = cross(vecX, [0, 1, 0]);
    end
    u_perp = u_perp / norm(u_perp);

    cand1 = obsCenter + safeditance * u_perp;
    cand2 = obsCenter - safeditance * u_perp;

    if norm(cand1 - robotContactPoint) >= norm(cand2 - robotContactPoint)
        tragetPosition = cand1;
    else
        tragetPosition = cand2;
    end
end
