function tragetPosition = calculateDynamicTargetPosition(puma, config, witnessPts2, rowsToCheck, colsToCheck, obstacle, endPoint)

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

    % Distance (x) from center of obstacle to link7
    joint7Transform = getTransform(puma, config, 'link7');
    joint7Position = tform2trvec(joint7Transform);
    vecX = joint7Position - obsCenter;
    x = norm(vecX); %#ok<NASGU>

    if norm(vecX) < 1e-6 || any(isnan(vecX))
        vecX = [1, 0, 0];
    end

    % Compute the longest distance (L) at the robot where the contact is
    bodyIdx = rowsToCheck(:, 2);
    linkOrigin = tform2trvec(getTransform(puma, config, puma.BodyNames{bodyIdx}));
    distToLink7 = norm(joint7Position - robotContactPoint);
    distToLinkOrigin = norm(linkOrigin - robotContactPoint);
    L = max(distToLink7, distToLinkOrigin);

    if L == 0 || isnan(L)
        L = 0.2;
    end

    % Increase L by 0.2*L + radius of obstacle
    totalDistance = L + 0.2 * L + obstacleRadius;

    % Compute unit vector perpendicular to X
    u_perp = cross(vecX, [0, 0, 1]);
    if norm(u_perp) < 1e-6
        u_perp = cross(vecX, [0, 1, 0]);
    end
    u_perp = u_perp / norm(u_perp);

    % Line from the center of obstacle perpendicular to X with length totalDistance
    cand1 = obsCenter + totalDistance * u_perp;
    cand2 = obsCenter - totalDistance * u_perp;

    if nargin >= 7 && ~isempty(endPoint)
        if norm(cand1 - endPoint(:)') <= norm(cand2 - endPoint(:)')
            tragetPosition = cand1;
        else
            tragetPosition = cand2;
        end
    else
        tragetPosition = cand1;
    end
end
