function newLinkEndpointfirst = calculateNewLinkEndpoint(puma, config, witnessPts2, rowsToCheck, colsToCheck, tragetPosition, obstacletPosition)

    robotContactPoint = zeros(1, 3);
    obstacleContactPoint = zeros(1, 3);

    % Extract the contact points 
    for i = 1:3
        robotContactPoint(:, i) = witnessPts2((3 * rowsToCheck(:, 2) - 2) + (i - 1), (2 * colsToCheck(:, 2) - 1));
        obstacleContactPoint(:, i) = witnessPts2((3 * rowsToCheck(:, 2) - 2) + (i - 1), (2 * colsToCheck(:, 2) - 1) + 1);
    end

    % Get the position of joint 7 in the world frame
    joint7Transform = getTransform(puma, config, 'link7'); 
    joint7Position = tform2trvec(joint7Transform); 

    distanceObstacle = norm(joint7Position - obstacletPosition(1:3, end)'); 
    distanceRobot = norm(joint7Position - robotContactPoint); 

    distanceDifference = distanceObstacle - distanceRobot; 

    % If Distance Difference is NaN, let it equal 0
    if isnan(distanceDifference)
        distanceDifference = 0;
    end
    disp(['Distance Difference: ', num2str(distanceDifference)]);

    % Handle NaN contact points when shapes penetrate/overlap
    if any(isnan(robotContactPoint))
        robotContactPoint = obstacletPosition(1:3, end)';
    end

    % Visualize the contact points if valid
    if ~any(isnan(robotContactPoint))
        plot3(robotContactPoint(1), robotContactPoint(2), robotContactPoint(3), 'ro', 'MarkerSize', 10, 'LineWidth', 10);
    end

    % Plot tragetPosition so it is clearly visible
    plot3(tragetPosition(1), tragetPosition(2), tragetPosition(3), 'mp', 'MarkerSize', 14, 'MarkerFaceColor', 'y', 'LineWidth', 2);
    text(tragetPosition(1), tragetPosition(2), tragetPosition(3) + 0.04, ' targetPosition', 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'm');

    VectorTargetTOEndpoint = joint7Position - robotContactPoint; 
    vecNorm = norm(VectorTargetTOEndpoint);
    if vecNorm == 0 || isnan(vecNorm)
        unitDirectionVector = [0, 0, 1];
        newLinkEndpointfirst = tragetPosition;
    else
        unitDirectionVector = VectorTargetTOEndpoint / vecNorm; 
        newLinkEndpointfirst = tragetPosition + vecNorm * unitDirectionVector;
    end

    if any(isnan(newLinkEndpointfirst))
        newLinkEndpointfirst = tragetPosition;
    end
   
    plot3([tragetPosition(1), newLinkEndpointfirst(1)], ...
          [tragetPosition(2), newLinkEndpointfirst(2)], ...
          [tragetPosition(3), newLinkEndpointfirst(3)], 'g-', 'LineWidth', 2);
end
