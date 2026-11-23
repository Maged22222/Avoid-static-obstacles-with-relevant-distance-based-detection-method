function  newLinkEndpointfirst = calculateNewLinkEndpoint(puma, config, witnessPts2, rowsToCheck, colsToCheck, tragetPosition,obstacletPosition)

    robotContactPoint = zeros(1, 3);
    obstacleContactPoint = zeros(1, 3);

    % Extract the contact points 
    for i = 1:3
        robotContactPoint(:, i) = witnessPts2((3 * rowsToCheck(:, 2) - 2) + (i - 1), (2 * colsToCheck(:, 2) - 1));
        obstacleContactPoint(:, i) = witnessPts2((3 * rowsToCheck(:, 2) - 2) + (i - 1), (2 * colsToCheck(:, 2) - 1) + 1);
    end
    plot3(robotContactPoint(1), robotContactPoint(2), robotContactPoint(3), 'ro', 'MarkerSize', 10, 'LineWidth', 10);
    joint7Transform = getTransform(puma, config, 'link7'); 
    joint7Position = tform2trvec(joint7Transform); 

distanceObstacle = norm(joint7Position - obstacletPosition(1:3,end)'); 
distanceRobot = norm(joint7Position - robotContactPoint); 

distanceDifference = distanceObstacle - distanceRobot; 
disp(['Distance Difference: ', num2str(distanceDifference)]);

    VectorTargetTOEndpoint = joint7Position - robotContactPoint; 
    unitDirectionVector = VectorTargetTOEndpoint / norm(VectorTargetTOEndpoint); 
    newLinkEndpointfirst = tragetPosition + norm(VectorTargetTOEndpoint) * unitDirectionVector;
   
    plot3([tragetPosition(1), newLinkEndpointfirst(1)], ...
      [tragetPosition(2), newLinkEndpointfirst(2)], ...
      [tragetPosition(3), newLinkEndpointfirst(3)], 'g-', 'LineWidth', 2);
end