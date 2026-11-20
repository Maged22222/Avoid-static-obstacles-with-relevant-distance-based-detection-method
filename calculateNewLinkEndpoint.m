function  newLinkEndpointfirst = calculateNewLinkEndpoint(puma, config, witnessPts2, rowsToCheck, colsToCheck, tragetPosition,obstacletPosition)

    
    % Initialize variables for storing contact points
    robotContactPoint = zeros(1, 3);
    obstacleContactPoint = zeros(1, 3);

    % Extract the contact points from witnessPts2
    for i = 1:3
        robotContactPoint(:, i) = witnessPts2((3 * rowsToCheck(:, 2) - 2) + (i - 1), (2 * colsToCheck(:, 2) - 1));
        obstacleContactPoint(:, i) = witnessPts2((3 * rowsToCheck(:, 2) - 2) + (i - 1), (2 * colsToCheck(:, 2) - 1) + 1);
    end

    % Visualize the contact points
    plot3(robotContactPoint(1), robotContactPoint(2), robotContactPoint(3), 'ro', 'MarkerSize', 10, 'LineWidth', 10);

    % Get the position of joint 7 in the world frame
    joint7Transform = getTransform(puma, config, 'link7'); % Transformation of joint 7
    joint7Position = tform2trvec(joint7Transform); % Extract position of joint 7

    % Step 1: Calculate the normal distances
distanceObstacle = norm(joint7Position - obstacletPosition(1:3,end)'); % Distance from obstacle to joint7Position
distanceRobot = norm(joint7Position - robotContactPoint); % Distance from robotContactPoint to joint7Position

% Step 2: Calculate the difference in distances
distanceDifference = distanceObstacle - distanceRobot; % Difference in distances
disp(['Distance Difference: ', num2str(distanceDifference)]);

%  Compute the direction vector from joint7Position to robotContactPoint
    VectorTargetTOEndpoint = joint7Position - robotContactPoint; % Vector from joint 7 to contact point
    unitDirectionVector = VectorTargetTOEndpoint / norm(VectorTargetTOEndpoint); % Normalize to get unit vector
    newLinkEndpointfirst = tragetPosition + norm(VectorTargetTOEndpoint) * unitDirectionVector;
   
    plot3([tragetPosition(1), newLinkEndpointfirst(1)], ...
      [tragetPosition(2), newLinkEndpointfirst(2)], ...
      [tragetPosition(3), newLinkEndpointfirst(3)], 'g-', 'LineWidth', 2); % Green line for the adjusted and rotated vector

end