function [ taskPos,taskVel,taskAcc] = recomputeTrajectory13(taskPos, taskVel, taskAcc, waypoints, timeVector,tIdx,timeVectorall)
   
     currentVel=taskVel(:, tIdx:end);
     currentAcc= taskAcc(:, tIdx:end);    
    equvelenttime= timeVector(end)-timeVector(1);      
    newTimeVector = linspace(0,  equvelenttime, numel(timeVector));
   
    % compute trajectory using quintic polynomial
    [taskPosPrimary, ~, ~] = quinticpolytraj([waypoints(:,1),waypoints(:,end) ], [0,   equvelenttime], newTimeVector, ...
        'VelocityBoundaryCondition', [currentVel(:,1), [0; 0; 0]], ...
        'AccelerationBoundaryCondition', [currentAcc(:,1), [0; 0; 0]]);

   % Calculate cumulative distances for all points
cumulativeDistancesForAllPointsOrginal = zeros(1, numel(timeVector));
for j = 2:numel(timeVector)
    % Compute Euclidean distance between consecutive points
    distance = norm(taskPosPrimary(:, j) - taskPosPrimary(:, j - 1));
    cumulativeDistancesForAllPointsOrginal(j) = cumulativeDistancesForAllPointsOrginal(j - 1) + distance;
end
cumulativepercentageForAllPointsOrginal = cumulativeDistancesForAllPointsOrginal / cumulativeDistancesForAllPointsOrginal(end);
     
    newwaypointTimes = linspace(0, equvelenttime, size( waypoints, 2));
    
   
  % Number of intermediate points between each pair
numIntermediatePoints = 0; 
internewWaypoints = [];
internewWaypointTimes = [];

for i = 1:size( waypoints, 2)- 1
    % Linearly interpolate between consecutive waypoints
    intermediatePoints = linspace(0, 1, numIntermediatePoints + 2);
    for j = 1:numel(intermediatePoints)
        tau = intermediatePoints(j);
        internewWaypoints = [internewWaypoints,waypoints(:, i) * (1 - tau) + waypoints(:, i + 1) * tau];
        internewWaypointTimes = [internewWaypointTimes,  newwaypointTimes(i) * (1 - tau) +  newwaypointTimes(i + 1) * tau];
    end
end

% Remove duplicate times and waypoints
[uniqueTimes, uniqueIdx] = unique(internewWaypointTimes, 'stable');
internewWaypointTimes = uniqueTimes;
internewWaypoints = internewWaypoints(:, uniqueIdx);

% recalculye for the internewWaypointTimes
PointsBTWwaypointsTimes = ones(1,numel( newTimeVector)).* equvelenttime;  
PointsBTWwaypointsTimes=PointsBTWwaypointsTimes.*cumulativepercentageForAllPointsOrginal;


%% Use spline interpolation with the corrected waypoints and times
splineX = spline(internewWaypointTimes, internewWaypoints(1, :));
splineY = spline(internewWaypointTimes, internewWaypoints(2, :));
splineZ = spline(internewWaypointTimes, internewWaypoints(3, :));

% Evaluate the position at every point
taskPosPrimary = zeros(3, numel(PointsBTWwaypointsTimes));
taskPosPrimary(1, :) = ppval(splineX, PointsBTWwaypointsTimes);
taskPosPrimary(2, :) = ppval(splineY, PointsBTWwaypointsTimes);
taskPosPrimary(3, :) = ppval(splineZ, PointsBTWwaypointsTimes);

% Compute the first derivative (velocity) for each dimension
splineX_vel = fnder(splineX, 1); % First derivative of X
splineY_vel = fnder(splineY, 1); % First derivative of Y
splineZ_vel = fnder(splineZ, 1); % First derivative of Z

% Evaluate the velocity at every point
taskVelspline = zeros(3, numel(PointsBTWwaypointsTimes));
taskVelspline(1, :) = ppval(splineX_vel, PointsBTWwaypointsTimes);
taskVelspline(2, :) = ppval(splineY_vel, PointsBTWwaypointsTimes);
taskVelspline(3, :) = ppval(splineZ_vel, PointsBTWwaypointsTimes);

% Compute the second derivative (acceleration) for each dimension
splineX_acc = fnder(splineX, 2); % Second derivative of X
splineY_acc = fnder(splineY, 2); % Second derivative of Y
splineZ_acc = fnder(splineZ, 2); % Second derivative of Z

% Evaluate the acceleration at every point
taskAccspline = zeros(3, numel(PointsBTWwaypointsTimes));
taskAccspline(1, :) = ppval(splineX_acc, PointsBTWwaypointsTimes);
taskAccspline(2, :) = ppval(splineY_acc, PointsBTWwaypointsTimes);
taskAccspline(3, :) = ppval(splineZ_acc, PointsBTWwaypointsTimes);
     

         
      
closestIndices = zeros(1, size(internewWaypoints, 2)); % To store indices of closest points
VelocityBoundaryCondition = zeros(3, size(internewWaypoints, 2)); % To store velocities
AccelerationBoundaryCondition = zeros(3,size(internewWaypoints, 2)); % To store accelerations
VelocityBoundaryCondition(:,1)=currentVel(:,1);
AccelerationBoundaryCondition(:,1)=currentAcc(:,1);
VelocityBoundaryCondition(:,end)=currentVel(:,end);
AccelerationBoundaryCondition(:,end)=currentAcc(:,end);
 
% Loop through each target point
for i = 2:(size(internewWaypoints, 2)-1)
    % Extract the current target point
    targetPoint = internewWaypoints(:, i);
    
    % Find the closest point in taskPos
    distances = sqrt(sum((taskPosPrimary - targetPoint).^2, 1)); % Compute Euclidean distances
    [~, closestIdx] = min(distances); % Find the index of the minimum distance
    
    % Store the index of the closest point
    closestIndices(i) = closestIdx;
    
    % Extract velocity and acceleration at the closest point
    VelocityBoundaryCondition(:, i) = taskVelspline(:, closestIdx);
    AccelerationBoundaryCondition(:, i) = taskAccspline(:, closestIdx);
end
 


    
     waypointTimes= linspace(0, equvelenttime, size( internewWaypoints, 2));
       totalnewwaypointTimesdistance= zeros(1, size( internewWaypoints, 2));
        for i=2:size( internewWaypoints, 2)
               d=norm(internewWaypoints(:, i-1) -internewWaypoints(:, i));
               totalnewwaypointTimesdistance(i)=totalnewwaypointTimesdistance(i-1)+d;
        end
         for i=2:size( internewWaypoints, 2)
              waypointTimes(i)= waypointTimes(i-1)+( norm( internewWaypoints(:, i)- internewWaypoints(:, i-1)))/totalnewwaypointTimesdistance(end);
         end
       waypointTimes=waypointTimes.*equvelenttime;
    
       
  
       
    [newtaskPos, newtaskVel, newtaskAcc] = quinticpolytraj(internewWaypoints,waypointTimes,newTimeVector, ... 
            'VelocityBoundaryCondition',VelocityBoundaryCondition, ...
            'AccelerationBoundaryCondition',AccelerationBoundaryCondition);

   

        taskPos = [taskPos(:, 1:tIdx-1), ones(size(taskPos, 1), size(timeVector, 2)).*waypoints(:,end)];
        v1=size(taskPos(:, 1:tIdx-1),2);
        v2=size(newtaskPos,2);
        remaincolums=numel(timeVectorall)-v1-v2;

        taskPos(:,1:(v1+v2)) = [taskPos(:, 1:tIdx-1), newtaskPos];
        taskVel(:,1:(v1+v2)) = [taskVel(:, 1:tIdx-1), newtaskVel];
        taskAcc(:,1:(v1+v2)) = [taskAcc(:, 1:tIdx-1), newtaskAcc];


        taskPos(:,(v1+v2)+1:end)=(ones(size(taskPos, 1),  remaincolums).*newtaskPos(:,end));
        taskVel(:,(v1+v2)+1:end)=(ones(size(taskVel, 1),  remaincolums).* newtaskVel(:,end));
        taskAcc(:,(v1+v2)+1:end)=(ones(size(taskPos, 1),  remaincolums).*newtaskAcc(:,end));



   

     plot3(taskPos(1, :),taskPos(2, :), taskPos(3, :), '-', 'LineWidth', 1.5);
        grid on;
 plot3(internewWaypoints(1, :),internewWaypoints(2, :), internewWaypoints(3, :), 'b', 'LineWidth', 1.5);   
 plot3(internewWaypoints(1, :),internewWaypoints(2, :),internewWaypoints(3, :), 'o', 'LineWidth', 1.5);   
 