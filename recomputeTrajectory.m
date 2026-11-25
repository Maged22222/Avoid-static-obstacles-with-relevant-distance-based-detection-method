function [ taskPos,taskVel,taskAcc] = recomputeTrajectory(taskPos, taskVel, taskAcc, waypoints, timeVector,tIdx,timeVectorall)
   
     currentVel=taskVel(:, tIdx:end);
     currentAcc= taskAcc(:, tIdx:end);    
    equvelenttime= timeVector(end)-timeVector(1);      
    newTimeVector = linspace(0,  equvelenttime, numel(timeVector));
   
    % compute trajectory 
    [taskPosPrimary, ~, ~] = quinticpolytraj([waypoints(:,1),waypoints(:,end) ], [0,   equvelenttime], newTimeVector, ...
        'VelocityBoundaryCondition', [currentVel(:,1), [0; 0; 0]], ...
        'AccelerationBoundaryCondition', [currentAcc(:,1), [0; 0; 0]]);

    newwaypointTimes = linspace(0, equvelenttime, size( waypoints, 2));
    
numIntermediatePoints = 0; 
internewWaypoints = [];
internewWaypointTimes = [];

for i = 1:size( waypoints, 2)- 1
    intermediatePoints = linspace(0, 1, numIntermediatePoints + 2);
    for j = 1:numel(intermediatePoints)
        tau = intermediatePoints(j);
        internewWaypoints = [internewWaypoints,waypoints(:, i) * (1 - tau) + waypoints(:, i + 1) * tau];
        internewWaypointTimes = [internewWaypointTimes,  newwaypointTimes(i) * (1 - tau) +  newwaypointTimes(i + 1) * tau];
    end
end

% Remove duplicate 
[uniqueTimes, uniqueIdx] = unique(internewWaypointTimes, 'stable');
internewWaypointTimes = uniqueTimes;
internewWaypoints = internewWaypoints(:, uniqueIdx);

PointsBTWwaypointsTimes = ones(1,numel( newTimeVector)).* equvelenttime;  



%% Use spline interpolation 

trajectoryTypes = {'clamped', 'second', 'periodic', 'variational', 'not-a-knot'};
typeIdx = 1; % 1 for 'clamped', 2 for 'second', 3 for 'periodic', 4 for 'variational', 5 for 'not-a-knot'
selectedType = trajectoryTypes{typeIdx};
[splineX, splineY, splineZ] = make_spline_switch(internewWaypointTimes, internewWaypoints, selectedType, [0 0]);

% Evaluate the position 
taskPosPrimary = zeros(3, numel(PointsBTWwaypointsTimes));
taskPosPrimary(1, :) = ppval(splineX, PointsBTWwaypointsTimes);
taskPosPrimary(2, :) = ppval(splineY, PointsBTWwaypointsTimes);
taskPosPrimary(3, :) = ppval(splineZ, PointsBTWwaypointsTimes);

splineX_vel = fnder(splineX, 1); 
splineY_vel = fnder(splineY, 1); 
splineZ_vel = fnder(splineZ, 1); 

% Evaluate the velocity 
taskVelspline = zeros(3, numel(PointsBTWwaypointsTimes));
taskVelspline(1, :) = ppval(splineX_vel, PointsBTWwaypointsTimes);
taskVelspline(2, :) = ppval(splineY_vel, PointsBTWwaypointsTimes);
taskVelspline(3, :) = ppval(splineZ_vel, PointsBTWwaypointsTimes);

splineX_acc = fnder(splineX, 2); 
splineY_acc = fnder(splineY, 2); 
splineZ_acc = fnder(splineZ, 2); 

% Evaluate the acceleration 
taskAccspline = zeros(3, numel(PointsBTWwaypointsTimes));
taskAccspline(1, :) = ppval(splineX_acc, PointsBTWwaypointsTimes);
taskAccspline(2, :) = ppval(splineY_acc, PointsBTWwaypointsTimes);
taskAccspline(3, :) = ppval(splineZ_acc, PointsBTWwaypointsTimes);
     

         
      
closestIndices = zeros(1, size(internewWaypoints, 2)); 
VelocityBoundaryCondition = zeros(3, size(internewWaypoints, 2)); 
AccelerationBoundaryCondition = zeros(3,size(internewWaypoints, 2)); 
VelocityBoundaryCondition(:,1)=currentVel(:,1);
AccelerationBoundaryCondition(:,1)=currentAcc(:,1);
VelocityBoundaryCondition(:,end)=currentVel(:,end);
AccelerationBoundaryCondition(:,end)=currentAcc(:,end);
 

for i = 2:(size(internewWaypoints, 2)-1)

    targetPoint = internewWaypoints(:, i);
    
    distances = sqrt(sum((taskPosPrimary - targetPoint).^2, 1)); 
    [~, closestIdx] = min(distances); 
    
    
    closestIndices(i) = closestIdx;
    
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

end

function [splineX, splineY, splineZ] = make_spline_switch(internewWaypointTimes, internewWaypoints, bc_type, bc_values)
    if nargin < 4 || isempty(bc_values)
        bc_values = [0 0];
    end

    switch lower(bc_type)
        case 'second'
            splineX = csape(internewWaypointTimes, [bc_values(1), internewWaypoints(1,:), bc_values(2)], 'second');
            splineY = csape(internewWaypointTimes, [bc_values(1), internewWaypoints(2,:), bc_values(2)], 'second');
            splineZ = csape(internewWaypointTimes, [bc_values(1), internewWaypoints(3,:), bc_values(2)], 'second');

        case 'clamped'
            splineX = csape(internewWaypointTimes, [bc_values(1), internewWaypoints(1,:), bc_values(2)], 'clamped');
            splineY = csape(internewWaypointTimes, [bc_values(1), internewWaypoints(2,:), bc_values(2)], 'clamped');
            splineZ = csape(internewWaypointTimes, [bc_values(1), internewWaypoints(3,:), bc_values(2)], 'clamped');

        case 'periodic'
            if norm(internewWaypoints(:, 1) - internewWaypoints(:, end)) > 1e-5
                warning('Periodic spline requires first and last waypoint to match. Using not-a-knot as fallback.');
                splineX = csape(internewWaypointTimes, internewWaypoints(1,:), 'not-a-knot');
                splineY = csape(internewWaypointTimes, internewWaypoints(2,:), 'not-a-knot');
                splineZ = csape(internewWaypointTimes, internewWaypoints(3,:), 'not-a-knot');
            else
                splineX = csape(internewWaypointTimes, internewWaypoints(1,:), 'periodic');
                splineY = csape(internewWaypointTimes, internewWaypoints(2,:), 'periodic');
                splineZ = csape(internewWaypointTimes, internewWaypoints(3,:), 'periodic');
            end

        case 'variational'
            splineX = csape(internewWaypointTimes, internewWaypoints(1,:), 'variational');
            splineY = csape(internewWaypointTimes, internewWaypoints(2,:), 'variational');
            splineZ = csape(internewWaypointTimes, internewWaypoints(3,:), 'variational');

        case 'not-a-knot'
            splineX = csape(internewWaypointTimes, internewWaypoints(1,:), 'not-a-knot');
            splineY = csape(internewWaypointTimes, internewWaypoints(2,:), 'not-a-knot');
            splineZ = csape(internewWaypointTimes, internewWaypoints(3,:), 'not-a-knot');

        otherwise
            error('Unknown boundary condition type: %s', bc_type);
    end
end   
 