function PlotDynamicTrajectoriesNumericalDifferentiation(puma, q, trajTimes, eeName, angleThreshold, waypoints, waypointTimes)
   
    numTimeSteps = numel(trajTimes);
    numJoints = size(q, 1);
    numWaypoints = size(waypoints, 2);
    eePositions = zeros(3, numTimeSteps); 
    eeOrientations = zeros(3, numTimeSteps); 
p
    for tIdx = 1:numTimeSteps
        jointConfig = q(:, tIdx)';

        eePose = getTransform(puma, jointConfig, eeName);

        eePositions(:, tIdx) = tform2trvec(eePose);

        eeOrientations(:, tIdx) = tform2eul(eePose);
    end

    eePositions(abs(eePositions) < angleThreshold) = 0;
    eeOrientations(abs(eeOrientations) < angleThreshold) = 0;

    dt = mean(diff(trajTimes));
    windowSize = 5;
    eeVelocities = diff(eePositions, 1, 2) / dt;
    eeVelocities = [zeros(3, 1),  eeVelocities];

    eeAngularVelocities = diff(eeOrientations, 1, 2) / dt;
    eeAngularVelocities = [zeros(3, 1), eeAngularVelocities];

    eeAccelerations = diff(eeVelocities, 1, 2) / dt;
    eeAccelerations = [zeros(3, 1),   eeAccelerations];

    eeAngularAccelerations = diff(eeAngularVelocities, 1, 2) / dt;
    eeAngularAccelerations = [zeros(3, 1),   eeAngularAccelerations];

    eejerks=  diff( eeAccelerations, 1, 2) / dt;
    eejerks = [zeros(3, 1), eejerks];

    eeAngularjerks= diff( eeAngularAccelerations, 1, 2) / dt;
    eeAngularjerks = [zeros(3, 1), eeAngularjerks];

    jointVelocities = diff(q, 1, 2) / dt;
    jointVelocities = [zeros(numJoints, 1), jointVelocities];

    jointAccelerations = diff(jointVelocities, 1, 2) / dt;
    jointAccelerations = [zeros(numJoints, 1), jointAccelerations];

    jointJerks=diff( jointAccelerations, 1, 2) / dt;
    jointJerks = [zeros(numJoints, 1),  jointJerks];

    trajTimesVel = trajTimes;
    trajTimesAcc = trajTimes;

    figure;
    subplot(3, 1, 1);
    plot(trajTimes, eePositions(1, :), 'LineWidth', 1.5);
    for wIdx = 1:numWaypoints
            xline(waypointTimes(wIdx), 'k--');
    end
    title('End-Effector X Position');
    xlabel('Time (s)');
    ylabel('X (m)');
    grid on;

    subplot(3, 1, 2);
    plot(trajTimes, eePositions(2, :), 'LineWidth', 1.5);
    title('End-Effector Y Position');
    xlabel('Time (s)');
    ylabel('Y (m)');
    grid on;

    subplot(3, 1, 3);
    plot(trajTimes, eePositions(3, :), 'LineWidth', 1.5);
    title('End-Effector Z Position');
    xlabel('Time (s)');
    ylabel('Z (m)');
    grid on;

    figure;
    subplot(3, 1, 1);
    plot(trajTimesVel, eeVelocities(1, :), 'LineWidth', 1.5);
    title('End-Effector X Velocity');
    xlabel('Time (s)');
    ylabel('Velocity X (m/s)');
    grid on;

    subplot(3, 1, 2);
    plot(trajTimesVel, eeVelocities(2, :), 'LineWidth', 1.5);
    title('End-Effector Y Velocity');
    xlabel('Time (s)');
    ylabel('Velocity Y (m/s)');
    grid on;

    subplot(3, 1, 3);
    plot(trajTimesVel, eeVelocities(3, :), 'LineWidth', 1.5);
    title('End-Effector Z Velocity');
    xlabel('Time (s)');
    ylabel('Velocity Z (m/s)');
    grid on;

    figure;
    subplot(3, 1, 1);
    plot(trajTimesAcc, eeAccelerations(1, :), 'LineWidth', 1.5);
    title('End-Effector X Acceleration');
    xlabel('Time (s)');
    ylabel('Acceleration X (m/s^2)');
    grid on;

    subplot(3, 1, 2);
    plot(trajTimesAcc, eeAccelerations(2, :), 'LineWidth', 1.5);
    title('End-Effector Y Acceleration');
    xlabel('Time (s)');
    ylabel('Acceleration Y (m/s^2)');
    grid on;

    subplot(3, 1, 3);
    plot(trajTimesAcc, eeAccelerations(3, :), 'LineWidth', 1.5);
    title('End-Effector Z Acceleration');
    xlabel('Time (s)');
    ylabel('Acceleration Z (m/s^2)');
    grid on;

figure;
subplot(3, 1, 1);
plot(trajTimes, (eeOrientations(1, :)), 'LineWidth', 1.5);
for wIdx = 1:numWaypoints
            xline(waypointTimes(wIdx), 'k--');
 end
title('End-Effector Roll');
xlabel('Time (s)');
ylabel('Roll (°)');
grid on;

subplot(3, 1, 2);
plot(trajTimes,(eeOrientations(2, :)), 'LineWidth', 1.5);
for wIdx = 1:numWaypoints
            xline(waypointTimes(wIdx), 'k--');
 end
title('End-Effector Pitch');
xlabel('Time (s)');
ylabel('Pitch (°)');
grid on;

subplot(3, 1, 3);
plot(trajTimes, (eeOrientations(3, :)), 'LineWidth', 1.5);
for wIdx = 1:numWaypoints
            xline(waypointTimes(wIdx), 'k--');
 end
title('End-Effector Yaw');
xlabel('Time (s)');
ylabel('Yaw (°)');
grid on;

figure;
subplot(3, 1, 1);
plot(trajTimesVel, eeAngularVelocities(1, :), 'LineWidth', 1.5);
title('End-Effector Roll Velocity');
xlabel('Time (s)');
ylabel(' Angular Velocity Roll (m/s)');
grid on;

subplot(3, 1, 2);
plot(trajTimesVel, eeAngularVelocities(2, :), 'LineWidth', 1.5);
title('End-Effector Pitch Velocity');
xlabel('Time (s)');
ylabel(' AngularVelocity Pitch (m/s)');
grid on;

subplot(3, 1, 3);
plot(trajTimesVel, eeAngularVelocities(3, :), 'LineWidth', 1.5);
title('End-Effector Yaw Velocity');
xlabel('Time (s)');
ylabel(' Angular Velocity Yaw (m/s)');
grid on;

figure;
subplot(3, 1, 1);
plot(trajTimesAcc, eeAngularAccelerations(1, :), 'LineWidth', 1.5);
title('End-Effector  Roll Acceleration');
xlabel('Time (s)');
ylabel('Angular Acceleration  Roll (m/s^2)');
grid on;

subplot(3, 1, 2);
plot(trajTimesAcc, eeAngularAccelerations(2, :), 'LineWidth', 1.5);
title('End-Effector Pitch Acceleration');
xlabel('Time (s)');
ylabel('Angular Acceleration Pitch (m/s^2)');
grid on;

subplot(3, 1, 3);
plot(trajTimesAcc, eeAngularAccelerations(3, :), 'LineWidth', 1.5);
title('End-Effector Yaw Acceleration ');
xlabel('Time (s)');
ylabel('Angular Acceleration Yaw (m/s^2)');
grid on;

    figure;
    plot3(eePositions(1, :), eePositions(2, :), eePositions(3, :), 'b-', 'LineWidth', 1.5);
    hold on;
    if ~isempty(waypoints)
      plot3(waypoints(1, :), waypoints(2, :), waypoints(3, :), 'ro', 'MarkerSize', 6);
    end
    title('End-Effector Task-Space Trajectory');
    xlabel('X (m)');
    ylabel('Y (m)');
    zlabel('Z (m)');
    grid on;
    legend('Trajectory', 'Waypoints');

    for i = 1:numJoints
        figure;

        subplot(3, 1, 1);
        hold on;
        plot(trajTimes, q(i, 1:numel(trajTimes)), 'LineWidth', 1.5);
        for wIdx = 1:numWaypoints
            xline(waypointTimes(wIdx), 'k--');
        end
        title(['Joint ', num2str(i), ' Position']);
        xlabel('Time (s)');
        ylabel('Position (rad)');
        legend('Trajectory', 'Waypoints');
        grid on;

        subplot(3, 1, 2);
        hold on;
        plot(trajTimes, jointVelocities(i,  1:numel(trajTimes)), 'LineWidth', 1.5);
        for wIdx = 1:numWaypoints
            xline(waypointTimes(wIdx), 'k--');
        end
        title(['Joint ', num2str(i), ' Velocity']);
        xlabel('Time (s)');
        ylabel('Velocity (rad/s)');
        grid on;

        subplot(3, 1, 3);
        hold on;
        plot(trajTimes, jointAccelerations(i,  1:numel(trajTimes)), 'LineWidth', 1.5);
        for wIdx = 1:numWaypoints
            xline(waypointTimes(wIdx), 'k--');
        end
        title(['Joint ', num2str(i), ' Acceleration']);
        xlabel('Time (s)');
        ylabel('Acceleration (rad/s^2)');
        grid on;
    end

figure;
plot(trajTimes, q(:,1:numel(trajTimes)), 'LineWidth', 1.5);
title('Joint Positions');
xlabel('Time (s)');
ylabel('Position (rad)');
legend(arrayfun(@(x) sprintf('Joint %d', x), 1:numJoints, 'UniformOutput', false));
grid on;

figure;
plot(trajTimes, jointVelocities(:,1:numel(trajTimes)), 'LineWidth', 1.5);
title('Joint Velocities');
xlabel('Time (s)');
ylabel('Velocity (rad/s)');
legend(arrayfun(@(x) sprintf('Joint %d', x), 1:numJoints, 'UniformOutput', false));
grid on;

figure;
plot(trajTimes, jointAccelerations(:,1:numel(trajTimes)), 'LineWidth', 1.5);
title('Joint Accelerations');
xlabel('Time (s)');
ylabel('Acceleration (rad/s^2)');
legend(arrayfun(@(x) sprintf('Joint %d', x), 1:numJoints, 'UniformOutput', false));
grid on;

timeVectorJerk =trajTimes(1:end);

figure;
plot(timeVectorJerk, jointJerks(:,1:numel(trajTimes)), 'LineWidth', 1.5);
title('Joint-Space Jerks');
xlabel('Time (s)');
ylabel('Jerk (rad/s^3)');
legend(arrayfun(@(x) sprintf('Joint %d', x), 1:numJoints, 'UniformOutput', false));
grid on;

figure;
plot(trajTimes,  eePositions(1, :), 'r', 'LineWidth', 1.5); hold on;
plot(trajTimes,  eePositions(2, :), 'g', 'LineWidth', 1.5);
plot(trajTimes,  eePositions(3, :), 'b', 'LineWidth', 1.5);
title('Task-Space Positions');
xlabel('Time (s)');
ylabel('Position (m)');
legend('X', 'Y', 'Z');
grid on;

figure;
plot(trajTimes,  eeOrientations(1, :), 'r', 'LineWidth', 1.5); hold on;
plot(trajTimes,   eeOrientations(2, :), 'g', 'LineWidth', 1.5);
plot(trajTimes,   eeOrientations(3, :), 'b', 'LineWidth', 1.5);
title('Task-Space angular Positions');
xlabel('Time (s)');
ylabel('Position (m)');
legend('Roll', 'Pitch', 'Yaw');
grid on;

figure;
plot(trajTimes,  eeVelocities(1, :), 'r', 'LineWidth', 1.5); hold on;
plot(trajTimes,   eeVelocities(2, :), 'g', 'LineWidth', 1.5);
plot(trajTimes,   eeVelocities(3, :), 'b', 'LineWidth', 1.5);
title('Task-Space velocities');
xlabel('Time (s)');
ylabel('Velocity (m/s)');
legend('X', 'Y', 'Z');
grid on;
 
figure;
plot(trajTimes,  eeAngularVelocities(1, :), 'r', 'LineWidth', 1.5); hold on;
plot(trajTimes,   eeAngularVelocities(2, :), 'g', 'LineWidth', 1.5);
plot(trajTimes,   eeAngularVelocities(3, :), 'b', 'LineWidth', 1.5);
title('Task-Space angular velcities');
xlabel('Time (s)');
ylabel('Velocity (rad/s)');
legend('Roll', 'Pitch', 'Yaw');
grid on;

figure;
plot(trajTimes,  eeAccelerations(1, :), 'r', 'LineWidth', 1.5); hold on;
plot(trajTimes,   eeAccelerations(2, :), 'g', 'LineWidth', 1.5);
plot(trajTimes,   eeAccelerations(3, :), 'b', 'LineWidth', 1.5);
title('Task-Space accelerations');
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');
legend('X', 'Y', 'Z');
grid on;

figure;
plot(trajTimes,   eeAngularAccelerations(1, :), 'r', 'LineWidth', 1.5); hold on;
plot(trajTimes,    eeAngularAccelerations(2, :), 'g', 'LineWidth', 1.5);
plot(trajTimes,    eeAngularAccelerations(3, :), 'b', 'LineWidth', 1.5);
title('Task-Space angular accelerations');
xlabel('Time (s)');
ylabel('Acceleration (rad/s^2)');
legend('Roll', 'Pitch', 'Yaw');
grid on;

figure;
plot(trajTimes,   eejerks(1, :), 'r', 'LineWidth', 1.5); hold on;
plot(trajTimes,    eejerks(2, :), 'g', 'LineWidth', 1.5);
plot(trajTimes,    eejerks(3, :), 'b', 'LineWidth', 1.5);
title('Task-Space jerks');
xlabel('Time (s)');
ylabel('Jerk (m/s^3)');
legend('X', 'Y', 'Z');
grid on;

figure;
plot(trajTimes,  eeAngularjerks(1, :), 'r', 'LineWidth', 1.5); hold on;
plot(trajTimes,    eeAngularjerks(2, :), 'g', 'LineWidth', 1.5);
plot(trajTimes,    eeAngularjerks(3, :), 'b', 'LineWidth', 1.5);
title('Task-Space angular jerks');
xlabel('Time (s)');
ylabel('Jerk (rad/s^3)');
legend('Roll', 'Pitch', 'Yaw');
grid on;
end
