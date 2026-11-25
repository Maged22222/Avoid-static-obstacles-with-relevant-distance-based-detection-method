function [ikInitGuess, jointConfigs, jointVelocities, jointAccelerations, jointJerks] = ...
    updateRobotStateAndPlot(info, config, ikInitGuess, jointConfigs, ...
                            jointVelocities, jointAccelerations, jointJerks, ...
                            tIdx, dt, puma, obstacle, taskPos, timeVector)
% UPDATEROBOTSTATEANDPLOT Updates joint states (pos, vel, acc, jerk) and visualizes the robot
%
% Inputs:
%   info               - IK solver output info struct
%   config             - Joint configuration calculated by IK
%   ikInitGuess        - Previous valid joint configuration guess
%   jointConfigs       - Joint position history (N x numJoints)
%   jointVelocities    - Joint velocity history (N x numJoints)
%   jointAccelerations - Joint acceleration history (N x numJoints)
%   jointJerks         - Joint jerk history (N x numJoints)
%   tIdx               - Current time step index
%   dt                 - Time step size (s)
%   puma               - RigidBodyTree robot model
%   obstacle           - Obstacle collision object for visualization
%   taskPos            - End-effector task-space position trajectory (3 x N)
%   timeVector         - Full simulation time vector
%
% Outputs:
%   ikInitGuess        - Updated IK initial guess
%   jointConfigs       - Updated joint positions
%   jointVelocities    - Updated joint velocities
%   jointAccelerations - Updated joint accelerations
%   jointJerks         - Updated joint jerks

    if strcmp(info.Status, 'success')
        ikInitGuess = config; 
        jointConfigs(tIdx, :) = config;
        if tIdx > 1
            jointVelocities(tIdx, :) = (jointConfigs(tIdx, :) - jointConfigs(tIdx - 1, :)) / dt;
            jointAccelerations(tIdx, :) = (jointVelocities(tIdx, :) - jointVelocities(tIdx - 1, :)) / dt;
          
            jointJerks(tIdx, :) = (jointAccelerations(tIdx, :) - jointAccelerations(tIdx - 1, :)) / dt;
        end

        % Visualize robot
        show(puma, config, "Visuals", "on", "Collisions", "off", 'Frames', 'off', 'PreservePlot', false);
        hold on;
        show(obstacle);

        % Plot targetPosition so it remains visible throughout animation
        tragetPosition = [-0.2, -0.6, 0.5];
        plot3(tragetPosition(1), tragetPosition(2), tragetPosition(3), 'mp', 'MarkerSize', 12, 'MarkerFaceColor', 'y', 'LineWidth', 2);
        text(tragetPosition(1), tragetPosition(2), tragetPosition(3) + 0.04, ' targetPosition', 'FontSize', 9, 'FontWeight', 'bold', 'Color', 'm');

        plot3(taskPos(1, 1:tIdx), taskPos(2, 1:tIdx), taskPos(3, 1:tIdx), '-', 'LineWidth', 1.5);
        grid on;
        title(['Time: ', num2str(timeVector(tIdx)), ' s']);
        drawnow;
    else
        warning('IK solver failed at time step %d', tIdx);
        jointConfigs(tIdx, :) = ikInitGuess; 
    end
end
