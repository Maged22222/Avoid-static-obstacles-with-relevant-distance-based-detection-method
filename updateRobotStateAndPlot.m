function [ikInitGuess, jointConfigs, jointVelocities, jointAccelerations, jointJerks] = ...
    updateRobotStateAndPlot(info, config, ikInitGuess, jointConfigs, ...
                            jointVelocities, jointAccelerations, jointJerks, ...
                            tIdx, dt, puma, obstacle, taskPos, timeVector)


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

        plot3(taskPos(1, 1:tIdx), taskPos(2, 1:tIdx), taskPos(3, 1:tIdx), '-', 'LineWidth', 1.5);
        grid on;
        title(['Time: ', num2str(timeVector(tIdx)), ' s']);
        drawnow;
    else
        warning('IK solver failed at time step %d', tIdx);
        jointConfigs(tIdx, :) = ikInitGuess; 
    end
end
