function [splineX, splineY, splineZ] = make_spline_switch(internewWaypointTimes, internewWaypoints, bc_type, bc_values)
% MAKE_SPLINE_SWITCH Generates cubic splines with selectable boundary conditions
%
% Supported bc_type:
%   'clamped'     - Clamped (complete) spline with specified first derivatives [bc_values(1), bc_values(2)]
%   'second'      - Specified second derivatives [bc_values(1), bc_values(2)] (default [0, 0] for natural spline)
%   'periodic'    - Periodic spline (requires first and last waypoint to match)
%   'variational' - Natural / variational spline (zero second derivatives at ends)
%   'not-a-knot'  - Not-a-knot spline (default spline end conditions)

    if nargin < 4 || isempty(bc_values)
        bc_values = [0, 0];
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
