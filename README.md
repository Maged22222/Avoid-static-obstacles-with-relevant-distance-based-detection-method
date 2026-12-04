# Dynamic Obstacle Avoidance for PUMA 560 Manipulator

## Core Idea
This code is used to expect the easiest path to avoid static obstacles relative to the distance.

The simulation plans a smooth initial task-space trajectory for a 6-DOF PUMA 560 robotic manipulator from a start point to an end point. Using a larger virtual detection sphere (`imagnaryobstacle`) around the real obstacle (`obstacle`), the robot detects impending collisions early, computes a dynamic detour waypoint in the horizontal plane at a configurable safe distance (`safeditance`) away from the obstacle and furthest from the robot, and smoothly replans the remaining trajectory using cubic spline interpolation.

## How It Works
1. **Initial Trajectory**: Generates a smooth quintic polynomial trajectory (`quinticpolytraj`) between `startPoint` and `endPoint` in task space.
2. **Inverse Kinematics & Collision Monitoring**: At each time step, solves IK for `link7` and checks for collisions against the virtual detection sphere first, then the actual obstacle.
3. **Dynamic Detour Generation**: When a collision is detected, `calculateDynamicTargetPosition` computes a horizontal vector perpendicular to the obstacle-to-`link7` direction, extends it by `safeditance`, and selects the side furthest from the robot's contact point.
4. **Spline Replanning**: `recomputeTrajectory` builds a smooth spline through the current position, detour target, and `endPoint` using the boundary condition selected in `main.m` (`clamped`, `second`, `periodic`, `variational`, or `not-a-knot`).
5. **Visualization & Analysis**: Animates the PUMA 560 in 3D and plots task-space and joint-space positions, velocities, accelerations, and jerks.

## File Structure
- `main.m` — Main simulation script, parameters (`safeditance`, `detection_distance`, `typeIdx` / `selectedType`), and execution loop.
- `handleCollisionAvoidance.m` — Detects collisions, triggers detour calculation, and invokes trajectory replanning.
- `calculateDynamicTargetPosition.m` — Computes the perpendicular detour waypoint in the horizontal plane at `safeditance`.
- `calculateNewLinkEndpoint.m` — Computes link endpoint offsets from contact witness points.
- `recomputeTrajectory.m` — Replans the remaining trajectory using spline interpolation.
- `make_spline_switch.m` — Builds cubic splines (`csape`) for the selected boundary condition type.
- `updateRobotStateAndPlot.m` — Updates joint states (position, velocity, acceleration, jerk) and refreshes the 3D robot plot.
- `PlotDynamicTrajectoriesNumericalDifferentiation.m` — Plots task-space and joint-space kinematics via numerical differentiation.

## Usage
1. Open MATLAB and navigate to this directory.
2. Adjust simulation parameters in `main.m` if needed (`safeditance`, `detection_distance`, `typeIdx`).
3. Run:
   ```matlab
   main
   ```
