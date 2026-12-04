# Dynamic Obstacle Avoidance for PUMA 560 Manipulator

## Core Idea
This code is used to expect the easiest path to avoid static obstacles relative to the distance.

The simulation plans a smooth initial task-space trajectory for a 6-DOF PUMA 560 robotic manipulator from a start point to an end point and dynamically replans the path whenever an obstacle is detected.

## How It Works
1. **Initial Trajectory**: Generates a smooth quintic polynomial trajectory (`quinticpolytraj`) between `startPoint` and `endPoint` in task space.
2. **Inverse Kinematics & Collision Monitoring**: At each time step, solves IK for `link7` and checks for collisions against the virtual detection sphere first, then the actual obstacle.
3. **Dynamic Detour Generation**: When a collision is detected, `calculateDynamicTargetPosition` computes a horizontal vector perpendicular to the obstacle-to-`link7` direction, extends it by `safeditance`, and selects the side furthest from the robot's contact point.
4. **Spline Replanning**: `recomputeTrajectory` builds a smooth spline through the current position, detour target, and `endPoint` using the boundary condition selected in `main.m` (`clamped`, `second`, `periodic`, `variational`, or `not-a-knot`).
5. **Visualization & Analysis**: Animates the PUMA 560 in 3D and plots task-space and joint-space positions, velocities, accelerations, and jerks.

## Obstacle Avoidance Methodology
1. **Early Detection**: A larger virtual safety sphere surrounds the real obstacle to detect an approaching collision before contact occurs.
2. **Direction Vector**: At the moment of detection, a vector $\vec{X}$ is formed from the obstacle center $P_o$ to the end-effector $P_e$:
   $$\vec{X} = P_e - P_o$$
3. **Horizontal Perpendicular Detour**: A unit vector $\hat{u}_{\perp}$ perpendicular to $\vec{X}$ is computed in the horizontal plane ($\hat{u}_{\perp} = \frac{\vec{X} \times \hat{z}}{\|\vec{X} \times \hat{z}\|}$). Two candidate detour points are placed at a safe distance $d_s$ from the obstacle center:
   $$P_1 = P_o + d_s \hat{u}_{\perp}, \quad P_2 = P_o - d_s \hat{u}_{\perp}$$
   The candidate furthest from the robot's contact point $P_c$ is chosen as the detour target $P_t$:
   $$P_t = \arg\max_{P \in \{P_1, P_2\}} \|P - P_c\|$$
4. **Smooth Replanning**: A cubic spline is fitted through the current position, the detour target $P_t$, and the final goal, generating continuous position, velocity, and acceleration profiles around the obstacle.

## Usage
1. Open MATLAB and navigate to this directory.
2. Adjust simulation parameters in `main.m` if needed (`safeditance`, `detection_distance`, `typeIdx`).
3. Run:
   ```matlab
   main
   ```
