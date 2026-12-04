# Dynamic Obstacle Avoidance for PUMA 560 Manipulator

## Core Idea
This code is used to expect the easiest path to avoid static obstacles relative to the distance.

The simulation plans a smooth initial task-space trajectory for a 6-DOF PUMA 560 robotic manipulator from a start point to an end point and dynamically replans the path whenever an obstacle is detected.

## Obstacle Avoidance Methodology
1. **Two-Stage Proximity Detection**:
   - A larger virtual sphere (`imagnaryobstacle`, radius `detection_distance`) surrounds the real obstacle (`obstacle`).
   - During motion, the robot first checks collisions against the virtual sphere to detect an approaching obstacle early, before switching to check against the actual obstacle.

2. **Contact Extraction & Direction Vector**:
   - When a collision is detected on the monitored robot link, the closest contact point on the robot (`robotContactPoint`) is extracted from the collision witness points.
   - A direction vector $\vec{X}$ is formed from the center of the obstacle to the end-effector (`link7`):
     $$\vec{X} = P_{\text{link7}} - P_{\text{obstacle}}$$

3. **Horizontal Perpendicular Detour**:
   - To restrict the 3D perpendicular directions around $\vec{X}$ to a single plane, a unit vector $\hat{u}_{\perp}$ perpendicular to $\vec{X}$ is computed in the horizontal plane ($\vec{X} \times [0, 0, 1]$).
   - Two candidate detour points are generated from the obstacle center at distance `safeditance`:
     $$P_{\text{cand1}} = P_{\text{obstacle}} + d_{\text{safe}} \cdot \hat{u}_{\perp}, \quad P_{\text{cand2}} = P_{\text{obstacle}} - d_{\text{safe}} \cdot \hat{u}_{\perp}$$
   - The candidate **furthest from the robot** (`robotContactPoint`) is selected as the dynamic target position.

4. **Online Spline Replanning**:
   - The remaining trajectory is immediately updated with three waypoints: `[current position, dynamic target position, endPoint]`.
   - A smooth cubic spline (`csape`) is fitted through these waypoints using the boundary condition selected in `main.m` (`clamped`, `second`, `periodic`, `variational`, or `not-a-knot`), and its first and second derivatives provide continuous velocity and acceleration profiles.

## Usage
1. Open MATLAB and navigate to this directory.
2. Adjust simulation parameters in `main.m` if needed (`safeditance`, `detection_distance`, `typeIdx`).
3. Run:
   ```matlab
   main
   ```
