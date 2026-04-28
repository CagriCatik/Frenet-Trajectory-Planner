# Collision Detection & Safety

Safety is maintained through rigorous geometric checks and dynamic safety margins.

## 1. Separating Axis Theorem (SAT)
Instead of simple circular proxies, this planner uses **Oriented Bounding Boxes (OBB)**. Collision between two OBBs is detected using SAT:
- If there exists an axis on which the projections of two convex shapes do not overlap, then the shapes are not colliding.
- For rectangles, we only need to check the 4 axes perpendicular to their edges.

## 2. Dynamic Safety Margins
To account for uncertainty and reaction time at high speeds, the vehicle's "collision box" is expanded dynamically:
$$L_{eff} = L_{base} + V \cdot T_{reaction}$$
where:
- $L_{base}$: Static vehicle length.
- $V$: Current velocity.
- $T_{reaction}$: Conservative reaction time (e.g., 0.8s).

## 3. Longitudinal Gap Check
A specialized check for following distance ensures that the ego vehicle maintains a safe gap to the obstacle in front, based on comfortable braking deceleration.

```mermaid
sequenceDiagram
    participant P as Planner
    participant C as Collision Engine
    participant O as Obstacles
    P->>C: Check Path Collision
    loop Every Time Step
        C->>C: Calculate Dynamic Margin
        C->>O: Get Predicted Obstacle Box
        C->>C: Run SAT Overlap Check
        alt Collision Detected
            C-->>P: Invalid Path
        end
    end
    C-->>P: Valid Path
```
