# Autonomous Stack Integration Guide: Frenet Planner

Integrating a Frenet Optimal Planner into a production autonomous vehicle stack requires a clear understanding of its data dependencies and where it fits in the modular pipeline.

---

## 1. Where does it fit?

In a standard autonomous stack, the Frenet Planner acts as the **Local Planner** (or Motion Planner). It sits between the **Behavior Layer** (which makes high-level decisions like "Change Lane") and the **Control Layer** (which executes the steering and throttle commands).

```mermaid
graph TD
    A[Perception & Localization] --> B[Behavior Planner]
    B --> C{Frenet Local Planner}
    C --> D[Low-Level Controller]
    D --> E[Vehicle Actuators]
```

---

## 2. Planner Inputs (The "Must-Haves")

To generate an optimal trajectory, the planner requires three categories of data:

### A. Localization Data (Ego State)
*   **Position**: Current $(x, y)$ coordinates.
*   **Orientation**: Heading angle ($\theta$).
*   **Dynamics**: Current velocity ($v$) and acceleration ($a$).
*   **Frenet State**: Current $(s, d)$ and their derivatives $(\dot{s}, \ddot{s}, \dot{d}, \ddot{d})$.

### B. Perception Data (World State)
*   **Obstacle List**: For every detected object:
    *   Bounding Box dimensions (Length, Width).
    *   Current Position $(x, y)$.
    *   Velocity Vector $(v_x, v_y)$.
    *   *Optional*: Predicted future trajectories.

### C. Map Data (Reference Path)
*   **Lane Centerline**: A high-resolution list of $(x, y)$ waypoints that define the "center" of the road.
*   **Transformation Logic**: Methods to project $(x, y)$ into $(s, d)$ based on this centerline.

---

## 3. Planner Outputs (The "Deliverables")

The planner provides the **Control Layer** with a target trajectory, which typically includes:

1.  **Waypoint List**: A series of $(x, y)$ points for the vehicle to follow.
2.  **Time Profile**: Timestamps ($t$) for when each waypoint should be reached.
3.  **Target States**: Velocity ($v_{ref}$), Acceleration ($a_{ref}$), and Curvature ($\kappa$) for every point to assist the controller's feed-forward logic.

---

## 4. Required Sensor Suite

To provide the inputs above, the following sensors are essential:

| Sensor Type | Purpose in Frenet Planning |
| :--- | :--- |
| **GNSS / RTK** | High-precision global positioning for localization. |
| **IMU** | Provides acceleration and angular rate (heading) data. |
| **LiDAR** | 3D object detection, precise distance to obstacles, and map matching. |
| **Radar** | Directly measures the relative velocity of obstacles (crucial for collision prediction). |
| **Cameras** | Lane detection (to verify/update map centerlines) and object classification. |
| **HD Maps** | Pre-recorded reference paths and lane geometry. |

---

## 5. Integration Workflow

1.  **Transform**: Convert current Ego state from Global to Frenet.
2.  **Predict**: Estimate where obstacles will be for the next 5 seconds.
3.  **Plan**: Run the `plan()` function to find the lowest-cost valid path.
4.  **Validate**: Perform a final sanity check (e.g., curvature limits).
5.  **Output**: Send the $(x, y, t)$ trajectory to a Controller (like a Pure Pursuit or MPC controller).
