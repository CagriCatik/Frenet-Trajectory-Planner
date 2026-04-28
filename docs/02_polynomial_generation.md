# Polynomial Trajectory Generation

The planner uses optimal control theory to generate smooth trajectories by solving for jerk-minimizing polynomials.

## 1. Lateral Planning (Quintic Polynomials)
For lateral movement ($d$), we want to transition from a starting state $[d_0, \dot{d}_0, \ddot{d}_0]$ to a terminal state $[d_1, \dot{d}_1, \ddot{d}_1]$ over time $T$.
A quintic polynomial is used because it has 6 coefficients, allowing us to satisfy all 6 boundary conditions:
$$d(t) = a_0 + a_1t + a_2t^2 + a_3t^3 + a_4t^4 + a_5t^5$$

## 2. Longitudinal Planning (Quartic Polynomials)
For longitudinal movement ($s$), we typically target a specific velocity $\dot{s}_1$ while maintaining a starting position and acceleration. Since we don't necessarily care about the exact terminal position $s_1$, a quartic polynomial (5 boundary conditions) is sufficient:
$$s(t) = a_0 + a_1t + a_2t^2 + a_3t^3 + a_4t^4$$

## 3. Implementation
The solvers are implemented in `math_utils.py` and used by `planner.py` to sample a variety of terminal states:
- **Lateral Sampling**: Sampling terminal offsets $d_1$ (e.g., lane centers, lane changes).
- **Longitudinal Sampling**: Sampling terminal velocities $\dot{s}_1$ (e.g., target speed tracking).
- **Time Sampling**: Sampling durations $T$ (e.g., 2.0s to 5.0s).

```mermaid
graph TD
    A[Current State] --> B{Sampling}
    B --> C[Lateral Targets d_i]
    B --> D[Longitudinal Targets v_i]
    B --> E[Time Durations T_i]
    C --> F[Quintic Solver]
    D --> G[Quartic Solver]
    E --> F
    E --> G
    F --> H[Frenet Path Candidate]
    G --> H
```
