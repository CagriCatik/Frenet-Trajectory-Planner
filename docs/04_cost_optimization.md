# Multi-Objective Cost Optimization

The "Optimal" trajectory is selected by minimizing a weighted multi-objective cost function.

## 1. Cost Components
The total cost $J$ for a trajectory is calculated as:
$$J = w_j \cdot J_{jerk} + w_t \cdot T + w_d \cdot D^2 + w_v \cdot V_{err}^2 + w_a \cdot A_{terminal}$$

### Component Explanations:
- **Jerk ($J_{jerk}$)**: Integrated square of jerk. Minimizing this ensures passenger comfort and smoothness.
- **Time ($T$)**: Encourages reaching the goal state efficiently.
- **Lateral Offset ($D^2$)**: Penalizes deviation from the lane center.
- **Velocity Error ($V_{err}^2$)**: Penalizes deviation from the target speed.
- **Terminal Acceleration ($A_{terminal}$)**: Discourages ending a trajectory with high acceleration, which might lead to instability in the next planning cycle.

## 2. Parameter Tuning
These weights are defined in `config.yaml` (or `config.py`) and allow for tuning the vehicle's personality (e.g., aggressive vs. conservative).

| Parameter | Weight Key | Description |
|-----------|------------|-------------|
| $w_j$     | `k_j`      | Smoothness weight |
| $w_t$     | `k_t`      | Efficiency weight |
| $w_d$     | `k_d`      | Precision weight |
| $w_v$     | `k_v`      | Consistency weight |
