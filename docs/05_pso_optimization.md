# Particle Swarm Optimization (PSO)

Particle Swarm Optimization is an alternative to the standard grid-based sampling method for finding the optimal trajectory.

## 1. Motivation
While grid search is robust and ensures we check a wide variety of states, it is limited by the resolution of the grid. PSO allows for a continuous search in the parameter space $[d_{target}, v_{target}, T]$, potentially finding more refined solutions.

## 2. Implementation
The PSO optimizer is implemented in `pso_optimizer.py` and integrated into `planner.py`.

### Search Space
- **$d_{target}$**: $[-LANE\_WIDTH, LANE\_WIDTH]$
- **$v_{target}$**: $[TARGET\_SPEED - 5.0, TARGET\_SPEED + 5.0]$
- **$T$**: $[2.0, 5.0]$

### Objective Function
The PSO objective function is the same as the cost function used in grid search. However, if a particle represents an invalid trajectory (collision or kinematic violation), it is assigned a high penalty cost.

## 3. Configuration
To enable PSO, set the following in `config.yaml`:

```yaml
simulation:
  use_pso: true
```

## 4. Comparison

| Feature | Grid Search | PSO |
|---------|-------------|-----|
| Search Space | Discrete | Continuous |
| Computational Cost | Predictable | Variable (based on iterations) |
| Resolution | Fixed by step size | High (gradient-free optimization) |
| Safety | Guaranteed via sampling | Penalty-based |
