# Frenet Trajectory Planner: Technical Documentation

This document provides a comprehensive overview of the Frenet Trajectory Planner, covering theoretical foundations, mathematical implementations, and system architecture.

---

## Table of Contents
1. [The Frenet Coordinate System](#1-the-frenet-coordinate-system)
2. [Polynomial Trajectory Generation](#2-polynomial-trajectory-generation)
3. [Collision Detection & Safety](#3-collision-detection-safety)
4. [Multi-Objective Cost Optimization](#4-multi-objective-cost-optimization)
5. [Particle Swarm Optimization (PSO)](#5-particle-swarm-optimization-pso)
6. [System Architecture](#6-system-architecture)
7. [Autonomous Stack Integration](#7-autonomous-stack-integration)

---

## 1. The Frenet Coordinate System

The Frenet coordinate system ($s, d$) is a road-aligned reference frame that simplifies the planning problem by decoupling longitudinal and lateral motion.

### 1.1 Definition
- **$s$ (Longitudinal)**: Distance along the reference path (arc length).
- **$d$ (Lateral)**: Perpendicular offset from the reference path.

### 1.2 Transformation
The transformation between Frenet ($s, d$) and Cartesian ($x, y$) coordinates is essential for interacting with the environment.
Given a reference path $R(s)$, the Cartesian position $P(s, d)$ is:
$$P(s, d) = R(s) + d \cdot \vec{n}(s)$$
where $\vec{n}(s)$ is the unit normal vector to the path at $s$.

---

## 2. Polynomial Trajectory Generation

The planner generates smooth trajectories by solving for jerk-minimizing polynomials.

### 2.1 Lateral Planning (Quintic Polynomials)
A 5th-degree polynomial satisfies boundary conditions for position, velocity, and acceleration:
$$d(t) = a_0 + a_1t + a_2t^2 + a_3t^3 + a_4t^4 + a_5t^5$$

### 2.2 Longitudinal Planning (Quartic Polynomials)
For velocity tracking, a 4th-degree polynomial is used as the terminal position is often flexible:
$$s(t) = a_0 + a_1t + a_2t^2 + a_3t^3 + a_4t^4$$

### 2.3 Implementation Flow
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

---

## 3. Collision Detection & Safety

### 3.1 Separating Axis Theorem (SAT)
We use **Oriented Bounding Boxes (OBB)** for precise collision checking. SAT determines if two convex polygons overlap by projecting them onto potential separating axes.

### 3.2 Dynamic Safety Margins
The "collision box" expands with velocity to account for reaction time:
$$L_{eff} = L_{base} + V \cdot T_{reaction}$$

---

## 4. Multi-Objective Cost Optimization

The "Optimal" trajectory minimizes a weighted cost function $J$:
$$J = w_j \cdot J_{jerk} + w_t \cdot T + w_d \cdot D^2 + w_v \cdot V_{err}^2 + w_a \cdot A_{terminal}$$

| Weight | Description |
|--------|-------------|
| $w_j$  | Smoothness (Jerk) |
| $w_t$  | Efficiency (Time) |
| $w_d$  | Precision (Lane Centering) |
| $w_v$  | Consistency (Speed Tracking) |

---

## 5. Particle Swarm Optimization (PSO)

PSO is an alternative continuous search method that optimizes terminal states $[d_{target}, v_{target}, T]$ without the constraints of a discrete grid.

### 5.1 Motivation
Grid search resolution is limited. PSO explores the parameter space continuously, often finding smoother or more efficient solutions in complex scenarios.

---

## 6. System Architecture

The project follows a modular, decoupled architecture.

```mermaid
classDiagram
    class Simulator {
        +run(steps)
        -state
        -obstacles
    }
    class FrenetPlanner {
        +plan(state, obstacles)
        -generate_paths()
        -is_valid()
    }
    Simulator *-- FrenetPlanner
    FrenetPlanner --> SATEngine : uses
```

---

## 7. Autonomous Stack Integration

In a production stack, the Frenet Planner acts as the **Local Planner**.

### 7.1 Integration Flow
```mermaid
graph TD
    A[Perception & Localization] --> B[Behavior Planner]
    B --> C{Frenet Local Planner}
    C --> D[Low-Level Controller]
    D --> E[Vehicle Actuators]
```

### 7.2 Sensor Requirements
- **GNSS/IMU**: Localization & Heading
- **LiDAR/Radar**: Obstacle Detection & Tracking
- **HD Maps**: Reference centerlines
