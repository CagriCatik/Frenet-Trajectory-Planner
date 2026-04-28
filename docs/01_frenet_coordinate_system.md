# Frenet Coordinate System

The Frenet coordinate system ($s, d$) is a road-aligned reference frame that simplifies the planning problem by decoupling longitudinal and lateral motion.

## 1. Definition
- **$s$ (Longitudinal)**: Distance along the reference path (arc length).
- **$d$ (Lateral)**: Perpendicular offset from the reference path.

## 2. Transformation
The transformation between Frenet ($s, d$) and Cartesian ($x, y$) coordinates is essential for interacting with the environment and checking collisions.

### Frenet to Cartesian
Given a reference path $R(s)$, the Cartesian position $P(s, d)$ is:
$$P(s, d) = R(s) + d \cdot \vec{n}(s)$$
where $\vec{n}(s)$ is the unit normal vector to the path at $s$.

### State Representation
In this planner, the state is represented as:
- Longitudinal: $[s, \dot{s}, \ddot{s}]$
- Lateral: $[d, \dot{d}, \ddot{d}]$

## 3. Advantages
- **Decoupling**: Longitudinal speed control and lateral lane keeping can be optimized separately.
- **Road Alignment**: Planning relative to lane centers and boundaries becomes straightforward.
- **Curved Roads**: Handles complex road geometries by mapping them to a straight $s$-axis.
