<div align="center">

# Frenet: Optimal Trajectory Planner

<p>
  <img alt="Python" src="https://img.shields.io/badge/Python-3.10%2B-blue">
  <img alt="License" src="https://img.shields.io/badge/License-MIT-green">
  <img alt="Platform" src="https://img.shields.io/badge/Platform-Linux%20%7C%20macOS-lightgrey">
  <img alt="UI" src="https://img.shields.io/badge/UI-PyQt5-orange">
  <img alt="Planner" src="https://img.shields.io/badge/Planner-Frenet%20Optimal%20Trajectory-purple">
</p>

<p>
  <img src="simulation.gif" alt="Simulation Demo" width="50%">
</p>

</div>

A high-fidelity, modular implementation of the **Frenet Optimal Trajectory** planner for autonomous driving. This project refactors a monolithic planning prototype into a professional software architecture focusing on separation of concerns and scalability.

## Key Features
- **Road-Aligned Planning**: Decoupled longitudinal and lateral control in the Frenet frame.
- **Dynamic Optimization**: Sampling-based search with a multi-objective cost function.
- **Advanced Solvers**: Supports both discrete grid search and **Particle Swarm Optimization (PSO)**.
- **Collision Safety**: OBB-based collision detection using the Separating Axis Theorem (SAT).
- **High-Fidelity UI**: Real-time PyQt5 dashboard and high-quality GIF exporter.

## Project Architecture

The project is structured into modular components:

- **`config.py`**: Centralized parameter management via YAML.
- **`math_utils.py`**: Polynomial solvers and geometry helpers.
- **`collision.py`**: SAT-based oriented bounding box detection.
- **`planner.py`**: Core planning engine (`FrenetPlanner`).
- **`simulator.py`**: Simulation loop and state management.
- **`visualization_qt.py`**: Real-time PyQt5 dashboard.
- **`main.py`**: System entry point.

## Documentation

For a comprehensive understanding of the project, please refer to the **[documentation](docs/index.md)**.

### Detailed Topics:
1. [Frenet Coordinate System](docs/01_frenet_coordinate_system.md)
2. [Polynomial Trajectory Generation](docs/02_polynomial_generation.md)
3. [Collision Detection & Safety](docs/03_collision_detection.md)
4. [Cost Optimization](docs/04_cost_optimization.md)
5. [PSO Optimization](docs/05_pso_optimization.md)
6. [System Architecture](docs/06_architecture.md)
7. [Integration Guide](docs/07_integration_guide.md)

## Installation

### 1. Clone the repository
```bash
git clone https://github.com/CagriCatik/Frenet-Trajectory-Planner.git
cd Frenet-Trajectory-Planner
```

### 2. Set up a Virtual Environment (Recommended)
```bash
python3 -m venv venv
source venv/bin/activate
```

### 3. Install Dependencies
```bash
pip install -r requirements.txt
```

## How to Run

To launch the simulation and visualization:

```bash
python3 main.py
```
## Core Concepts

### 1. Polynomial Sampling
The planner generates candidates using **Quintic** and **Quartic** polynomials to ensure smooth (jerk-minimal) transitions.

### 2. Collision Safety
Safety is ensured via **Dynamic Margins** and **Oriented Bounding Boxes (OBB)** using the **Separating Axis Theorem (SAT)**.

```mermaid
graph TD
    subgraph Validation
    V1[Speed Limit]
    V2[Accel Limit]
    V3[Collision SAT]
    end
    P[Candidate Path] --> V1
    V1 --> V2
    V2 --> V3
    V3 --> OK[Valid Path]
```
