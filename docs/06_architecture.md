# System Architecture

The project follows a modular, decoupled architecture to ensure testability and scalability.

## 1. Class Diagram
The core components and their relationships are visualized below:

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
    class QuinticPolynomial {
        +calc(t)
        +calc_d(t)
    }
    class QuarticPolynomial {
        +calc(t)
    }
    class SATEngine {
        +oriented_rectangles_overlap()
    }

    Simulator *-- FrenetPlanner
    FrenetPlanner *-- QuinticPolynomial
    FrenetPlanner *-- QuarticPolynomial
    FrenetPlanner --> SATEngine : uses
```

## 2. Module Responsibilities
- **`main.py`**: Entry point, initializes the simulation loop and dashboard.
- **`simulator.py`**: Manages the ego-vehicle state and obstacle movement over time.
- **`planner.py`**: Handles the heavy lifting of path sampling and validation.
- **`math_utils.py`**: Pure mathematical functions (polynomials, coordinate transforms).
- **`collision.py`**: Geometry and safety algorithms.
- **`config.py`**: Loads parameters from `config.yaml` to centralize tuning.
- **`visualization_qt.py`**: High-performance PyQt5-based real-time dashboard.
