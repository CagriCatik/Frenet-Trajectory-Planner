import sys
import os
import logging

# Add the parent directory to sys.path so we can import 'frenet_planner' as a package
# This allows 'from frenet_planner.xxx import yyy' to work and supports relative imports
current_dir = os.path.dirname(os.path.abspath(__file__))
parent_dir = os.path.dirname(current_dir)
if parent_dir not in sys.path:
    sys.path.append(parent_dir)

from simulator import Simulator
import config

def setup_simulation():
    """Initializes the simulator with default states and obstacles."""
    initial_state = {
        "s": 0.0,
        "s_d": 12.0,
        "s_dd": 0.0,
        "d": 0.0,
        "d_d": 0.0,
        "d_dd": 0.0,
    }
    initial_obstacles = config.INITIAL_OBSTACLES
    return Simulator(initial_state, initial_obstacles)

def run_simulation(steps=None):
    """Runs the simulation and returns the results."""
    sim = setup_simulation()
    if steps is None:
        steps = config.SIM_STEPS
    return sim.run(steps=steps)

def main():
    # Configure logging
    logging.basicConfig(level=logging.INFO, format='%(asctime)s [%(levelname)s] [%(name)s] %(message)s', datefmt='%H:%M:%S')
    logging.info("Initializing DriveSim Frenet Planner...")

    # Run Simulation
    results = run_simulation()
    
    # Launch Dashboard
    logging.info("Launching High-Fidelity Frenet Dashboard...")
    from visualization_qt import start_visualization
    start_visualization(results)

if __name__ == "__main__":
    main()
