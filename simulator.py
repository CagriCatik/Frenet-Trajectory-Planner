import logging
import time
import math
import config
from planner import FrenetPlanner
from math_utils import SineReferencePath

# Configure logging based on YAML setting
logging.basicConfig(
    level=getattr(logging, config.LOG_LEVEL, logging.INFO),
    format='%(asctime)s [%(levelname)s] [%(name)s] %(message)s',
    datefmt='%H:%M:%S'
)
logger = logging.getLogger("frenet_planner.simulator")

class Simulator:
    def __init__(self, initial_state, initial_obstacles):
        self.state = initial_state
        
        # Initialize a curved road
        self.ref_path = SineReferencePath(amplitude=8.0, wavelength=250.0)
        
        # Convert initial obstacles to a more flexible format
        self.obstacles = []
        for obs in initial_obstacles:
            self.obstacles.append({
                "s": obs["x"],  # Treat x as s
                "d": obs["y"],  # Treat y as d
                "v": obs["vx"], # Treat vx as v
            })
            
        self.planner = FrenetPlanner(ref_path=self.ref_path)
        
        self.history_x = []
        self.history_y = []
        self.selected_paths = []
        self.all_paths_per_frame = []
        self.valid_paths_per_frame = []
        self.obstacle_history = []
        self.obstacle_frenet_history = []

    def run(self, steps=80):
        logger.info(f"Starting simulation for {steps} steps on a CURVED road...")
        logger.info(f"Target Speed: {config.TARGET_SPEED} m/s, DT: {config.DT}s, Log Level: {config.LOG_LEVEL}")
        
        start_sim_time = time.time()
        
        for i in range(steps):
            step_start = time.time()
            
            best, all_paths, valid_paths = self.planner.plan(self.state, self.obstacles)
            
            step_end = time.time()
            elapsed = (step_end - step_start) * 1000 # ms

            self.all_paths_per_frame.append(all_paths)
            self.valid_paths_per_frame.append(valid_paths)

            if best is None:
                logger.error(f"Step {i:2d}: NO VALID TRAJECTORY FOUND!")
                break

            if i % 10 == 0:
                logger.info(f"Step {i:2d}/{steps}: s={self.state['s']:6.1f}, d={self.state['d']:5.2f}, v={self.state['s_d']:4.1f} | Planning: {elapsed:5.1f}ms | Valid: {len(valid_paths):3d}/{len(all_paths)}")

            self.selected_paths.append(best)
            self.history_x.append(best.x[0])
            self.history_y.append(best.y[0])

            # Store obstacle positions in Cartesian for visualization
            current_obs_cartesian = []
            current_obs_frenet = []
            for o in self.obstacles:
                ox, oy = self.ref_path.frenet_to_cartesian([o["s"]], [o["d"]])
                current_obs_cartesian.append((ox[0], oy[0]))
                current_obs_frenet.append({"s": o["s"], "d": o["d"], "v": o["v"]})
            self.obstacle_history.append(current_obs_cartesian)
            self.obstacle_frenet_history.append(current_obs_frenet)

            # Update ego state (move to the first point of the new trajectory)
            step = 1
            self.state = {
                "s": best.s[step],
                "s_d": best.s_d[step],
                "s_dd": best.s_dd[step],
                "d": best.d[step],
                "d_d": best.d_d[step],
                "d_dd": best.d_dd[step],
            }

            # Move obstacles along the road
            for obs in self.obstacles:
                obs["s"] += obs["v"] * config.DT
        
        total_elapsed = time.time() - start_sim_time
        logger.info(f"Simulation complete. Total time: {total_elapsed:.2f}s ({total_elapsed/steps*1000:.1f}ms/step average)")
        
        return (
            self.history_x, 
            self.history_y, 
            self.selected_paths, 
            self.all_paths_per_frame, 
            self.valid_paths_per_frame, 
            self.obstacle_history,
            self.obstacle_frenet_history
        )
