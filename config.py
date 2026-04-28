import yaml
import os

# Get the directory of the current file
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(BASE_DIR, "config.yaml")

def load_config():
    if os.path.exists(CONFIG_PATH):
        with open(CONFIG_PATH, "r") as f:
            return yaml.safe_load(f)
    return {}

_c = load_config()

# Simulation parameters
DT = _c.get("simulation", {}).get("dt", 0.2)
TARGET_SPEED = _c.get("simulation", {}).get("target_speed", 15.0)
LANE_WIDTH = _c.get("simulation", {}).get("lane_width", 3.5)
SIM_STEPS = _c.get("simulation", {}).get("steps", 80)
LOG_LEVEL = _c.get("simulation", {}).get("log_level", "INFO").upper()
USE_PSO = _c.get("simulation", {}).get("use_pso", False)

# Vehicle constraints
MAX_SPEED = _c.get("vehicle", {}).get("constraints", {}).get("max_speed", 30.0)
MAX_ACCEL = _c.get("vehicle", {}).get("constraints", {}).get("max_accel", 6.0)
MAX_DECEL_COMFORT = _c.get("vehicle", {}).get("constraints", {}).get("max_decel_comfort", 3.0)
MAX_DECEL_EMERGENCY = _c.get("vehicle", {}).get("constraints", {}).get("max_decel_emergency", 7.0)

# Vehicle dimensions
LENGTH = _c.get("vehicle", {}).get("dimensions", {}).get("length", 4.5)
WIDTH = _c.get("vehicle", {}).get("dimensions", {}).get("width", 2.0)
BACKTOWHEEL = _c.get("vehicle", {}).get("dimensions", {}).get("back_to_wheel", 1.0)
WB = _c.get("vehicle", {}).get("dimensions", {}).get("wheel_base", 2.7)
TREAD = _c.get("vehicle", {}).get("dimensions", {}).get("tread", 0.7)
WHEEL_LEN = _c.get("vehicle", {}).get("dimensions", {}).get("wheel_length", 0.45)
WHEEL_WIDTH = _c.get("vehicle", {}).get("dimensions", {}).get("wheel_width", 0.18)

EGO_LENGTH = LENGTH
EGO_WIDTH = WIDTH
OBS_LENGTH = _c.get("obstacles", {}).get("dimensions", {}).get("length", 4.7)
OBS_WIDTH = _c.get("obstacles", {}).get("dimensions", {}).get("width", 2.1)

# Safety parameters
SAFETY_LONGITUDINAL_BASE = _c.get("safety", {}).get("longitudinal_base", 3.0)
SAFETY_LATERAL_BASE = _c.get("safety", {}).get("lateral_base", 0.7)
SAFETY_TIME_GAIN = _c.get("safety", {}).get("time_gain", 0.35)
REACTION_TIME = _c.get("safety", {}).get("reaction_time", 0.8)
TIME_TO_COLLISION_LIMIT = _c.get("safety", {}).get("ttc_limit", 2.0)

# Visualization parameters
ANIMATION_INTERVAL = _c.get("visualization", {}).get("animation_interval", 120)
# print(f"DEBUG: USE_QT set to {USE_QT}")

# Obstacles
INITIAL_OBSTACLES = _c.get("obstacles", {}).get("initial", [
    {"x": 35.0, "y": 0.0, "vx": 7.0, "vy": 0.0},
    {"x": 55.0, "y": 3.5, "vx": 10.0, "vy": 0.0},
    {"x": 85.0, "y": -3.5, "vx": 9.0, "vy": 0.0},
])
