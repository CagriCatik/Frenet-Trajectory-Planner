import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import logging
import os
import math

# Project imports
from main import run_simulation, setup_simulation
from planner import FrenetPlanner
import config
from math_utils import estimate_yaw
from collision import rectangle_corners

# Configure logging
logging.basicConfig(level=logging.INFO, format='%(asctime)s [%(levelname)s] %(message)s')
logger = logging.getLogger("gif_exporter")

def plot_car(ax, x, y, yaw, length=4.5, width=2.0, body_color="#19a974", wheel_color="0.15", center_marker=True):
    c, s = math.cos(yaw), math.sin(yaw)
    # Body corners (relative to rear axle)
    box = np.array([
        [-config.BACKTOWHEEL, length - config.BACKTOWHEEL, length - config.BACKTOWHEEL, -config.BACKTOWHEEL],
        [width/2, width/2, -width/2, -width/2]
    ])
    rot = np.array([[c, -s], [s, c]])
    box_rot = rot @ box
    ax.fill(box_rot[0, :] + x, box_rot[1, :] + y, color=body_color, alpha=0.85, zorder=10, edgecolor="0.3", linewidth=0.5)
    
    if center_marker:
        ax.plot(x, y, "o", color="white", markersize=2, zorder=11)

def export_gif(output_file="simulation.gif", steps=60):
    logger.info(f"Starting simulation for {steps} steps (via main.py setup)...")
    
    # 1. Setup and Run Simulation using main.py logic
    sim = setup_simulation()
    results = sim.run(steps=steps)
    ref_path = sim.ref_path
    
    history_x, history_y, selected_paths, all_paths, valid_paths, obstacle_history, obstacle_frenet_history = results
    
    # 2. Setup Visualization
    logger.info("Setting up animation layout...")
    fig, axs = plt.subplots(
        2, 2, 
        figsize=(12, 8), 
        constrained_layout=True,
        gridspec_kw={"width_ratios": [1.4, 1.0], "height_ratios": [1.1, 1.0]}
    )
    
    ax_main = axs[0, 0]
    ax_frenet = axs[0, 1]
    ax_speed = axs[1, 0]
    ax_accel = axs[1, 1]
    
    vehicle_colors = ["#e53935", "#f57c00", "#3157d5"]
    LANE_WIDTH = config.LANE_WIDTH
    DT = config.DT
    total_time = (len(selected_paths) - 1) * DT

    def style_axis(ax, title, xlabel, ylabel):
        ax.set_title(title, fontsize=12, fontweight="bold", pad=8)
        ax.set_xlabel(xlabel, fontsize=9)
        ax.set_ylabel(ylabel, fontsize=9)
        ax.grid(True, alpha=0.25)
        ax.set_facecolor("#f9f9f9")
        for spine in ax.spines.values():
            spine.set_alpha(0.3)

    def draw_lanes(ax, s_start, s_end, ref_path):
        s_samples = np.arange(s_start - 30, s_end + 130, 2.0)
        
        # Road surface
        lx, ly = ref_path.frenet_to_cartesian(s_samples, [1.5 * LANE_WIDTH] * len(s_samples))
        rx, ry = ref_path.frenet_to_cartesian(s_samples, [-1.5 * LANE_WIDTH] * len(s_samples))
        road_x = np.concatenate([lx, rx[::-1]])
        road_y = np.concatenate([ly, ry[::-1]])
        ax.fill(road_x, road_y, color="#eef3f8", alpha=0.9, zorder=0)

        # Lane markings
        for d in [-LANE_WIDTH, 0.0, LANE_WIDTH]:
            mx, my = ref_path.frenet_to_cartesian(s_samples, [d] * len(s_samples))
            ax.plot(mx, my, linestyle=(0, (8, 8)), color="0.5", linewidth=1.1, alpha=0.6, zorder=1)
            
        # Boundaries
        ax.plot(lx, ly, color="0.35", linewidth=1.4, zorder=2)
        ax.plot(rx, ry, color="0.35", linewidth=1.4, zorder=2)

    def classify_paths(paths, valid, current_obs_frenet):
        valid_ids = {id(p) for p in valid}
        invalid, colliding = [], []
        
        # Instantiate planner for collision checking
        planner = FrenetPlanner(ref_path=ref_path)
        
        # Use the planner's internal logic to pre-calculate obstacle states for this frame
        max_t = 5.0
        t_steps = np.arange(0.0, max_t + config.DT, config.DT)
        precalc_obs = []
        for t_val in t_steps:
            obs_at_t = []
            for obs in current_obs_frenet:
                s_obs = obs["s"] + obs["v"] * t_val
                d_obs = obs["d"]
                ox_list, oy_list = ref_path.frenet_to_cartesian([s_obs], [d_obs])
                ox, oy = ox_list[0], oy_list[0]
                oyaw = ref_path.get_yaw(s_obs)
                ov = obs["v"]
                opoly = rectangle_corners(ox, oy, oyaw, config.OBS_LENGTH, config.OBS_WIDTH, rear_axle_reference=False)
                obs_at_t.append((ox, oy, ov, oyaw, opoly))
            precalc_obs.append(obs_at_t)

        for p in paths:
            if id(p) in valid_ids: continue
            if planner.path_has_collision(p, None, precalc_obs):
                colliding.append(p)
            else:
                invalid.append(p)
        return invalid, colliding

    def update(frame):
        [ax.clear() for ax in axs.flatten()]
        
        best = selected_paths[frame]
        ego_s = best.s[0]
        ego_x, ego_y = history_x[frame], history_y[frame]
        
        # Main View
        draw_lanes(ax_main, ego_s, ego_s, ref_path)
        
        # Draw background paths
        invalid, colliding = classify_paths(all_paths[frame], valid_paths[frame], obstacle_frenet_history[frame])
        for p in invalid[::12]:
            ax_main.plot(p.x, p.y, color="0.65", linestyle="--", linewidth=0.7, alpha=0.3)
        for p in colliding[::6]:
            ax_main.plot(p.x, p.y, color="#ff3b28", linestyle="--", linewidth=0.8, alpha=0.5)
        for p in valid_paths[frame][::5]:
            ax_main.plot(p.x, p.y, color="#2f65ff", linewidth=0.8, alpha=0.25)
            
        ax_main.plot(best.x, best.y, color="#19a974", linewidth=3.5, solid_capstyle="round")
        
        ego_yaw = estimate_yaw(best.x, best.y, 1)
        plot_car(ax_main, ego_x, ego_y, ego_yaw)
        
        for idx, (ox, oy) in enumerate(obstacle_history[frame]):
            obs_f = obstacle_frenet_history[frame][idx]
            obs_yaw = ref_path.get_yaw(obs_f["s"])
            plot_car(ax_main, ox, oy, obs_yaw, body_color=vehicle_colors[idx % len(vehicle_colors)], center_marker=False)
            
        style_axis(ax_main, "Highway Scene Visualization", "x [m]", "y [m]")
        # Dynamic limits for curved road
        ax_main.set_xlim(ego_x - 15, ego_x + 95)
        ax_main.set_ylim(ego_y - 25, ego_y + 25)
        ax_main.set_aspect("equal", adjustable="box")

        # HUD Text
        info_text = f"Time: {frame*DT:.1f}s\nSpeed: {best.s_d[1]:.1f}m/s\nValid Paths: {len(valid_paths[frame])}"
        ax_main.text(0.02, 0.96, info_text, transform=ax_main.transAxes, va="top", fontsize=9,
                     bbox=dict(facecolor="white", alpha=0.8, edgecolor="0.7", boxstyle="round,pad=0.3"))

        # Frenet View
        for lane in [-LANE_WIDTH, 0.0, LANE_WIDTH]:
            ax_frenet.axhline(lane, color="0.6", linestyle=":", linewidth=1)
        
        for p in valid_paths[frame][::5]:
            ax_frenet.plot(np.array(p.s) - ego_x, p.d, color="#2f65ff", linewidth=0.8, alpha=0.2)
            
        ax_frenet.plot(np.array(best.s) - ego_x, best.d, color="#19a974", linewidth=2.5)
        ax_frenet.scatter(0, ego_y, s=50, color="#19a974", zorder=15, edgecolor="white")
        
        for idx, (ox, oy) in enumerate(obstacle_history[frame]):
            ax_frenet.scatter(ox - ego_x, oy, s=40, color=vehicle_colors[idx % len(vehicle_colors)], zorder=14)
        
        style_axis(ax_frenet, "Frenet Space (s-d)", "rel s [m]", "d [m]")
        ax_frenet.set_xlim(-5, 100)
        ax_frenet.set_ylim(-6, 6)

        # Profiles
        ax_speed.plot(best.t, best.s_d, color="#19a974", linewidth=2.5)
        ax_speed.axhline(config.TARGET_SPEED, color="0.3", linestyle="--", alpha=0.5, label="Target")
        style_axis(ax_speed, "Velocity Profile", "prediction time [s]", "speed [m/s]")
        ax_speed.set_ylim(0, 25)
        ax_speed.legend(loc="upper right", fontsize=8)

        best_acc = [np.hypot(sd, dd) * np.sign(sd) for sd, dd in zip(best.s_dd, best.d_dd)]
        ax_accel.plot(best.t, best_acc, color="#19a974", linewidth=2.5)
        ax_accel.axhline(config.MAX_ACCEL, color="red", linestyle=":", alpha=0.4, label="Limit")
        style_axis(ax_accel, "Acceleration Profile", "prediction time [s]", "accel [m/s²]")
        ax_accel.set_ylim(-MAX_ACCEL * 1.2, MAX_ACCEL * 1.2)
        ax_accel.legend(loc="upper right", fontsize=8)

    MAX_ACCEL = config.MAX_ACCEL
    logger.info("Generating animation...")
    ani = FuncAnimation(fig, update, frames=len(selected_paths), interval=100)
    
    logger.info(f"Saving GIF to {output_file} (using PillowWriter, this may take a moment)...")
    writer = PillowWriter(fps=10)
    ani.save(output_file, writer=writer)
    logger.info("Export complete!")

if __name__ == "__main__":
    # Use the step count from config for consistency
    export_gif("simulation.gif", steps=config.SIM_STEPS)
