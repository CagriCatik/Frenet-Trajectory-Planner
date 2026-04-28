import numpy as np
import math
import logging
from dataclasses import dataclass
import config
from math_utils import QuinticPolynomial, QuarticPolynomial, estimate_yaw
from collision import (
    rectangle_corners, 
    oriented_rectangles_overlap, 
    dynamic_safety_margin, 
    longitudinal_gap_safe,
    fast_distance_check
)
from pso_optimizer import PSOOptimizer

# Use the logger from the package
logger = logging.getLogger("frenet_planner")

@dataclass
class FrenetPath:
    t: list
    s: list
    s_d: list
    s_dd: list
    s_ddd: list
    d: list
    d_d: list
    d_dd: list
    d_ddd: list
    x: list
    y: list
    cost: float

class FrenetPlanner:
    def __init__(self, ref_path=None):
        self.ref_path = ref_path
        self.lateral_targets = np.arange(-config.LANE_WIDTH, config.LANE_WIDTH + 0.01, 0.5)
        self.time_samples = np.arange(2.0, 5.1, 0.5)
        self.speed_samples = np.arange(config.TARGET_SPEED - 4.0, config.TARGET_SPEED + 4.1, 1.0)

    def generate_paths(self, state):
        paths = []
        for di in self.lateral_targets:
            for T in self.time_samples:
                lat = QuinticPolynomial(
                    state["d"], state["d_d"], state["d_dd"],
                    di, 0.0, 0.0, T
                )

                t_values = np.arange(0.0, T + config.DT, config.DT)
                d = [lat.calc(t) for t in t_values]
                d_d = [lat.calc_d(t) for t in t_values]
                d_dd = [lat.calc_dd(t) for t in t_values]
                d_ddd = [lat.calc_ddd(t) for t in t_values]
                Jd = sum(j*j for j in d_ddd)

                for tv in self.speed_samples:
                    lon = QuarticPolynomial(
                        state["s"], state["s_d"], state["s_dd"],
                        tv, 0.0, T
                    )

                    s = [lon.calc(t) for t in t_values]
                    s_d = [lon.calc_d(t) for t in t_values]
                    s_dd = [lon.calc_dd(t) for t in t_values]
                    s_ddd = [lon.calc_ddd(t) for t in t_values]
                    Js = sum(j*j for j in s_ddd)

                    if self.ref_path:
                        x, y = self.ref_path.frenet_to_cartesian(s, d)
                    else:
                        x = s
                        y = d

                    speed_error = (config.TARGET_SPEED - s_d[-1]) ** 2
                    lateral_error = d[-1] ** 2

                    lane_center_bias = 0.15 * abs(di)
                    terminal_accel_penalty = 0.5 * (s_dd[-1] ** 2 + d_dd[-1] ** 2)

                    cost = (
                        0.08 * Jd +
                        0.08 * Js +
                        0.10 * T +
                        1.00 * lateral_error +
                        1.00 * speed_error +
                        lane_center_bias +
                        terminal_accel_penalty
                    )

                    paths.append(FrenetPath(
                        t_values.tolist(), s, s_d, s_dd, s_ddd,
                        d, d_d, d_dd, d_ddd,
                        x, y, cost
                    ))
        return paths

    def calculate_path_from_params(self, di, tv, T, state):
        lat = QuinticPolynomial(
            state["d"], state["d_d"], state["d_dd"],
            di, 0.0, 0.0, T
        )

        t_values = np.arange(0.0, T + config.DT, config.DT)
        d = [lat.calc(t) for t in t_values]
        d_d = [lat.calc_d(t) for t in t_values]
        d_dd = [lat.calc_dd(t) for t in t_values]
        d_ddd = [lat.calc_ddd(t) for t in t_values]
        Jd = sum(j*j for j in d_ddd)

        lon = QuarticPolynomial(
            state["s"], state["s_d"], state["s_dd"],
            tv, 0.0, T
        )

        s = [lon.calc(t) for t in t_values]
        s_d = [lon.calc_d(t) for t in t_values]
        s_dd = [lon.calc_dd(t) for t in t_values]
        s_ddd = [lon.calc_ddd(t) for t in t_values]
        Js = sum(j*j for j in s_ddd)

        if self.ref_path:
            x, y = self.ref_path.frenet_to_cartesian(s, d)
        else:
            x = s
            y = d

        speed_error = (config.TARGET_SPEED - s_d[-1]) ** 2
        lateral_error = d[-1] ** 2

        lane_center_bias = 0.15 * abs(di)
        terminal_accel_penalty = 0.5 * (s_dd[-1] ** 2 + d_dd[-1] ** 2)

        cost = (
            0.08 * Jd +
            0.08 * Js +
            0.10 * T +
            1.00 * lateral_error +
            1.00 * speed_error +
            lane_center_bias +
            terminal_accel_penalty
        )

        return FrenetPath(
            t_values.tolist(), s, s_d, s_dd, s_ddd,
            d, d_d, d_dd, d_ddd,
            x, y, cost
        )

    def path_has_collision(self, path, obstacles, precalc_obs):
        for i, t in enumerate(path.t):
            ego_x = path.x[i]
            ego_y = path.y[i]
            ego_v = max(path.s_d[i], 0.0)
            
            long_margin, lat_margin = dynamic_safety_margin(ego_v, t)
            ego_max_radius = math.sqrt(((config.EGO_LENGTH + long_margin)/2)**2 + ((config.EGO_WIDTH + lat_margin)/2)**2)

            for obs_idx, obs_state in enumerate(precalc_obs[i]):
                ox, oy, ov, oyaw, opoly = obs_state
                
                obs_max_radius = 3.0 
                if not fast_distance_check(ego_x, ego_y, ox, oy, ego_max_radius + obs_max_radius):
                    continue

                if not longitudinal_gap_safe(ego_x, ego_y, ego_v, ox, oy, ov):
                    return True

                ego_yaw = estimate_yaw(path.x, path.y, i)
                ego_poly = rectangle_corners(
                    ego_x, ego_y, ego_yaw,
                    config.EGO_LENGTH + long_margin,
                    config.EGO_WIDTH + lat_margin,
                    rear_axle_reference=True,
                )

                if oriented_rectangles_overlap(ego_poly, opoly):
                    return True
        return False

    def is_valid(self, path, obstacles, precalc_obs, stats):
        if max(path.s_d) > config.MAX_SPEED:
            stats['speed_limit_violations'] += 1
            return False

        max_accel_sq = config.MAX_ACCEL**2
        for sdd, ddd in zip(path.s_dd, path.d_dd):
            if sdd**2 + ddd**2 > max_accel_sq:
                stats['accel_limit_violations'] += 1
                return False

        if self.path_has_collision(path, obstacles, precalc_obs):
            stats['collisions'] += 1
            return False

        return True

    def plan_pso(self, state, obstacles, precalc_obs, stats):
        bounds = [
            (-config.LANE_WIDTH, config.LANE_WIDTH), # di
            (config.TARGET_SPEED - 5.0, config.TARGET_SPEED + 5.0), # tv
            (2.0, 5.0) # T
        ]

        def objective(pos):
            di, tv, T = pos
            path = self.calculate_path_from_params(di, tv, T, state)
            
            # Check validity
            if not self.is_valid(path, obstacles, precalc_obs, {'speed_limit_violations': 0, 'accel_limit_violations': 0, 'collisions': 0}):
                return 1e6 + path.cost
            
            return path.cost

        optimizer = PSOOptimizer(objective, bounds, num_particles=15, max_iter=20)
        best_pos, best_cost = optimizer.optimize()
        
        if best_cost >= 1e6:
            return None
            
        best_path = self.calculate_path_from_params(best_pos[0], best_pos[1], best_pos[2], state)
        return best_path

    def plan(self, state, obstacles):
        paths = self.generate_paths(state)
        
        max_t = 5.1
        t_steps = np.arange(0.0, max_t + config.DT, config.DT)
        precalc_obs = []
        for t in t_steps:
            obs_at_t = []
            for obs in obstacles:
                # Predict obstacle motion along the reference path
                s_obs = obs["s"] + obs["v"] * t
                d_obs = obs["d"]
                
                if self.ref_path:
                    ox_list, oy_list = self.ref_path.frenet_to_cartesian([s_obs], [d_obs])
                    ox, oy = ox_list[0], oy_list[0]
                    oyaw = self.ref_path.get_yaw(s_obs)
                else:
                    ox = s_obs
                    oy = d_obs
                    oyaw = 0.0
                
                ov = obs["v"]
                opoly = rectangle_corners(ox, oy, oyaw, config.OBS_LENGTH, config.OBS_WIDTH, rear_axle_reference=False)
                obs_at_t.append((ox, oy, ov, oyaw, opoly))
            precalc_obs.append(obs_at_t)

        stats = {
            'speed_limit_violations': 0,
            'accel_limit_violations': 0,
            'collisions': 0
        }

        valid = [p for p in paths if self.is_valid(p, obstacles, precalc_obs, stats)]
        
        total = len(paths)
        valid_count = len(valid)
        
        # Optionally use PSO for refinement or as alternative
        if config.USE_PSO:
            logger.info("Starting PSO-based trajectory optimization...")
            pso_best = self.plan_pso(state, obstacles, precalc_obs, stats)
            if pso_best:
                logger.info(f"PSO found refined trajectory with cost: {pso_best.cost:.4f}")
                return pso_best, paths, valid
            else:
                logger.warning("PSO failed to find a valid trajectory, falling back to grid search.")

        if valid_count == 0:
            logger.warning(f"Planning failed! Total: {total}, Speed: {stats['speed_limit_violations']}, Accel: {stats['accel_limit_violations']}, Collision: {stats['collisions']}")
        else:
            logger.debug(f"Plan stats - Valid: {valid_count}/{total}, Collisions: {stats['collisions']}")

        if not valid:
            return None, paths, []
        best = min(valid, key=lambda p: p.cost)
        return best, paths, valid
