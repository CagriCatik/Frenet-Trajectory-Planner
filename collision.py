import numpy as np
import math
import config

def rectangle_corners(x, y, yaw, length, width, rear_axle_reference=True):
    # Pre-calculate sine and cosine
    c = math.cos(yaw)
    s = math.sin(yaw)
    
    if rear_axle_reference:
        # Optimization: Manual rotation matrix application to avoid np.dot for small arrays
        # Local corners: [-BACKTOWHEEL, length - BACKTOWHEEL, length - BACKTOWHEEL, -BACKTOWHEEL]
        #                [width / 2.0, width / 2.0, -width / 2.0, -width / 2.0]
        x_offs = [-config.BACKTOWHEEL, length - config.BACKTOWHEEL, length - config.BACKTOWHEEL, -config.BACKTOWHEEL]
        y_offs = [width / 2.0, width / 2.0, -width / 2.0, -width / 2.0]
    else:
        half_l = length / 2.0
        half_w = width / 2.0
        x_offs = [-half_l, half_l, half_l, -half_l]
        y_offs = [half_w, half_w, -half_w, -half_w]

    corners = []
    for dx, dy in zip(x_offs, y_offs):
        # Rotation: x' = x*cos - y*sin, y' = x*sin + y*cos
        tx = dx * c - dy * s + x
        ty = dx * s + dy * c + y
        corners.append([tx, ty])
    
    return np.array(corners)


def project_polygon(axis, polygon):
    # Manual projection to avoid np.dot if possible, but polygon @ axis is already fast
    dots = polygon @ axis
    return np.min(dots), np.max(dots)


def fast_distance_check(x1, y1, x2, y2, margin):
    # Quick squared distance check to avoid sqrt
    return (x1 - x2)**2 + (y1 - y2)**2 < margin**2


def oriented_rectangles_overlap(poly_a, poly_b):
    # Separating Axis Theorem for two convex rectangles.
    # We check 4 axes (2 from each rectangle)
    for poly in (poly_a, poly_b):
        # Only need to check two perpendicular edges for a rectangle
        for i in range(2):
            edge = poly[i+1] - poly[i]
            axis = np.array([-edge[1], edge[0]])
            norm_sq = axis[0]**2 + axis[1]**2
            if norm_sq < 1e-18:
                continue
            axis = axis / math.sqrt(norm_sq)
            min_a, max_a = project_polygon(axis, poly_a)
            min_b, max_b = project_polygon(axis, poly_b)
            if max_a < min_b or max_b < min_a:
                return False
    return True


def dynamic_safety_margin(ego_speed, t):
    long_margin = config.SAFETY_LONGITUDINAL_BASE + config.REACTION_TIME * max(ego_speed, 0.0) + config.SAFETY_TIME_GAIN * t * max(ego_speed, 0.0)
    lat_margin = config.SAFETY_LATERAL_BASE + 0.10 * max(ego_speed, 0.0)
    return long_margin, lat_margin


def required_braking_distance(v_ego, v_obs):
    relative_speed = max(v_ego - v_obs, 0.0)
    return v_ego * config.REACTION_TIME + relative_speed * relative_speed / (2.0 * config.MAX_DECEL_COMFORT)


def longitudinal_gap_safe(ego_x, ego_y, ego_v, obs_x, obs_y, obs_v):
    same_lane = abs(ego_y - obs_y) < 0.65 * config.LANE_WIDTH
    ahead = obs_x > ego_x
    if not (same_lane and ahead):
        return True
    gap = obs_x - ego_x - 0.5 * (config.EGO_LENGTH + config.OBS_LENGTH)
    return gap > required_braking_distance(ego_v, obs_v)
