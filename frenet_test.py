import math
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from dataclasses import dataclass
import logging

# Configure logging
logging.basicConfig(level=logging.INFO, format='%(asctime)s [%(levelname)s] %(message)s', datefmt='%H:%M:%S')
logger = logging.getLogger(__name__)


class QuinticPolynomial:
    def __init__(self, xs, vxs, axs, xe, vxe, axe, T):
        self.a0 = xs
        self.a1 = vxs
        self.a2 = axs / 2.0

        A = np.array([
            [T**3, T**4, T**5],
            [3*T**2, 4*T**3, 5*T**4],
            [6*T, 12*T**2, 20*T**3]
        ])
        b = np.array([
            xe - self.a0 - self.a1*T - self.a2*T**2,
            vxe - self.a1 - 2*self.a2*T,
            axe - 2*self.a2
        ])
        self.a3, self.a4, self.a5 = np.linalg.solve(A, b)

    def calc(self, t):
        return self.a0 + self.a1*t + self.a2*t**2 + self.a3*t**3 + self.a4*t**4 + self.a5*t**5

    def calc_d(self, t):
        return self.a1 + 2*self.a2*t + 3*self.a3*t**2 + 4*self.a4*t**3 + 5*self.a5*t**4

    def calc_dd(self, t):
        return 2*self.a2 + 6*self.a3*t + 12*self.a4*t**2 + 20*self.a5*t**3

    def calc_ddd(self, t):
        return 6*self.a3 + 24*self.a4*t + 60*self.a5*t**2


class QuarticPolynomial:
    def __init__(self, xs, vxs, axs, vxe, axe, T):
        self.a0 = xs
        self.a1 = vxs
        self.a2 = axs / 2.0

        A = np.array([
            [3*T**2, 4*T**3],
            [6*T, 12*T**2]
        ])
        b = np.array([
            vxe - self.a1 - 2*self.a2*T,
            axe - 2*self.a2
        ])
        self.a3, self.a4 = np.linalg.solve(A, b)

    def calc(self, t):
        return self.a0 + self.a1*t + self.a2*t**2 + self.a3*t**3 + self.a4*t**4

    def calc_d(self, t):
        return self.a1 + 2*self.a2*t + 3*self.a3*t**2 + 4*self.a4*t**3

    def calc_dd(self, t):
        return 2*self.a2 + 6*self.a3*t + 12*self.a4*t**2

    def calc_ddd(self, t):
        return 6*self.a3 + 24*self.a4*t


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


DT = 0.2
TARGET_SPEED = 15.0
LANE_WIDTH = 3.5
MAX_SPEED = 30.0
MAX_ACCEL = 6.0
ROBOT_RADIUS = 1.4
OBSTACLE_RADIUS = 1.5

# Vehicle and safety parameters.
# Collision checking below uses oriented rectangles, not circular proxies.
# These values are intentionally conservative for a planning prototype.
LENGTH = 4.5
WIDTH = 2.0
BACKTOWHEEL = 1.0
WB = 2.7
TREAD = 0.7
WHEEL_LEN = 0.45
WHEEL_WIDTH = 0.18

EGO_LENGTH = LENGTH
EGO_WIDTH = WIDTH
OBS_LENGTH = 4.7
OBS_WIDTH = 2.1
SAFETY_LONGITUDINAL_BASE = 3.0
SAFETY_LATERAL_BASE = 0.7
SAFETY_TIME_GAIN = 0.35
REACTION_TIME = 0.8
MAX_DECEL_COMFORT = 3.0
MAX_DECEL_EMERGENCY = 7.0
TIME_TO_COLLISION_LIMIT = 2.0


def transform_shape(local_shape, x, y, yaw):
    rot = np.array([
        [math.cos(yaw), -math.sin(yaw)],
        [math.sin(yaw), math.cos(yaw)],
    ])
    world = rot @ local_shape
    world[0, :] += x
    world[1, :] += y
    return world


def plot_car(ax, x, y, yaw, steer=0.0, body_color="#39ff14", wheel_color="black", center_marker=True):
    """Draw a simple rear-axle-referenced vehicle model.

    x, y are placed at the rear axle center, matching the common bicycle-model
    convention used by PythonRobotics-style examples.
    """
    outline = np.array([
        [-BACKTOWHEEL, LENGTH - BACKTOWHEEL, LENGTH - BACKTOWHEEL, -BACKTOWHEEL, -BACKTOWHEEL],
        [WIDTH / 2.0, WIDTH / 2.0, -WIDTH / 2.0, -WIDTH / 2.0, WIDTH / 2.0],
    ])

    fr_wheel = np.array([
        [WHEEL_LEN, -WHEEL_LEN, -WHEEL_LEN, WHEEL_LEN, WHEEL_LEN],
        [-WHEEL_WIDTH - TREAD, -WHEEL_WIDTH - TREAD, WHEEL_WIDTH - TREAD, WHEEL_WIDTH - TREAD, -WHEEL_WIDTH - TREAD],
    ])
    rr_wheel = fr_wheel.copy()
    fl_wheel = fr_wheel.copy()
    fl_wheel[1, :] *= -1.0
    rl_wheel = rr_wheel.copy()
    rl_wheel[1, :] *= -1.0

    rot_steer = np.array([
        [math.cos(steer), -math.sin(steer)],
        [math.sin(steer), math.cos(steer)],
    ])
    fr_wheel = rot_steer @ fr_wheel
    fl_wheel = rot_steer @ fl_wheel
    fr_wheel[0, :] += WB
    fl_wheel[0, :] += WB

    outline = transform_shape(outline, x, y, yaw)
    fr_wheel = transform_shape(fr_wheel, x, y, yaw)
    rr_wheel = transform_shape(rr_wheel, x, y, yaw)
    fl_wheel = transform_shape(fl_wheel, x, y, yaw)
    rl_wheel = transform_shape(rl_wheel, x, y, yaw)

    ax.plot(outline[0, :], outline[1, :], color=body_color, linewidth=2.5)
    ax.plot(fr_wheel[0, :], fr_wheel[1, :], color=wheel_color, linewidth=1.6)
    ax.plot(rr_wheel[0, :], rr_wheel[1, :], color=wheel_color, linewidth=1.6)
    ax.plot(fl_wheel[0, :], fl_wheel[1, :], color=wheel_color, linewidth=1.6)
    ax.plot(rl_wheel[0, :], rl_wheel[1, :], color=wheel_color, linewidth=1.6)

    # Heading arrow from rear axle toward vehicle front.
    ax.arrow(
        x,
        y,
        2.0 * math.cos(yaw),
        2.0 * math.sin(yaw),
        head_width=0.28,
        head_length=0.55,
        fc=body_color,
        ec=body_color,
        length_includes_head=True,
        linewidth=1.2,
    )

    if center_marker:
        ax.plot(x, y, marker="*", color=body_color, markersize=8)


def estimate_yaw(xs, ys, index):
    if len(xs) < 2:
        return 0.0
    if index <= 0:
        dx = xs[1] - xs[0]
        dy = ys[1] - ys[0]
    elif index >= len(xs):
        dx = xs[-1] - xs[-2]
        dy = ys[-1] - ys[-2]
    else:
        dx = xs[index] - xs[index - 1]
        dy = ys[index] - ys[index - 1]
    return math.atan2(dy, dx)


def generate_paths(state):
    logger.debug(f"Generating paths for state: s={state['s']:.1f}, d={state['d']:.1f}")
    paths = []
    lateral_targets = np.arange(-LANE_WIDTH, LANE_WIDTH + 0.01, 0.5)
    time_samples = np.arange(2.0, 5.1, 0.5)
    speed_samples = np.arange(TARGET_SPEED - 4.0, TARGET_SPEED + 4.1, 1.0)

    for di in lateral_targets:
        for T in time_samples:
            lat = QuinticPolynomial(
                state["d"], state["d_d"], state["d_dd"],
                di, 0.0, 0.0, T
            )

            t_values = list(np.arange(0.0, T + DT, DT))
            d = [lat.calc(t) for t in t_values]
            d_d = [lat.calc_d(t) for t in t_values]
            d_dd = [lat.calc_dd(t) for t in t_values]
            d_ddd = [lat.calc_ddd(t) for t in t_values]
            Jd = sum(j*j for j in d_ddd)

            for tv in speed_samples:
                lon = QuarticPolynomial(
                    state["s"], state["s_d"], state["s_dd"],
                    tv, 0.0, T
                )

                s = [lon.calc(t) for t in t_values]
                s_d = [lon.calc_d(t) for t in t_values]
                s_dd = [lon.calc_dd(t) for t in t_values]
                s_ddd = [lon.calc_ddd(t) for t in t_values]
                Js = sum(j*j for j in s_ddd)

                # Prototype assumption: straight road Frenet-to-Cartesian.
                x = s
                y = d

                speed_error = (TARGET_SPEED - s_d[-1]) ** 2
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
                    t_values, s, s_d, s_dd, s_ddd,
                    d, d_d, d_dd, d_ddd,
                    x, y, cost
                ))

    logger.info(f"Generated {len(paths)} candidate trajectories")
    return paths


def predict_obstacles(obstacles, horizon):
    predicted = []
    for obs in obstacles:
        ox = obs["x"] + obs["vx"] * horizon
        oy = obs["y"] + obs["vy"] * horizon
        predicted.append((ox, oy))
    return predicted


def rectangle_corners(x, y, yaw, length, width, rear_axle_reference=True):
    if rear_axle_reference:
        local = np.array([
            [-BACKTOWHEEL, length - BACKTOWHEEL, length - BACKTOWHEEL, -BACKTOWHEEL],
            [width / 2.0, width / 2.0, -width / 2.0, -width / 2.0],
        ])
    else:
        local = np.array([
            [-length / 2.0, length / 2.0, length / 2.0, -length / 2.0],
            [width / 2.0, width / 2.0, -width / 2.0, -width / 2.0],
        ])

    rot = np.array([
        [math.cos(yaw), -math.sin(yaw)],
        [math.sin(yaw), math.cos(yaw)],
    ])
    world = rot @ local
    world[0, :] += x
    world[1, :] += y
    return world.T


def project_polygon(axis, polygon):
    dots = polygon @ axis
    return np.min(dots), np.max(dots)


def oriented_rectangles_overlap(poly_a, poly_b):
    # Separating Axis Theorem for two convex rectangles.
    for poly in (poly_a, poly_b):
        for i in range(len(poly)):
            edge = poly[(i + 1) % len(poly)] - poly[i]
            axis = np.array([-edge[1], edge[0]])
            norm = np.linalg.norm(axis)
            if norm < 1e-9:
                continue
            axis = axis / norm
            min_a, max_a = project_polygon(axis, poly_a)
            min_b, max_b = project_polygon(axis, poly_b)
            if max_a < min_b or max_b < min_a:
                return False
    return True


def dynamic_safety_margin(ego_speed, t):
    # Grow the checked contour with speed and prediction time.
    # This follows the paper's expanding collision contour idea, but makes it explicit.
    long_margin = SAFETY_LONGITUDINAL_BASE + REACTION_TIME * max(ego_speed, 0.0) + SAFETY_TIME_GAIN * t * max(ego_speed, 0.0)
    lat_margin = SAFETY_LATERAL_BASE + 0.10 * max(ego_speed, 0.0)
    return long_margin, lat_margin


def required_braking_distance(v_ego, v_obs):
    relative_speed = max(v_ego - v_obs, 0.0)
    return v_ego * REACTION_TIME + relative_speed * relative_speed / (2.0 * MAX_DECEL_COMFORT)


def longitudinal_gap_safe(ego_x, ego_y, ego_v, obs_x, obs_y, obs_v):
    same_lane = abs(ego_y - obs_y) < 0.65 * LANE_WIDTH
    ahead = obs_x > ego_x
    if not (same_lane and ahead):
        return True
    gap = obs_x - ego_x - 0.5 * (EGO_LENGTH + OBS_LENGTH)
    return gap > required_braking_distance(ego_v, obs_v)


def path_has_collision(path, obstacles):
    for i, t in enumerate(path.t):
        ego_x = path.x[i]
        ego_y = path.y[i]
        ego_yaw = estimate_yaw(path.x, path.y, i)
        ego_v = max(path.s_d[i], 0.0)
        long_margin, lat_margin = dynamic_safety_margin(ego_v, t)

        ego_poly = rectangle_corners(
            ego_x,
            ego_y,
            ego_yaw,
            EGO_LENGTH + long_margin,
            EGO_WIDTH + lat_margin,
            rear_axle_reference=True,
        )

        for obs in obstacles:
            obs_x = obs["x"] + obs["vx"] * t
            obs_y = obs["y"] + obs["vy"] * t
            obs_v = math.hypot(obs["vx"], obs["vy"])
            obs_yaw = math.atan2(obs["vy"], obs["vx"]) if obs_v > 1e-6 else 0.0

            if not longitudinal_gap_safe(ego_x, ego_y, ego_v, obs_x, obs_y, obs_v):
                return True

            obs_poly = rectangle_corners(
                obs_x,
                obs_y,
                obs_yaw,
                OBS_LENGTH,
                OBS_WIDTH,
                rear_axle_reference=False,
            )

            if oriented_rectangles_overlap(ego_poly, obs_poly):
                return True
    return False


def is_valid(path, obstacles):
    if max(path.s_d) > MAX_SPEED:
        return False

    accel = [np.hypot(sdd, ddd) for sdd, ddd in zip(path.s_dd, path.d_dd)]
    if max(accel) > MAX_ACCEL:
        return False

    if path_has_collision(path, obstacles):
        return False

    return True


def plan_once(state, obstacles):
    paths = generate_paths(state)
    valid = [p for p in paths if is_valid(p, obstacles)]
    if not valid:
        return None, paths, []
    best = min(valid, key=lambda p: p.cost)
    return best, paths, valid


def simulate():
    state = {
        "s": 0.0,
        "s_d": 12.0,
        "s_dd": 0.0,
        "d": 0.0,
        "d_d": 0.0,
        "d_dd": 0.0,
    }

    obstacles = [
        {"x": 35.0, "y": 0.0, "vx": 7.0, "vy": 0.0},
        {"x": 55.0, "y": LANE_WIDTH, "vx": 10.0, "vy": 0.0},
        {"x": 85.0, "y": -LANE_WIDTH, "vx": 9.0, "vy": 0.0},
    ]

    history_x = []
    history_y = []
    selected_paths = []
    all_paths_per_frame = []
    valid_paths_per_frame = []
    obstacle_history = []

    sim_steps = 80

    for i in range(sim_steps):
        best, all_paths, valid_paths = plan_once(state, obstacles)
        all_paths_per_frame.append(all_paths)
        valid_paths_per_frame.append(valid_paths)

        if best is None:
            logger.error(f"Step {i:2d}: NO VALID TRAJECTORY FOUND!")
            break

        if i % 10 == 0:
            logger.info(f"Step {i:2d}/{sim_steps}: s={state['s']:6.1f}, d={state['d']:5.2f}, v={state['s_d']:4.1f} | Valid: {len(valid_paths):3d}/{len(all_paths)}")

        selected_paths.append(best)
        history_x.append(best.x[1])
        history_y.append(best.y[1])

        obstacle_history.append([(o["x"], o["y"]) for o in obstacles])

        # Move ego vehicle by one planning interval along the selected trajectory.
        step = 1
        state = {
            "s": best.s[step],
            "s_d": best.s_d[step],
            "s_dd": best.s_dd[step],
            "d": best.d[step],
            "d_d": best.d_d[step],
            "d_dd": best.d_dd[step],
        }

        # Move obstacles.
        for obs in obstacles:
            obs["x"] += obs["vx"] * DT
            obs["y"] += obs["vy"] * DT

    return history_x, history_y, selected_paths, all_paths_per_frame, valid_paths_per_frame, obstacle_history


def animate():
    history_x, history_y, selected_paths, all_paths, valid_paths, obstacle_history = simulate()

    fig, axs = plt.subplots(
        2, 2,
        figsize=(16, 9),
        constrained_layout=True,
        gridspec_kw={"width_ratios": [1.45, 1.0], "height_ratios": [1.15, 1.0]},
    )

    ax_main = axs[0, 0]
    ax_frenet = axs[0, 1]
    ax_speed = axs[1, 0]
    ax_accel = axs[1, 1]

    vehicle_colors = ["#e53935", "#f57c00", "#3157d5"]
    total_time = max(0.0, (len(selected_paths) - 1) * DT)

    fig.suptitle(
        "Frenet Optimal Trajectory Planner",
        fontsize=16,
        fontweight="bold",
    )

    def style_axis(ax, title, xlabel, ylabel):
        ax.set_title(title, fontsize=12, fontweight="bold", pad=8)
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.28)
        ax.set_facecolor("#fbfbfb")
        for spine in ax.spines.values():
            spine.set_alpha(0.35)

    def draw_lanes(ax, x_min, x_max):
        road_y_min = -1.5 * LANE_WIDTH
        road_y_max = 1.5 * LANE_WIDTH

        ax.axhspan(road_y_min, road_y_max, color="#eef3f8", alpha=0.9)
        ax.axhspan(road_y_max, 2.0 * LANE_WIDTH, color="#f7f7f7", alpha=0.9)
        ax.axhspan(-2.0 * LANE_WIDTH, road_y_min, color="#f7f7f7", alpha=0.9)

        for y in [-LANE_WIDTH, 0.0, LANE_WIDTH]:
            ax.plot(
                [x_min, x_max],
                [y, y],
                linestyle=(0, (7, 6)),
                color="0.45",
                linewidth=1.5,
                alpha=0.8,
            )

        ax.plot([x_min, x_max], [road_y_min, road_y_min], color="0.35", linewidth=1.5)
        ax.plot([x_min, x_max], [road_y_max, road_y_max], color="0.35", linewidth=1.5)

    def classify_paths(paths, valid, frame_obstacles):
        valid_ids = {id(p) for p in valid}
        invalid = []
        colliding = []

        for p in paths:
            if id(p) in valid_ids:
                continue

            collision = path_has_collision(p, frame_obstacles)
            if collision:
                colliding.append(p)
            else:
                invalid.append(p)

        return invalid, colliding

    def plot_profile_band(ax, valid, y_getter, color="#2f65ff"):
        for p in valid[::4]:
            ax.plot(p.t, y_getter(p), color=color, alpha=0.18, linewidth=0.9)

    def draw_info_box(ax, frame, best, valid_count, invalid_count, colliding_count):
        text = (
            f"t = {frame * DT:.1f} / {total_time:.1f} s\n"
            f"s = {history_x[frame]:.1f} m   d = {history_y[frame]:.2f} m\n"
            f"v = {best.s_d[1]:.1f} m/s   cost = {best.cost:.2f}\n"
            f"valid {valid_count} | invalid {invalid_count} | colliding {colliding_count}"
        )

        ax.text(
            0.015,
            0.985,
            text,
            transform=ax.transAxes,
            va="top",
            ha="left",
            fontsize=9.5,
            bbox=dict(
                facecolor="white",
                edgecolor="0.75",
                alpha=0.92,
                boxstyle="round,pad=0.45",
            ),
        )

    def update(frame):
        ax_main.clear()
        ax_frenet.clear()
        ax_speed.clear()
        ax_accel.clear()

        best = selected_paths[frame]
        ego_x = history_x[frame]
        ego_y = history_y[frame]

        frame_obstacles = []
        for obs_index, (ox, oy) in enumerate(obstacle_history[frame]):
            vx = 7.0 if obs_index == 0 else 10.0 if obs_index == 1 else 9.0
            frame_obstacles.append({"x": ox, "y": oy, "vx": vx, "vy": 0.0})

        invalid, colliding = classify_paths(
            all_paths[frame],
            valid_paths[frame],
            frame_obstacles,
        )

        x_min = ego_x - 12.0
        x_max = ego_x + 110.0

        # -------------------------
        # Main highway scene
        # -------------------------
        draw_lanes(ax_main, x_min, x_max)

        for p in invalid[::8]:
            ax_main.plot(p.x, p.y, color="0.60", linestyle="--", linewidth=0.8, alpha=0.45)

        for p in colliding[::5]:
            ax_main.plot(p.x, p.y, color="#d73027", linestyle="--", linewidth=0.9, alpha=0.65)

        for p in valid_paths[frame][::3]:
            ax_main.plot(p.x, p.y, color="#2f65ff", linewidth=0.9, alpha=0.36)

        ax_main.plot(best.x, best.y, color="#19a974", linewidth=3.6, solid_capstyle="round", label="Selected")
        ax_main.plot(history_x[:frame + 1], history_y[:frame + 1], color="#19a974", linewidth=2.0, alpha=0.65, label="Ego history")

        ego_yaw = estimate_yaw(best.x, best.y, 1)
        plot_car(ax_main, ego_x, ego_y, ego_yaw, body_color="#19a974", wheel_color="0.15")

        for idx, obs in enumerate(frame_obstacles):
            plot_car(
                ax_main,
                obs["x"],
                obs["y"],
                yaw=0.0,
                body_color=vehicle_colors[idx % len(vehicle_colors)],
                wheel_color="0.15",
                center_marker=False,
            )

        draw_info_box(
            ax_main,
            frame,
            best,
            len(valid_paths[frame]),
            len(invalid),
            len(colliding),
        )

        style_axis(ax_main, "Highway Scene", "x [m]", "y [m]")
        ax_main.set_xlim(x_min, x_max)
        ax_main.set_ylim(-2.0 * LANE_WIDTH, 2.0 * LANE_WIDTH)
        ax_main.set_aspect("equal", adjustable="box")

        ax_main.legend(
            loc="lower right",
            fontsize=8,
            framealpha=0.92,
            facecolor="white",
        )

        # -------------------------
        # Frenet s-d view
        # -------------------------
        for lane in [-LANE_WIDTH, 0.0, LANE_WIDTH]:
            ax_frenet.axhline(lane, color="0.50", linestyle=(0, (6, 5)), linewidth=1.0)

        for p in invalid[::8]:
            ax_frenet.plot(np.array(p.s) - ego_x, p.d, color="0.60", linestyle="--", linewidth=0.8, alpha=0.45)

        for p in colliding[::5]:
            ax_frenet.plot(np.array(p.s) - ego_x, p.d, color="#d73027", linestyle="--", linewidth=0.9, alpha=0.65)

        for p in valid_paths[frame][::3]:
            ax_frenet.plot(np.array(p.s) - ego_x, p.d, color="#2f65ff", linewidth=0.85, alpha=0.34)

        ax_frenet.plot(np.array(best.s) - ego_x, best.d, color="#19a974", linewidth=3.0)

        ax_frenet.scatter(0.0, ego_y, s=60, color="#19a974", label="Ego")

        for idx, obs in enumerate(frame_obstacles):
            ax_frenet.scatter(
                obs["x"] - ego_x,
                obs["y"],
                s=55,
                color=vehicle_colors[idx % len(vehicle_colors)],
                label=f"Obstacle {idx + 1}",
            )

        style_axis(ax_frenet, "Frenet Candidate Set", "relative s [m]", "d [m]")
        ax_frenet.set_xlim(-5, 125)
        ax_frenet.set_ylim(-6, 6)
        ax_frenet.legend(loc="upper right", fontsize=8, framealpha=0.9)

        # -------------------------
        # Speed profile
        # -------------------------
        plot_profile_band(ax_speed, valid_paths[frame], lambda p: p.s_d)

        ax_speed.plot(best.t, best.s_d, color="#19a974", linewidth=2.8, label="Selected")
        ax_speed.axhline(TARGET_SPEED, color="0.20", linestyle=(0, (5, 4)), linewidth=1.3, label="Target")
        ax_speed.axhline(MAX_SPEED, color="#d73027", linestyle=":", linewidth=1.2, label="Max")

        style_axis(ax_speed, "Speed Profile", "prediction time [s]", "speed [m/s]")
        ax_speed.set_ylim(0, max(MAX_SPEED * 1.05, TARGET_SPEED + 5))
        ax_speed.legend(loc="upper right", fontsize=8, framealpha=0.9)

        # -------------------------
        # Acceleration profile
        # -------------------------
        def accel_profile(p):
            return [np.hypot(sdd, ddd) * np.sign(sdd) for sdd, ddd in zip(p.s_dd, p.d_dd)]

        plot_profile_band(ax_accel, valid_paths[frame], accel_profile)

        best_acc = accel_profile(best)
        ax_accel.plot(best.t, best_acc, color="#19a974", linewidth=2.8, label="Selected")
        ax_accel.axhline(MAX_ACCEL, color="#d73027", linestyle=(0, (5, 4)), linewidth=1.2, label="Limit")
        ax_accel.axhline(-MAX_ACCEL, color="#d73027", linestyle=(0, (5, 4)), linewidth=1.2)

        style_axis(ax_accel, "Acceleration Profile", "prediction time [s]", "accel [m/s²]")
        ax_accel.set_ylim(-MAX_ACCEL * 1.35, MAX_ACCEL * 1.35)
        ax_accel.legend(loc="upper right", fontsize=8, framealpha=0.9)

    ani = FuncAnimation(
        fig,
        update,
        frames=len(selected_paths),
        interval=120,
        repeat=True,
    )

    plt.show()

if __name__ == "__main__":
    animate()
