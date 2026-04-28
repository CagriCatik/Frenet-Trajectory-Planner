import sys
import math
import numpy as np

from PyQt5.QtWidgets import QApplication, QMainWindow, QWidget, QHBoxLayout, QVBoxLayout, QLabel, QFrame
from PyQt5.QtCore import Qt, QTimer, QRectF, QPointF
from PyQt5.QtGui import QPainter, QPen, QColor, QBrush, QFont, QPolygonF

import config
from math_utils import estimate_yaw, SineReferencePath
from collision import rectangle_corners

def get_obs_velocity(idx):
    return [7.0, 10.0, 9.0, 8.0, 11.0, 7.5, 9.5][idx % 7]

class PlotWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.results = None
        self.frame = 0

    def set_results(self, results):
        self.results = results
        (
            self.history_x,
            self.history_y,
            self.selected_paths,
            self.all_paths,
            self.valid_paths,
            self.obstacle_history,
        ) = results

    def set_frame(self, frame):
        self.frame = frame
        self.update()

class HighwayView(PlotWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(780, 420)
        self.zoom = 9.0
        self.offset_x = 0.0
        self.offset_y = 0.0
        self.ref_path = SineReferencePath(amplitude=8.0, wavelength=250.0)

    def set_frame(self, frame):
        super().set_frame(frame)
        if self.results and len(self.history_x) > frame:
            self.offset_x = self.history_x[frame] - 25.0
            self.offset_y = self.history_y[frame]

    def to_px(self, x, y):
        return QPointF((x - self.offset_x) * self.zoom, -(y - self.offset_y) * self.zoom)

    def paintEvent(self, event):
        if not self.results or len(self.selected_paths) == 0: return
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor(15, 15, 15))
        painter.translate(0, self.height() / 2)

        self.draw_lanes(painter)
        invalid, colliding = self.classify_paths()
        self.draw_trajectories(painter, invalid, colliding)
        self.draw_obstacles(painter)
        self.draw_ego(painter)
        self.draw_hud(painter)

    def classify_paths(self):
        from planner import FrenetPlanner
        planner = FrenetPlanner(ref_path=self.ref_path)
        paths, valid = self.all_paths[self.frame], self.valid_paths[self.frame]
        v_ids = {id(p) for p in valid}

        precalc_obs = []
        max_steps = max(len(p.t) for p in paths) if paths else 0
        for i in range(max_steps):
            t, obs_at_t = i * config.DT, []
            for idx, (ox_start, oy_start) in enumerate(self.obstacle_history[self.frame]):
                vx = get_obs_velocity(idx); s_p = ox_start + vx * t
                ox, oy = self.ref_path.frenet_to_cartesian([s_p], [0.0])
                ox, oy = ox[0], oy[0]; oyaw = self.ref_path.get_yaw(s_p)
                opoly = rectangle_corners(ox, oy, oyaw, config.OBS_LENGTH, config.OBS_WIDTH, rear_axle_reference=False)
                obs_at_t.append((ox, oy, vx, oyaw, opoly))
            precalc_obs.append(obs_at_t)

        invalid, colliding = [], []
        for p in paths:
            if id(p) in v_ids: continue
            if planner.path_has_collision(p, None, precalc_obs): colliding.append(p)
            else: invalid.append(p)
        return invalid, colliding

    def draw_lanes(self, painter):
        s_ego = self.history_x[self.frame] if self.frame < len(self.history_x) else 0
        s_samples = np.arange(s_ego - 40, s_ego + 140, 2.0)
        road_poly = QPolygonF()
        lx1, ly1 = self.ref_path.frenet_to_cartesian(s_samples, [-1.6 * config.LANE_WIDTH] * len(s_samples))
        lx2, ly2 = self.ref_path.frenet_to_cartesian(s_samples, [1.6 * config.LANE_WIDTH] * len(s_samples))
        for x, y in zip(lx1, ly1): road_poly.append(self.to_px(x, y))
        for x, y in zip(lx2[::-1], ly2[::-1]): road_poly.append(self.to_px(x, y))
        painter.setBrush(QBrush(QColor(35, 35, 35))); painter.setPen(Qt.NoPen); painter.drawPolygon(road_poly)

        painter.setPen(QPen(QColor(100, 100, 100), 1, Qt.DashLine))
        for y_off in [-config.LANE_WIDTH, 0.0, config.LANE_WIDTH]:
            lx, ly = self.ref_path.frenet_to_cartesian(s_samples, [y_off] * len(s_samples))
            poly = QPolygonF()
            for x, y in zip(lx, ly): poly.append(self.to_px(x, y))
            painter.drawPolyline(poly)

        painter.setPen(QPen(QColor(220, 220, 220), 2, Qt.SolidLine))
        for y_off in [-1.6 * config.LANE_WIDTH, 1.6 * config.LANE_WIDTH]:
            lx, ly = self.ref_path.frenet_to_cartesian(s_samples, [y_off] * len(s_samples))
            poly = QPolygonF()
            for x, y in zip(lx, ly): poly.append(self.to_px(x, y))
            painter.drawPolyline(poly)

    def draw_trajectories(self, painter, invalid, colliding):
        for p in invalid[::8]: self.draw_path(painter, p, QColor(100, 100, 100, 80), 1, Qt.DashLine)
        for p in colliding[::5]: self.draw_path(painter, p, QColor(255, 60, 40, 150), 1, Qt.DashLine)
        for p in self.valid_paths[self.frame][::3]: self.draw_path(painter, p, QColor(50, 120, 255, 120), 1, Qt.SolidLine)
        best = self.selected_paths[self.frame]
        self.draw_path(painter, best, QColor(57, 255, 20), 4, Qt.SolidLine)

    def draw_path(self, painter, path, color, width, style):
        painter.setPen(QPen(color, width, style, Qt.RoundCap, Qt.RoundJoin))
        poly = QPolygonF()
        for x, y in zip(path.x, path.y): poly.append(self.to_px(x, y))
        painter.drawPolyline(poly)

    def plot_car(self, painter, x, y, yaw, body_color):
        outline = np.array([[-config.BACKTOWHEEL, config.LENGTH-config.BACKTOWHEEL, config.LENGTH-config.BACKTOWHEEL, -config.BACKTOWHEEL, -config.BACKTOWHEEL],[config.WIDTH/2, config.WIDTH/2, -config.WIDTH/2, -config.WIDTH/2, config.WIDTH/2]])
        wb, tr, wl, ww = config.WB, config.TREAD, config.WHEEL_LEN, config.WHEEL_WIDTH
        def get_wheel(dx, dy):
            return np.array([[wl + dx, -wl + dx, -wl + dx, wl + dx, wl + dx], [-ww + dy, -ww + dy, ww + dy, ww + dy, -ww + dy]])
        shapes = [outline, get_wheel(wb, -tr), get_wheel(wb, tr), get_wheel(0, -tr), get_wheel(0, tr)]
        colors = [body_color] + [QColor(10, 10, 10)] * 4
        rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        for s, c in zip(shapes, colors):
            rotated = rot @ s; poly = QPolygonF()
            for i in range(rotated.shape[1]): poly.append(self.to_px(rotated[0, i] + x, rotated[1, i] + y))
            painter.setBrush(QBrush(c)); painter.setPen(QPen(Qt.black, 1.5) if c == body_color else QPen(QColor(80, 80, 80), 1)); painter.drawPolygon(poly)

    def draw_ego(self, painter):
        x, y = self.history_x[self.frame], self.history_y[self.frame]
        yaw = estimate_yaw(self.history_x, self.history_y, self.frame)
        self.plot_car(painter, x, y, yaw, QColor(57, 255, 20))

    def draw_obstacles(self, painter):
        colors = [QColor(244, 67, 54), QColor(255, 152, 0), QColor(33, 150, 243)]
        for idx, (ox, oy) in enumerate(self.obstacle_history[self.frame]):
            oyaw = self.ref_path.get_yaw(ox); self.plot_car(painter, ox, oy, oyaw, colors[idx % len(colors)])

    def draw_hud(self, painter):
        painter.resetTransform()
        painter.setPen(Qt.white); painter.setFont(QFont("Consolas", 12))
        painter.drawText(QRectF(20, 20, 300, 40), Qt.AlignLeft, f"SIMULATION TIME: {self.frame * config.DT:.1f}s")

class FrenetView(PlotWidget):
    def __init__(self, parent=None):
        super().__init__(parent); self.setMinimumSize(320, 220)
    def plot_area(self): return QRectF(45, 35, self.width() - 65, self.height() - 75)
    def to_px(self, s, d):
        area = self.plot_area(); s_min, s_max = -5.0, 125.0; d_min, d_max = -6.0, 6.0
        return QPointF(area.left() + (s - s_min) / (s_max - s_min) * area.width(), area.bottom() - (d - d_min) / (d_max - d_min) * area.height())
    def paintEvent(self, event):
        if not self.results or len(self.selected_paths) == 0: return
        painter = QPainter(self); painter.setRenderHint(QPainter.Antialiasing); painter.fillRect(self.rect(), QColor(20, 20, 20))
        self.draw_grid(painter)
        
        paths, valid = self.all_paths[self.frame], self.valid_paths[self.frame]
        best = self.selected_paths[self.frame]; s0 = best.s[0]
        v_ids = {id(p) for p in valid}

        # Draw invalid/colliding candidates
        for p in paths[::10]:
            if id(p) in v_ids: continue
            s_rel = [s - s0 for s in p.s]
            painter.setPen(QPen(QColor(100, 100, 100, 40), 1, Qt.DashLine))
            poly = QPolygonF(); [poly.append(self.to_px(s, d)) for s, d in zip(s_rel, p.d)]
            painter.drawPolyline(poly)

        # Draw other valid candidates
        for p in valid[::4]:
            if id(p) == id(best): continue
            s_rel = [s - s0 for s in p.s]
            painter.setPen(QPen(QColor(60, 120, 255, 60), 1, Qt.SolidLine))
            poly = QPolygonF(); [poly.append(self.to_px(s, d)) for s, d in zip(s_rel, p.d)]
            painter.drawPolyline(poly)

        # Draw best path
        s_rel = [s - s0 for s in best.s]
        painter.setPen(QPen(QColor(57, 255, 20), 3, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        poly = QPolygonF(); [poly.append(self.to_px(s, d)) for s, d in zip(s_rel, best.d)]
        painter.drawPolyline(poly)
    def draw_grid(self, painter):
        area = self.plot_area(); painter.setPen(QPen(QColor(60, 60, 60), 1)); painter.drawRect(area)
        painter.setPen(Qt.white); painter.setFont(QFont("Arial", 9, QFont.Bold)); painter.drawText(8, 22, "Frenet Space (s-d)")
        for s in range(0, 130, 30):
            p = self.to_px(s, 0); painter.setPen(QColor(80, 80, 80)); painter.drawLine(QPointF(p.x(), area.top()), QPointF(p.x(), area.bottom()))
            painter.setPen(Qt.white); painter.drawText(int(p.x()) - 10, int(area.bottom()) + 18, str(s))
        for d in range(-6, 7, 3):
            p = self.to_px(0, d); painter.setPen(QColor(80, 80, 80)); painter.drawLine(QPointF(area.left(), p.y()), QPointF(area.right(), p.y()))
            painter.setPen(Qt.white); painter.drawText(int(area.left()) - 25, int(p.y()) + 5, str(d))

class ProfileView(PlotWidget):
    def __init__(self, mode, parent=None):
        super().__init__(parent); self.mode = mode; self.setMinimumSize(320, 200)
    def plot_area(self): return QRectF(45, 35, self.width() - 65, self.height() - 75)
    def to_px(self, t, y, y_min, y_max):
        area = self.plot_area()
        return QPointF(area.left() + (t / 5.0) * area.width(), area.bottom() - ((y - y_min) / (y_max - y_min)) * area.height())
    def paintEvent(self, event):
        if not self.results or len(self.selected_paths) == 0: return
        painter = QPainter(self); painter.setRenderHint(QPainter.Antialiasing); painter.fillRect(self.rect(), QColor(20, 20, 20))
        best = self.selected_paths[self.frame]
        paths, valid = self.all_paths[self.frame], self.valid_paths[self.frame]
        v_ids = {id(p) for p in valid}

        if self.mode == "speed": title, y_min, y_max, best_y, unit, target = "Velocity Profile", 0.0, 40.0, best.s_d, "m/s", config.TARGET_SPEED
        else: title, y_min, y_max, unit, target = "Accel Profile", -8.0, 8.0, "m/s\xb2", None; best_y = [np.hypot(sdd, ddd)*np.sign(sdd) for sdd, ddd in zip(best.s_dd, best.d_dd)]
        self.draw_grid(painter, title, y_min, y_max, unit)

        # Draw invalid/colliding candidates
        for p in paths[::12]:
            if id(p) in v_ids: continue
            y_vals = p.s_d if self.mode == "speed" else [np.hypot(sdd, ddd)*np.sign(sdd) for sdd, ddd in zip(p.s_dd, p.d_dd)]
            self.draw_line(painter, p.t, y_vals, y_min, y_max, QColor(100, 100, 100, 30), 1)

        # Draw other valid candidates
        for p in valid[::4]:
            if id(p) == id(best): continue
            y_vals = p.s_d if self.mode == "speed" else [np.hypot(sdd, ddd)*np.sign(sdd) for sdd, ddd in zip(p.s_dd, p.d_dd)]
            self.draw_line(painter, p.t, y_vals, y_min, y_max, QColor(60, 120, 255, 60), 1)

        self.draw_line(painter, best.t, best_y, y_min, y_max, QColor(57, 255, 20), 3)
        if target: self.draw_hline(painter, target, y_min, y_max, QColor(255, 255, 255, 100), Qt.DashLine)
    def draw_line(self, painter, t_vals, y_vals, y_min, y_max, color, width):
        painter.setPen(QPen(color, width, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        poly = QPolygonF()
        for t, y in zip(t_vals, y_vals): poly.append(self.to_px(t, y, y_min, y_max))
        painter.drawPolyline(poly)
    def draw_hline(self, painter, y, y_min, y_max, color, style):
        p1, p2 = self.to_px(0, y, y_min, y_max), self.to_px(5.0, y, y_min, y_max)
        painter.setPen(QPen(color, 1, style)); painter.drawLine(p1, p2)
    def draw_grid(self, painter, title, y_min, y_max, unit):
        area = self.plot_area(); painter.setPen(QPen(QColor(60, 60, 60), 1)); painter.drawRect(area)
        painter.setPen(Qt.white); painter.setFont(QFont("Arial", 9, QFont.Bold)); painter.drawText(8, 22, title)
        painter.setFont(QFont("Arial", 8))
        for t in range(0, 6):
            p = self.to_px(t, y_min, y_min, y_max); painter.setPen(QColor(80, 80, 80)); painter.drawLine(QPointF(p.x(), area.top()), QPointF(p.x(), area.bottom()))
            painter.setPen(Qt.white); painter.drawText(int(p.x()) - 5, int(area.bottom()) + 18, str(t))
        step = (y_max - y_min) / 4
        for i in range(5):
            y = y_min + i * step; p = self.to_px(0, y, y_min, y_max); painter.setPen(QColor(80, 80, 80)); painter.drawLine(QPointF(area.left(), p.y()), QPointF(area.right(), p.y()))
            painter.setPen(Qt.white); painter.drawText(int(area.left()) - 35, int(p.y()) + 5, f"{y:.1f}")

class StatsPanel(QFrame):
    def __init__(self, parent=None):
        super().__init__(parent); self.setFixedWidth(280); self.setStyleSheet("background-color: #0d0d0d; border-right: 1px solid #222;")
        layout = QVBoxLayout(self); layout.setContentsMargins(18, 18, 14, 18); layout.setSpacing(10)
        self.title = QLabel("DRIVESIM\nFRENET PLANNING"); self.title.setStyleSheet("color: #39ff14; font-weight: bold; font-size: 18px;"); layout.addWidget(self.title)
        self.stats = QLabel(""); self.stats.setStyleSheet("color: white; font-family: 'Segoe UI', Arial; font-size: 12px;"); self.stats.setAlignment(Qt.AlignTop); layout.addWidget(self.stats)
        layout.addStretch()
        self.legend = QLabel("Legend\n\n━━ Optimal Path\n━━ Candidate Paths\n- - Colliding\n- - Invalid Dynamics\n▭ Ego (Neon)\n▭ Obstacles (Colors)")
        self.legend.setStyleSheet("color: #666; font-size: 11px;"); layout.addWidget(self.legend)

    def update_stats(self, frame, results, inv_c, coll_c):
        hx, hy, sp, ap, vp, oh = results
        if len(sp) == 0:
            self.stats.setText("SIMULATION FAILED\nAT STEP 0\n\nNo valid trajectory found\nfor the initial state."); return
        best = sp[frame]
        text = f"SIMULATION STATUS\n{'-'*20}\nTime: {frame*config.DT:.1f} s\n\nEGO METRICS\nPos s: {hx[frame]:.1f} m\nPos d: {hy[frame]:.2f} m\nSpeed: {best.s_d[1]:.1f} m/s\n\nPLANNER METRICS\nTotal Paths: {len(ap[frame])}\nValid: {len(vp[frame])}\nColliding: {coll_c}\n\nTRAJECTORY COST\nTotal: {best.cost:.2f}\nTime-to-Reach: {best.t[-1]:.1f} s\nTarget d: {best.d[-1]:.2f} m"
        self.stats.setText(text)

class MainWindow(QMainWindow):
    def __init__(self, results):
        super().__init__(); self.results, self.frame = results, 0; self.setWindowTitle("DriveSim - Comprehensive Frenet Dashboard"); self.resize(1600, 900)
        central = QWidget(); self.setCentralWidget(central); root = QHBoxLayout(central); root.setContentsMargins(0, 0, 0, 0); root.setSpacing(0)
        self.stats_panel = StatsPanel(); root.addWidget(self.stats_panel)
        content = QVBoxLayout(); content.setContentsMargins(10, 10, 10, 10); content.setSpacing(10); root.addLayout(content, 1)
        top = QHBoxLayout(); top.setSpacing(10); content.addLayout(top, 1)
        self.highway_view = HighwayView(); self.highway_view.set_results(results); top.addWidget(self.highway_view, 4)
        right = QVBoxLayout(); right.setSpacing(10); top.addLayout(right, 2)
        self.frenet_view = FrenetView(); self.speed_view = ProfileView("speed"); self.accel_view = ProfileView("accel")
        for w in [self.frenet_view, self.speed_view, self.accel_view]: w.set_results(results); right.addWidget(w)
        if len(self.results[2]) > 0:
            self.timer = QTimer(); self.timer.timeout.connect(self.next_frame); self.timer.start(config.ANIMATION_INTERVAL)
            self.update_frame(0)
        else:
            self.update_frame(0)

    def classify_counts(self, frame):
        from planner import FrenetPlanner
        planner = FrenetPlanner(ref_path=self.highway_view.ref_path); paths, valid, obs_h = self.results[3][frame], self.results[4][frame], self.results[5]
        if frame >= len(obs_h): return 0, 0
        v_ids = {id(p) for p in valid}
        precalc_obs = []
        max_steps = max(len(p.t) for p in paths) if paths else 0
        for i in range(max_steps):
            t, obs_at_t = i * config.DT, []
            for idx, (ox_s, oy_s) in enumerate(obs_h[frame]):
                vx = get_obs_velocity(idx); s_p = ox_s + vx * t
                ox, oy = self.highway_view.ref_path.frenet_to_cartesian([s_p], [0.0])
                ox, oy = ox[0], oy[0]; oyaw = self.highway_view.ref_path.get_yaw(s_p); opoly = rectangle_corners(ox, oy, oyaw, config.OBS_LENGTH, config.OBS_WIDTH, rear_axle_reference=False)
                obs_at_t.append((ox, oy, vx, oyaw, opoly))
            precalc_obs.append(obs_at_t)
        inv_c, coll_c = 0, 0
        for p in paths:
            if id(p) in v_ids: continue
            if planner.path_has_collision(p, None, precalc_obs): coll_c += 1
            else: inv_c += 1
        return inv_c, coll_c

    def update_frame(self, frame):
        self.frame = frame; ic, cc = self.classify_counts(frame)
        for w in [self.highway_view, self.frenet_view, self.speed_view, self.accel_view]: w.set_frame(frame)
        self.stats_panel.update_stats(frame, self.results, ic, cc)

    def next_frame(self):
        if len(self.results[2]) > 0:
            self.update_frame((self.frame + 1) % len(self.results[2]))

def start_visualization(results):
    app = QApplication.instance() or QApplication(sys.argv); window = MainWindow(results); window.show(); sys.exit(app.exec_())