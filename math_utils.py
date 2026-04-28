import numpy as np
import math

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


def estimate_yaw(xs, ys, index):
    if len(xs) < 2:
        return 0.0
    idx = max(0, min(index, len(xs) - 1))
    if idx == 0:
        dx = xs[1] - xs[0]
        dy = ys[1] - ys[0]
    else:
        dx = xs[idx] - xs[idx - 1]
        dy = ys[idx] - ys[idx - 1]
    return math.atan2(dy, dx)

class SineReferencePath:
    def __init__(self, amplitude=0.0, wavelength=200.0):
        self.amplitude = amplitude
        self.wavelength = wavelength

    def get_pos(self, s):
        """Get (x, y) of the reference path at distance s."""
        # For a simple demo, we assume s is close to x if amplitude is small
        x = s
        y = self.amplitude * math.sin(2 * math.pi * s / self.wavelength)
        return x, y

    def get_yaw(self, s):
        """Get the heading of the reference path at distance s."""
        # dy/dx = A * (2pi/W) * cos(2pi*s/W)
        slope = self.amplitude * (2 * math.pi / self.wavelength) * math.cos(2 * math.pi * s / self.wavelength)
        return math.atan2(slope, 1.0)

    def frenet_to_cartesian(self, s_list, d_list):
        """Convert Frenet coordinates to Cartesian."""
        xs, ys = [], []
        for s, d in zip(s_list, d_list):
            rx, ry = self.get_pos(s)
            ryaw = self.get_yaw(s)
            
            # Perpendicular vector (normal)
            nx = -math.sin(ryaw)
            ny = math.cos(ryaw)
            
            xs.append(rx + d * nx)
            ys.append(ry + d * ny)
        return xs, ys
