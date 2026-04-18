import numpy as np
import matplotlib.pyplot as plt
import math
from kinematics import ik, fk, R, rf, re, f, e


def lerp(a, b, t):
    return a + (b - a) * t


def distance(a, b):
    return np.linalg.norm(np.array(a) - np.array(b))


ARM_PHIS = [0, 2*math.pi/3, 4*math.pi/3]


def shoulder_positions():
    return [
        (R * math.sin(phi), -R * math.cos(phi), 0.0)
        for phi in ARM_PHIS
    ]


def elbow_positions(t1, t2, t3):
    elbows = []
    for theta, phi in zip((t1, t2, t3), ARM_PHIS):
        r  = R + rf * math.cos(theta)
        ez = -rf * math.sin(theta)
        ex =  r  * math.sin(phi)
        ey = -r  * math.cos(phi)
        elbows.append((ex, ey, ez))
    return elbows


def ee_joint_positions(cx, cy, cz):
    return [
        (cx + e * math.sin(phi), cy - e * math.cos(phi), cz)
        for phi in ARM_PHIS
    ]


def base_joint_positions():
    return [
        (f * math.sin(phi), -f * math.cos(phi), 0.0)
        for phi in ARM_PHIS
    ]

def _plot_triangle(ax, pts, **kwargs):
    xs = [p[0] for p in pts] + [pts[0][0]]
    ys = [p[1] for p in pts] + [pts[0][1]]
    zs = [p[2] for p in pts] + [pts[0][2]]
    ax.plot(xs, ys, zs, **kwargs)


def _plot_segment(ax, p1, p2, **kwargs):
    ax.plot([p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]], **kwargs)


class Simulator:
    ARM_COLORS = ['#e74c3c', '#2ecc71', '#3498db']

    def __init__(self):
        self.fig = plt.figure(figsize=(9, 7))
        self.ax  = self.fig.add_subplot(111, projection='3d')
        self.errors = []

    def _draw_base_frame(self):
        base_verts = base_joint_positions()
        _plot_triangle(self.ax, base_verts, color='black', linewidth=2)

        shoulders = shoulder_positions()
        for i, s in enumerate(shoulders):
            self.ax.scatter(*s, color=self.ARM_COLORS[i], s=40, zorder=5)

    def _draw_arms(self, t1, t2, t3, ee_center):
        shoulders = shoulder_positions()
        elbows    = elbow_positions(t1, t2, t3)
        ee_joints = ee_joint_positions(*ee_center)
        cx, cy, cz = ee_center

        for i, (sh, el, ej, col) in enumerate(
                zip(shoulders, elbows, ee_joints, self.ARM_COLORS)):

            self.ax.scatter(*sh, color=col, s=40, zorder=5)

            _plot_segment(self.ax, sh, el,
                          color=col, linewidth=2.5, solid_capstyle='round')

            self.ax.scatter(*el, color=col, s=30, zorder=5)

            _plot_segment(self.ax, el, ej,
                          color=col, linewidth=1.5, linestyle='--', alpha=0.8)

            self.ax.scatter(*ej, color=col, s=20, zorder=5)

        _plot_triangle(self.ax, ee_joints,
                       color='black', linewidth=1.5, alpha=0.7)

        self.ax.scatter(cx, cy, cz,
                        color='lime', s=80, zorder=10, label='EE position')

    def step(self, target):
        x, y, z = target

        angles = ik(x, y, z)
        if any(a is None for a in angles):
            print(f"  IK failed for target {target} — skipping")
            return

        t1, t2, t3 = angles
        result = fk(t1, t2, t3)
        if result is None:
            print(f"  FK failed for target {target} — skipping")
            return

        x2, y2, z2 = result
        err = distance(target, result)
        self.errors.append(err)

        self.ax.clear()

        self._draw_base_frame()
        self._draw_arms(t1, t2, t3, (x2, y2, z2))

        self.ax.scatter(x, y, z, color='red', s=60, marker='x',
                        linewidths=2, zorder=10, label='Target')

        self.ax.set_xlim(-200, 200)
        self.ax.set_ylim(-200, 200)
        self.ax.set_zlim(-250, 50)
        self.ax.set_xlabel('X (mm)')
        self.ax.set_ylabel('Y (mm)')
        self.ax.set_zlabel('Z (mm)')
        self.ax.set_title(f'IK/FK round-trip error: {err:.4f} mm',
                          fontsize=10)
        self.ax.legend(fontsize=8, loc='upper right')

        plt.pause(0.0001)

    def show_error_plot(self):
        plt.figure(figsize=(8, 4))
        plt.plot(self.errors, linewidth=1.2)
        plt.axhline(np.mean(self.errors), color='red', linestyle='--',
                    label=f'mean = {np.mean(self.errors):.4f} mm')
        plt.title('IK → FK round-trip error over trajectory')
        plt.xlabel('Step')
        plt.ylabel('Error (mm)')
        plt.legend()
        plt.tight_layout()
        plt.show()

        print(f"\nError stats:")
        print(f"  mean  : {np.mean(self.errors):.6f} mm")
        print(f"  max   : {np.max(self.errors):.6f} mm")
        print(f"  std   : {np.std(self.errors):.6f} mm")


def generate_path():
    path = []
    for t in np.linspace(0, 1, 200):
        x = lerp(-50, 50, t)
        y = 30 * np.sin(2 * np.pi * t)
        z = -150
        path.append((x, y, z))
    return path


if __name__ == "__main__":
    sim  = Simulator()
    path = generate_path()

    plt.ion()
    for p in path:
        sim.step(p)
    plt.ioff()

    sim.show_error_plot()
    plt.show()