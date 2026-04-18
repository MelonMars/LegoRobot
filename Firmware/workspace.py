import numpy as np
import matplotlib.pyplot as plt
import math
from kinematics import ik, fk, R, rf, re, f, e

THETA_MIN = math.radians(-30)
THETA_MAX = math.radians(90)

def is_reachable(x, y, z, theta_min=THETA_MIN, theta_max=THETA_MAX):
    angles = ik(x, y, z)

    if any(a is None for a in angles):
        return False

    if any(not (theta_min <= a <= theta_max) for a in angles):
        return False

    result = fk(*angles)
    if result is None:
        return False

    err = math.sqrt((result[0]-x)**2 + (result[1]-y)**2 + (result[2]-z)**2)
    if err > 0.5:
        return False

    return True

def map_workspace(resolution=8,
                  x_range=(-160, 160),
                  y_range=(-160, 160),
                  z_range=(-300, 0)):
    xs = np.arange(x_range[0], x_range[1] + 1, resolution)
    ys = np.arange(y_range[0], y_range[1] + 1, resolution)
    zs = np.arange(z_range[0], z_range[1] + 1, resolution)

    total = len(xs) * len(ys) * len(zs)
    reachable = []

    print(f"Sampling {total:,} points at {resolution} mm")
    count = 0

    for x in xs:
        for y in ys:
            for z in zs:
                count += 1
                if count % 5000 == 0:
                    pct = 100 * count / total
                    print(f"  {count:>{len(str(total))}}/{total}  ({pct:5.1f}%)  "
                          f"found {len(reachable)} reachable so far")
                if is_reachable(float(x), float(y), float(z)):
                    reachable.append((float(x), float(y), float(z)))

    print(f"Done. {len(reachable):,} reachable points found.")
    return np.array(reachable) if reachable else np.empty((0, 3))


def print_limits(points):
    if len(points) == 0:
        print("No reachable points")
        return

    xs, ys, zs = points[:, 0], points[:, 1], points[:, 2]
    r = np.sqrt(xs**2 + ys**2)

    print(f"Limits: \n X: [{xs.min():>8.1f}, {xs.max():>8.1f}] Y: [{ys.min():>8.1f}, {ys.max():>8.1f}] Z: [{zs.min():>8.1f}, {zs.max():>8.1f}], Radius: [{r.min():>8.1f}, {r.max():>8.1f}] mm")
    unique_z = np.unique(zs)
    widest_r = 0
    best_z = 0
    for zval in unique_z:
        mask = zs == zval
        rmax = np.sqrt(xs[mask]**2 + ys[mask]**2).max()
        if rmax > widest_r:
            widest_r = rmax
            best_z = zval
    print(f"\n  Widest working plane:  Z = {best_z:.1f} mm  "
          f"(radius up to {widest_r:.1f} mm)")
    print(f"  Suggested safe home Z: {best_z + 10:.1f} mm  "
          f"(10 mm safety margin)\n")

def plot_workspace(points, show_slices=True):
    if len(points) == 0:
        print("Nothing to plot.")
        return

    xs, ys, zs = points[:, 0], points[:, 1], points[:, 2]

    fig = plt.figure(figsize=(14, 6))

    ax3d = fig.add_subplot(1, 2, 1, projection='3d')
    sc = ax3d.scatter(xs, ys, zs, c=zs, cmap='plasma', alpha=0.25, s=4,
                      linewidths=0)
    cb = fig.colorbar(sc, ax=ax3d, shrink=0.6, pad=0.1)
    cb.set_label('Z (mm)')

    phi_base = [0, 2*np.pi/3, 4*np.pi/3]
    bx = [f * np.sin(p) for p in phi_base] + [f * np.sin(phi_base[0])]
    by = [-f * np.cos(p) for p in phi_base] + [-f * np.cos(phi_base[0])]
    bz = [0] * 4
    ax3d.plot(bx, by, bz, 'k-', linewidth=2, label='Base frame')

    ax3d.set_xlabel('X (mm)')
    ax3d.set_ylabel('Y (mm)')
    ax3d.set_zlabel('Z (mm)')
    ax3d.set_title('Reachable Workspace (3-D)')
    ax3d.legend(fontsize=8)

    if show_slices:
        ax2d = fig.add_subplot(1, 2, 2)

        unique_z = np.unique(zs)
        step = max(1, len(unique_z) // 6)
        slice_zs = unique_z[::step]

        cmap = plt.cm.plasma
        norm = plt.Normalize(vmin=zs.min(), vmax=zs.max())

        for zval in slice_zs:
            mask = zs == zval
            ax2d.scatter(xs[mask], ys[mask],
                         c=[cmap(norm(zval))],
                         s=6, alpha=0.6, linewidths=0,
                         label=f'Z={zval:.0f}')

        ax2d.set_aspect('equal')
        ax2d.set_xlabel('X (mm)')
        ax2d.set_ylabel('Y (mm)')
        ax2d.set_title('XY Cross-Sections at Selected Z Planes')
        ax2d.legend(fontsize=7, loc='upper right', ncol=2)
        ax2d.axhline(0, color='grey', linewidth=0.5)
        ax2d.axvline(0, color='grey', linewidth=0.5)

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Delta robot workspace mapper")
    parser.add_argument("--res", type=int, default=8,
                        help="Grid resolution in mm (default: 8)")
    parser.add_argument("--fast", action="store_true",
                        help="Use 15 mm resolution for a quick preview")
    args = parser.parse_args()

    res = 15 if args.fast else args.res

    points = map_workspace(resolution=res)
    print_limits(points)
    plot_workspace(points)