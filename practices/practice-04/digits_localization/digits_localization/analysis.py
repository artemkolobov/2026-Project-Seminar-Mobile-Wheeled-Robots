import math
import os


def angle_diff(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def find_convergence(samples, pos_threshold, yaw_threshold, confirm_time):
    start = None
    for t, e_pos, e_yaw in samples:
        if e_pos <= pos_threshold and e_yaw <= yaw_threshold:
            if start is None:
                start = t
            if t - start >= confirm_time:
                return start, t
        else:
            start = None
    return None, None


def load_map(map_yaml):
    if not map_yaml or not os.path.exists(map_yaml):
        return None
    import numpy as np
    import yaml
    with open(map_yaml) as f:
        info = yaml.safe_load(f)
    image = os.path.join(os.path.dirname(map_yaml), info['image'])
    with open(image) as f:
        tokens = f.read().split()
    w, h = int(tokens[1]), int(tokens[2])
    grid = np.array(tokens[4:], dtype=np.uint8).reshape(h, w)
    res = info['resolution']
    ox, oy = info['origin'][0], info['origin'][1]
    return grid, (ox, ox + w * res, oy, oy + h * res)


def plot_run(path, samples, name, description, pos_threshold,
             yaw_threshold, confirm_time, t_conv, t_confirm, map_yaml=''):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    t = [s[0] for s in samples]
    fig = plt.figure(figsize=(15, 6.5))
    grid = fig.add_gridspec(2, 2, width_ratios=[1.0, 1.3])
    ax_xy = fig.add_subplot(grid[:, 0])
    ax_pos = fig.add_subplot(grid[0, 1])
    ax_yaw = fig.add_subplot(grid[1, 1], sharex=ax_pos)

    loaded = load_map(map_yaml)
    if loaded is not None:
        import numpy as np
        image, (x0, x1, y0, y1) = loaded
        ax_xy.imshow(np.rot90(image), cmap='gray', extent=(y1, y0, x0, x1),
                     vmin=0, vmax=255, alpha=0.35, origin='upper')
    ax_xy.plot([s[5] for s in samples],
               [s[4] for s in samples],
               color='tab:green', lw=2.0, label='GT (Webots)')
    ax_xy.plot([s[2] for s in samples],
               [s[1] for s in samples],
               color='tab:red', lw=1.0, ls='--', label='AMCL estimate')
    ax_xy.plot(samples[0][5], samples[0][4], 'o',
               color='tab:green', label='GT start')
    ax_xy.plot(samples[0][2], samples[0][1], 'x',
               color='tab:red', ms=9, mew=2, label='AMCL first estimate')
    ax_xy.set_aspect('equal', adjustable='box')
    ax_xy.set_xlim(3.6, -3.6)
    ax_xy.set_ylim(-3.6, 3.6)
    ax_xy.set_xlabel('y, m')
    ax_xy.set_ylabel('x, m')
    ax_xy.set_title('Trajectories in the map frame (top view, x up)')
    ax_xy.grid(alpha=0.3)
    ax_xy.legend(loc='upper left', fontsize=8)

    for ax, column, threshold, unit, label in (
            (ax_pos, 7, pos_threshold, 'm', 'Position error'),
            (ax_yaw, 8, yaw_threshold, 'rad', 'Yaw error')):
        ax.plot(t, [s[column] for s in samples],
                color='tab:blue', lw=1.2, label=label)
        ax.axhline(threshold, color='tab:orange', ls='--',
                   label=f'threshold = {threshold} {unit}')
        if t_conv is not None:
            ax.axvline(t_conv, color='tab:purple', lw=1.5,
                       label=f'convergence t = {t_conv:.1f} s')
            ax.axvspan(t_conv, t_confirm, color='tab:purple', alpha=0.1,
                       label=f'confirmation ({confirm_time:.0f} s)')
        ax.set_ylabel(f'{label.lower()}, {unit}')
        ax.set_yscale('symlog', linthresh=threshold)
        ax.set_ylim(bottom=0)
        ax.grid(alpha=0.3, which='both')
        ax.legend(loc='upper right', fontsize=8)
    ax_pos.set_title('Errors relative to GT')
    ax_yaw.set_xlabel('time since t0 (AMCL initialization), s')
    ax_yaw.set_xlim(0, max(t))

    status = (f'convergence time {t_conv:.1f} s' if t_conv is not None
              else 'no convergence')
    fig.suptitle(f'{name}: {description} — {status}')
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)
