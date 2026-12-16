#!/usr/bin/env python3
import math
import os
import sys

RESOLUTION = 0.05
ARENA_HALF = 3.5
WALL = 0.05
ORIGIN = -3.5625
SIZE = 143
FREE, OCCUPIED = 254, 0
NAME = 'digits_06_reference'

DIGIT_ZERO = [
    (0.0, 0.725, 1.0, 0.25),
    (0.0, -0.725, 1.0, 0.25),
    (-0.375, 0.0, 0.25, 1.2),
    (0.375, 0.0, 0.25, 1.2),
]
DIGIT_SIX = [
    (0.0, 0.725, 1.0, 0.25),
    (0.0, -0.725, 1.0, 0.25),
    (-0.375, 0.0, 0.25, 1.2),
    (0.125, 0.0, 0.75, 0.25),
    (0.375, -0.3625, 0.25, 0.475),
]
DIGIT_YAW = -math.pi / 2
DIGITS = [((0.0, 0.75), DIGIT_ZERO), ((0.0, -0.75), DIGIT_SIX)]


def obstacle_boxes():
    c, s = round(math.cos(DIGIT_YAW)), round(math.sin(DIGIT_YAW))
    boxes = []
    for (ox, oy), parts in DIGITS:
        for cx, cy, sx, sy in parts:
            wx = ox + c * cx - s * cy
            wy = oy + s * cx + c * cy
            wsx, wsy = (sx, sy) if c else (sy, sx)
            boxes.append((wx - wsx / 2, wx + wsx / 2,
                          wy - wsy / 2, wy + wsy / 2))
    h, o = ARENA_HALF, ARENA_HALF + WALL
    boxes += [(-o, o, h, o), (-o, o, -o, -h), (h, o, -o, o), (-o, -h, -o, o)]
    return boxes


def build_grid():
    boxes = obstacle_boxes()
    eps = 1e-6
    grid = []
    for row in range(SIZE):
        y0 = ORIGIN + (SIZE - row - 1) * RESOLUTION
        y1 = y0 + RESOLUTION
        line = []
        for col in range(SIZE):
            x0 = ORIGIN + col * RESOLUTION
            x1 = x0 + RESOLUTION
            occupied = any(
                min(x1, bx1) - max(x0, bx0) > eps
                and min(y1, by1) - max(y0, by0) > eps
                for bx0, bx1, by0, by1 in boxes)
            line.append(OCCUPIED if occupied else FREE)
        grid.append(line)
    return grid


def main():
    out_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'maps')
    grid = build_grid()
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, NAME + '.pgm'), 'w') as f:
        f.write(f'P2\n{SIZE} {SIZE}\n255\n')
        for line in grid:
            f.write(' '.join(map(str, line)) + '\n')
    with open(os.path.join(out_dir, NAME + '.yaml'), 'w') as f:
        f.write(f'image: {NAME}.pgm\n'
                'mode: trinary\n'
                f'resolution: {RESOLUTION}\n'
                f'origin: [{ORIGIN}, {ORIGIN}, 0.0]\n'
                'negate: 0\n'
                'occupied_thresh: 0.65\n'
                'free_thresh: 0.25\n')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        import numpy as np
        img = np.array(grid, dtype=np.uint8)
        extent = [ORIGIN, ORIGIN + SIZE * RESOLUTION,
                  ORIGIN, ORIGIN + SIZE * RESOLUTION]
        fig, ax = plt.subplots(figsize=(6, 6))
        ax.imshow(img, cmap='gray', extent=extent, interpolation='nearest')
        ax.set_xlabel('x, m (world)')
        ax.set_ylabel('y, m (world)')
        ax.set_title(f'Reference map, {RESOLUTION} m/cell')
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, NAME + '.png'), dpi=120)
    except ImportError:
        pass
    print(f'Map {SIZE}x{SIZE} cells written to {out_dir}')


if __name__ == '__main__':
    main()
