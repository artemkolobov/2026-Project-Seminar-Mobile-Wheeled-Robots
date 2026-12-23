#!/usr/bin/env python3
import math
import os
import sys

RESOLUTION = 0.01
ARENA_HALF = 3.5
WALL = 0.05
FREE, OCCUPIED = 254, 0
NAME = 'digits_06'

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


def digit_boxes():
    c, s = round(math.cos(DIGIT_YAW)), round(math.sin(DIGIT_YAW))
    boxes = []
    for (ox, oy), parts in DIGITS:
        for cx, cy, sx, sy in parts:
            wx = ox + c * cx - s * cy
            wy = oy + s * cx + c * cy
            wsx, wsy = (sx, sy) if c else (sy, sx)
            boxes.append((wx - wsx / 2, wx + wsx / 2,
                          wy - wsy / 2, wy + wsy / 2))
    return boxes


def build_grid():
    half = ARENA_HALF + WALL
    size = int(round(2 * half / RESOLUTION))
    origin = -half
    boxes = digit_boxes()
    rows = []
    for row in range(size):
        y = origin + (size - row - 0.5) * RESOLUTION
        line = bytearray()
        for col in range(size):
            x = origin + (col + 0.5) * RESOLUTION
            occupied = abs(x) > ARENA_HALF or abs(y) > ARENA_HALF
            if not occupied:
                occupied = any(x0 <= x <= x1 and y0 <= y <= y1
                               for x0, x1, y0, y1 in boxes)
            line.append(OCCUPIED if occupied else FREE)
        rows.append(bytes(line))
    return size, origin, rows


def main():
    out_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'maps')
    size, origin, rows = build_grid()
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, NAME + '.pgm'), 'wb') as f:
        f.write(f'P5\n{size} {size}\n255\n'.encode())
        for line in rows:
            f.write(line)
    with open(os.path.join(out_dir, NAME + '.yaml'), 'w') as f:
        f.write(f'image: {NAME}.pgm\n'
                'mode: trinary\n'
                f'resolution: {RESOLUTION}\n'
                f'origin: [{origin:.2f}, {origin:.2f}, 0.0]\n'
                'negate: 0\n'
                'occupied_thresh: 0.65\n'
                'free_thresh: 0.25\n')
    print(f'Map {size}x{size} cells written to {out_dir}')


if __name__ == '__main__':
    main()
