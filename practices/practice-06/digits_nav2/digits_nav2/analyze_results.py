import argparse
import json
import math
import os
import re

from digits_nav2 import evaluation
import matplotlib.pyplot as plt
import numpy as np
import yaml

DIGIT_LIMIT = 3.4
DIGIT_MAX_DISTANCE = 0.5
CHUNK = 256


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    tokens = []
    pos = 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            while pos < len(data) and data[pos:pos + 1] != b'\n':
                pos += 1
            continue
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos].decode('ascii'))
    magic = tokens[0]
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic == 'P5':
        pos += 1
        dtype = np.uint8 if maxval < 256 else np.dtype('>u2')
        count = width * height
        image = np.frombuffer(data, dtype=dtype, count=count, offset=pos)
    elif magic == 'P2':
        text = re.sub(rb'#[^\n]*', b'', data[pos:])
        image = np.array(text.split(), dtype=np.int64)[:width * height]
    else:
        raise ValueError('Неподдерживаемый формат PGM: %s' % magic)
    image = image.reshape((height, width)).astype(np.float64)
    return image * (255.0 / maxval)


def load_map(yaml_path):
    with open(yaml_path) as f:
        info = yaml.safe_load(f)
    image_path = info['image']
    if not os.path.isabs(image_path):
        image_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image_path)
    image = read_pgm(image_path)
    resolution = float(info['resolution'])
    origin = [float(v) for v in info['origin']]
    occupied = image < 128
    height, width = image.shape
    return {
        'image': image,
        'occupied': occupied,
        'resolution': resolution,
        'x0': origin[0],
        'y0': origin[1],
        'width': width,
        'height': height,
    }


def boundary_centres(grid, digits_only=False):
    occupied = grid['occupied']
    padded = np.pad(occupied, 1, mode='constant', constant_values=False)
    inner = (padded[:-2, 1:-1] & padded[2:, 1:-1]
             & padded[1:-1, :-2] & padded[1:-1, 2:])
    boundary = occupied & ~inner
    rows, cols = np.nonzero(boundary)
    res = grid['resolution']
    xs = grid['x0'] + (cols + 0.5) * res
    ys = grid['y0'] + (grid['height'] - rows - 0.5) * res
    if digits_only:
        keep = (np.abs(xs) < DIGIT_LIMIT) & (np.abs(ys) < DIGIT_LIMIT)
        xs, ys = xs[keep], ys[keep]
    return np.column_stack((xs, ys))


def min_distance(points, cells, resolution):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(points) == 0 or len(cells) == 0:
        return None
    half = resolution / 2.0
    best = math.inf
    for start in range(0, len(points), CHUNK):
        part = points[start:start + CHUNK]
        dx = np.abs(part[:, 0:1] - cells[None, :, 0]) - half
        dy = np.abs(part[:, 1:2] - cells[None, :, 1]) - half
        dist = np.hypot(np.maximum(dx, 0.0), np.maximum(dy, 0.0))
        best = min(best, float(dist.min()))
    return best


def run_end(meta, gt):
    t_result = meta.get('t_result')
    if t_result is not None:
        return t_result
    if gt:
        return gt[-1][0]
    return meta.get('t_send')


def gt_window(meta, gt):
    t_send = meta.get('t_send')
    if t_send is None:
        return [row for row in gt if len(row) >= 3]
    end = run_end(meta, gt)
    return [row for row in gt
            if len(row) >= 3 and t_send <= row[0] <= end + 1e-6]


def amcl_error(meta, gt, amcl):
    if not gt or not amcl or meta.get('t_send') is None:
        return None, None
    t_send = meta['t_send']
    end = run_end(meta, gt)
    gt_arr = np.array([row[:3] for row in gt], dtype=float)
    order = np.argsort(gt_arr[:, 0])
    gt_arr = gt_arr[order]
    am = np.array([row[:3] for row in amcl if len(row) >= 3], dtype=float)
    if len(am) == 0:
        return None, None
    am = am[(am[:, 0] >= t_send) & (am[:, 0] <= end)]
    if len(am) == 0:
        return None, None
    idx = np.searchsorted(gt_arr[:, 0], am[:, 0])
    idx = np.clip(idx, 1, len(gt_arr) - 1) if len(gt_arr) > 1 else np.zeros_like(idx)
    if len(gt_arr) > 1:
        left = gt_arr[idx - 1, 0]
        right = gt_arr[idx, 0]
        idx = np.where(np.abs(am[:, 0] - left) <= np.abs(right - am[:, 0]), idx - 1, idx)
    err = np.hypot(am[:, 1] - gt_arr[idx, 1], am[:, 2] - gt_arr[idx, 2])
    return float(err.mean()), float(err.max())


def velocity_maxima(cmd_vel):
    rows = [row for row in cmd_vel if len(row) >= 3]
    if not rows:
        return None, None
    vx = max(abs(row[1]) for row in rows)
    wz = max(abs(row[2]) for row in rows)
    return float(vx), float(wz)


def analyse_run(run_dir, wall_cells, resolution):
    data = load_run_safe(run_dir)
    meta = data['meta']
    ev = evaluation.evaluate(meta, data['gt'], data['collisions'])
    window = gt_window(meta, data['gt'])
    clearance = None
    if window:
        points = [(row[1], row[2]) for row in window]
        clearance = min_distance(points, wall_cells, resolution)
    max_vx, max_wz = velocity_maxima(data['cmd_vel'])
    amcl_mean, amcl_max = amcl_error(meta, data['gt'], data['amcl'])
    return {
        'meta': meta,
        'data': data,
        'ev': ev,
        'window': window,
        'row': {
            'run_name': meta.get('run_name', os.path.basename(run_dir)),
            'params': meta.get('params'),
            'result_status': meta.get('result_status'),
            'error_code': meta.get('error_code'),
            'nav_time': ev['nav_time'],
            'success': ev['success'],
            'reached_count': ev['reached_count'],
            'reach_times': ev['reach_times'],
            'final_distance': ev['final_distance'],
            'collision_samples': ev['collision_samples'],
            'collision_events': ev['collision_events'],
            'path_length': ev['path_length'],
            'min_clearance': clearance,
            'max_vx': max_vx,
            'max_wz': max_wz,
            'amcl_err_mean': amcl_mean,
            'amcl_err_max': amcl_max,
        },
    }


def load_run_safe(run_dir):
    return evaluation.load_run(run_dir)


def find_runs(results, prefix, names):
    if names:
        return list(names)
    pattern = re.compile(r'^%s_(\d+)$' % re.escape(prefix))
    found = []
    for name in os.listdir(results):
        match = pattern.match(name)
        path = os.path.join(results, name)
        if match and os.path.isfile(os.path.join(path, 'run.json')):
            found.append((int(match.group(1)), name))
    return [name for _, name in sorted(found)]


def mean_reach_times(analysed, count):
    stats = []
    for i in range(count):
        values = []
        for item in analysed:
            times = item['ev']['reach_times']
            if i < len(times) and times[i] is not None:
                values.append(times[i])
        entry = {'index': i + 1, 'mean': None, 'std': None,
                 'min': None, 'max': None, 'count': len(values)}
        if values:
            arr = np.array(values, dtype=float)
            entry.update(mean=float(arr.mean()), std=float(arr.std()),
                         min=float(arr.min()), max=float(arr.max()))
        stats.append(entry)
    return stats


def mean_nav_time(analysed):
    values = [item['ev']['nav_time'] for item in analysed
              if item['ev']['nav_time'] is not None]
    if not values:
        return None
    arr = np.array(values, dtype=float)
    return {'mean': float(arr.mean()), 'std': float(arr.std()),
            'min': float(arr.min()), 'max': float(arr.max()),
            'count': len(values)}


def check_points(meta, digit_cells, resolution):
    start = meta['start']
    start_distance = min_distance([(start['x'], start['y'])], digit_cells, resolution)
    start_info = {'x': start['x'], 'y': start['y'], 'yaw': start.get('yaw'),
                  'digit_distance': start_distance}
    waypoints = []
    for wp in meta['waypoints']:
        distance = min_distance([(wp['x'], wp['y'])], digit_cells, resolution)
        waypoints.append({'x': wp['x'], 'y': wp['y'], 'digit_distance': distance,
                          'ok': distance is not None and distance <= DIGIT_MAX_DISTANCE})
    return start_info, waypoints


def fmt(value, digits=2):
    if value is None:
        return '—'
    return '%.*f' % (digits, value)


def build_markdown(rows, stats, nav_stats, start_info, waypoints, meta, success_count):
    total = len(rows)
    lines = ['# Результаты экспериментов Nav2', '', '## Итоги запусков', '']
    lines.append('| Запуск | Результат Nav2 | Время задания, с | Точки пройдены | '
                 'Расст. до финальной точки, м | Столкновения | Мин. зазор, м | Статус |')
    lines.append('|---|---|---|---|---|---|---|---|')
    count = len(meta['waypoints'])
    for row in rows:
        if row['collision_events'] > 0 or row['collision_samples'] > 0:
            collisions = 'да (%d событий)' % row['collision_events']
        else:
            collisions = 'нет'
        lines.append('| %s | %s | %s | %d/%d | %s | %s | %s | %s |' % (
            row['run_name'], row['result_status'], fmt(row['nav_time'], 1),
            row['reached_count'], count, fmt(row['final_distance']), collisions,
            fmt(row['min_clearance']), 'Успех' if row['success'] else 'Неудача'))
    lines += ['', '## Среднее время достижения точек (от отправки задания), с', '']
    lines.append('| Точка | x, м | y, м | Среднее | Ст. откл. | Мин | Макс | Достигнута |')
    lines.append('|---|---|---|---|---|---|---|---|')
    for st, wp in zip(stats, meta['waypoints']):
        lines.append('| %d | %s | %s | %s | %s | %s | %s | %d/%d |' % (
            st['index'], fmt(wp['x']), fmt(wp['y']), fmt(st['mean'], 1),
            fmt(st['std'], 1), fmt(st['min'], 1), fmt(st['max'], 1),
            st['count'], total))
    if nav_stats:
        lines.append('| Завершение задания | — | — | %s | %s | %s | %s | %d/%d |' % (
            fmt(nav_stats['mean'], 1), fmt(nav_stats['std'], 1),
            fmt(nav_stats['min'], 1), fmt(nav_stats['max'], 1),
            nav_stats['count'], total))
    else:
        lines.append('| Завершение задания | — | — | — | — | — | — | 0/%d |' % total)
    lines += ['', '## Проверка точек маршрута', '']
    lines.append('| Точка | x | y | Расстояние до цифры, м | ≤ 0.5 м |')
    lines.append('|---|---|---|---|---|')
    lines.append('| Старт | %s | %s | %s | — |' % (
        fmt(start_info['x']), fmt(start_info['y']), fmt(start_info['digit_distance'])))
    for i, wp in enumerate(waypoints, 1):
        lines.append('| %d | %s | %s | %s | %s |' % (
            i, fmt(wp['x']), fmt(wp['y']), fmt(wp['digit_distance']),
            'да' if wp['ok'] else 'нет'))
    lines += ['', 'Ограничения: радиус достижения R = %s м, лимит времени %s с, '
              'успешных запусков %d/%d.' % (
                  fmt(meta['reach_radius']), fmt(meta['task_time_limit'], 0),
                  success_count, total), '']
    return '\n'.join(lines)


def run_title(item):
    row = item['row']
    name = row['run_name']
    if row['success']:
        return '%s: УСПЕХ, t = %s с' % (name, fmt(row['nav_time'], 1))
    ev = item['ev']
    total = len(item['meta']['waypoints'])
    reasons = []
    if row['result_status'] != 'SUCCEEDED':
        reasons.append('Nav2: %s' % row['result_status'])
    if not ev['reached_all']:
        reasons.append('пройдено точек %d/%d' % (ev['reached_count'], total))
    elif not ev['final_in_radius']:
        reasons.append('финиш вне R')
    if ev['collision_samples']:
        reasons.append('столкновения')
    if ev['nav_time'] is not None and not ev['time_ok']:
        reasons.append('превышен лимит')
    return '%s: НЕУДАЧА, t = %s с\n%s' % (
        name, fmt(row['nav_time'], 1), ', '.join(reasons))


def draw_run(ax, item, grid, crop):
    meta = item['meta']
    res = grid['resolution']
    x0, y0 = grid['x0'], grid['y0']
    extent = [x0, x0 + grid['width'] * res, y0, y0 + grid['height'] * res]
    ax.imshow(grid['image'], extent=extent, origin='upper', cmap='gray',
              vmin=0, vmax=255, interpolation='nearest')
    window = item['window']
    if window:
        xs = [row[1] for row in window]
        ys = [row[2] for row in window]
        ax.plot(xs, ys, '-', color='tab:blue', linewidth=1.6,
                label='Истинная траектория (GT)')
    start = meta['start']
    route = [(start['x'], start['y'])] + [(p['x'], p['y']) for p in meta['waypoints']]
    ax.plot([p[0] for p in route], [p[1] for p in route], '--', color='tab:green',
            linewidth=1.2, marker='o', markersize=4, label='Целевой маршрут')
    ax.plot([start['x']], [start['y']], marker='s', color='gold', markeredgecolor='black',
            markersize=9, linestyle='None', label='Старт')
    radius = float(meta['reach_radius'])
    angles = np.linspace(0, 2 * math.pi, 100)
    for i, wp in enumerate(meta['waypoints'], 1):
        label = 'Окрестность R=%.2f м' % radius if i == 1 else None
        ax.plot(wp['x'] + radius * np.cos(angles), wp['y'] + radius * np.sin(angles),
                ':', color='tab:orange', linewidth=1.3, label=label)
        ax.text(wp['x'] + 0.05, wp['y'] + 0.05, str(i), color='tab:red',
                fontsize=11, fontweight='bold')
    t_send = meta.get('t_send')
    end = run_end(meta, item['data']['gt'])
    hits = [row for row in item['data']['collisions']
            if len(row) >= 3 and (t_send is None or t_send <= row[0] <= end)]
    if hits:
        ax.plot([row[1] for row in hits], [row[2] for row in hits], 'x', color='red',
                markersize=8, markeredgewidth=2, linestyle='None', label='Столкновения')
    ax.set_title(run_title(item), fontsize=11)
    ax.set_xlabel('x, м')
    ax.set_ylabel('y, м')
    ax.set_aspect('equal')
    if crop and crop > 0:
        ax.set_xlim(-crop, crop)
        ax.set_ylim(-crop, crop)
    else:
        ax.set_xlim(extent[0], extent[1])
        ax.set_ylim(extent[2], extent[3])
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8, loc='upper center', bbox_to_anchor=(0.5, -0.1), ncol=2)


def make_figure(analysed, grid, crop, title, path):
    count = len(analysed)
    ncols = min(3, count)
    nrows = int(math.ceil(count / float(ncols)))
    fig, axes = plt.subplots(nrows, ncols, figsize=(6 * ncols, 6.8 * nrows), squeeze=False)
    flat = list(axes.flat)
    for ax, item in zip(flat, analysed):
        draw_run(ax, item, grid, crop)
    for ax in flat[count:]:
        ax.axis('off')
    fig.subplots_adjust(left=0.05, right=0.98, bottom=0.08,
                        top=0.92 if title else 0.95, wspace=0.2, hspace=0.45)
    if title:
        fig.suptitle(title, fontsize=14)
    fig.savefig(path, dpi=130, bbox_inches='tight')
    plt.close(fig)


def parse_args(argv):
    parser = argparse.ArgumentParser(description='Анализ результатов экспериментов Nav2')
    parser.add_argument('--results', default=None)
    parser.add_argument('--runs', nargs='+', default=None)
    parser.add_argument('--prefix', default='run')
    parser.add_argument('--map', default=None)
    parser.add_argument('--figure', default='trajectories.png')
    parser.add_argument('--crop', type=float, default=2.3)
    parser.add_argument('--title', default=None)
    return parser.parse_args(argv)


def main(argv=None):
    plt.switch_backend('Agg')
    args = parse_args(argv)
    results = args.results or evaluation.default_results_dir()
    map_file = args.map or evaluation.default_map_file()
    names = find_runs(results, args.prefix, args.runs)
    if not names:
        raise SystemExit('Запуски не найдены в %s' % results)
    grid = load_map(map_file)
    resolution = grid['resolution']
    wall_cells = boundary_centres(grid)
    digit_cells = boundary_centres(grid, digits_only=True)
    analysed = [analyse_run(os.path.join(results, name), wall_cells, resolution)
                for name in names]
    meta = analysed[0]['meta']
    rows = [item['row'] for item in analysed]
    stats = mean_reach_times(analysed, len(meta['waypoints']))
    nav_stats = mean_nav_time(analysed)
    start_info, waypoints = check_points(meta, digit_cells, resolution)
    success_count = sum(1 for row in rows if row['success'])
    summary = {
        'runs': rows,
        'waypoints': waypoints,
        'start': start_info,
        'mean_reach_times': stats,
        'mean_nav_time': nav_stats,
        'reach_radius': meta['reach_radius'],
        'task_time_limit': meta['task_time_limit'],
        'success_count': success_count,
        'total': len(rows),
    }
    with open(os.path.join(results, 'summary.json'), 'w') as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    markdown = build_markdown(rows, stats, nav_stats, start_info, waypoints, meta,
                              success_count)
    with open(os.path.join(results, 'summary.md'), 'w') as f:
        f.write(markdown)
    figure_path = os.path.join(results, args.figure)
    make_figure(analysed, grid, args.crop, args.title, figure_path)
    print(markdown)
    print('Рисунок: %s' % figure_path)


if __name__ == '__main__':
    main()
