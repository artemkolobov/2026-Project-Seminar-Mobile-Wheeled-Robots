#!/usr/bin/env python3
import glob
import json
import os
import sys

ORDER = [
    'initial_smallerr_smallparticles',
    'initial_smallerr_largeparticles',
    'initial_largeerr_smallparticles',
    'initial_largeerr_largeparticles',
    'global_smallparticles',
    'global_largeparticles',
]


def fmt(value, digits=2):
    return '—' if value is None else f'{value:.{digits}f}'


def main():
    results_dir = sys.argv[1] if len(sys.argv) > 1 else 'results'
    runs = {}
    for path in glob.glob(os.path.join(results_dir, '*.json')):
        with open(path) as f:
            data = json.load(f)
        runs[data['experiment']] = data
    names = [n for n in ORDER if n in runs] + sorted(set(runs) - set(ORDER))

    lines = ['| # | Эксперимент | Частицы (min..max) | Время сходимости, с '
             '| Подтверждено на, с | Ср. ошибка положения после сх., м '
             '| Ср. ошибка угла после сх., рад |',
             '|---|---|---|---|---|---|---|']
    for i, name in enumerate(names, 1):
        r = runs[name]
        lines.append(
            f'| {i} | `{name}` | {r["min_particles"]}..{r["max_particles"]} '
            f'| {fmt(r["convergence_time"]) if r["converged"] else "нет сходимости"} '
            f'| {fmt(r["confirmed_at"])} '
            f'| {fmt(r["mean_position_error_after_convergence"], 3)} '
            f'| {fmt(r["mean_yaw_error_after_convergence"], 3)} |')
    table = '\n'.join(lines)
    with open(os.path.join(results_dir, 'summary.md'), 'w') as f:
        f.write(table + '\n')
    print(table)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    duration = max(r['duration'] for r in runs.values())
    fig, ax = plt.subplots(figsize=(10, 4.5))
    for i, name in enumerate(names):
        r = runs[name]
        if r['converged']:
            ax.barh(i, r['convergence_time'], color='tab:blue')
            ax.text(r['convergence_time'] + duration * 0.01, i,
                    f'{r["convergence_time"]:.1f} s', va='center')
        else:
            ax.barh(i, duration, color='lightgray', hatch='//')
            ax.text(duration * 0.01, i, f'no convergence in {duration:.0f} s',
                    va='center')
    ax.set_yticks(range(len(names)), names)
    ax.invert_yaxis()
    ax.set_xlabel('convergence time since t0, s')
    ax.set_title('AMCL convergence time by experiment')
    ax.grid(axis='x', alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(results_dir, 'convergence_times.png'), dpi=120)


if __name__ == '__main__':
    main()
