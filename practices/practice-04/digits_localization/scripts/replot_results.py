#!/usr/bin/env python3
import csv
import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

from digits_localization.analysis import find_convergence, plot_run

MAP_YAML = os.path.join(HERE, '..', 'maps', 'digits_06.yaml')


def main():
    results_dir = sys.argv[1] if len(sys.argv) > 1 else 'results'
    for json_path in sorted(glob.glob(os.path.join(results_dir, '*.json'))):
        with open(json_path) as f:
            summary = json.load(f)
        base = json_path[:-len('.json')]
        with open(base + '.csv') as f:
            rows = list(csv.reader(f))[1:]
        samples = [tuple(float(v) for v in row) for row in rows]
        t_conv, t_confirm = find_convergence(
            [(s[0], s[7], s[8]) for s in samples],
            summary['position_threshold'], summary['yaw_threshold'],
            summary['confirm_time'])
        assert t_conv == summary['convergence_time'], json_path
        plot_run(base + '.png', samples, summary['experiment'],
                 summary['description'], summary['position_threshold'],
                 summary['yaw_threshold'], summary['confirm_time'],
                 t_conv, t_confirm, MAP_YAML)
        print(f'{summary["experiment"]}: convergence {t_conv}')


if __name__ == '__main__':
    main()
