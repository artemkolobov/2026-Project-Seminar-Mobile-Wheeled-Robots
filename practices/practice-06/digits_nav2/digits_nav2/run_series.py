import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import time

from digits_nav2.evaluation import default_results_dir

LEFTOVERS = (
    'ros2 launch digits_nav2|'
    'webots_ros2_driver|webots-controller|webots_tcp_client|'
    'robot_state_publisher|static_transform_publisher|controller_manager/'
    'spawner|nav2_map_server|nav2_amcl|controller_server|planner_server|'
    'behavior_server|bt_navigator|lifecycle_manager|rviz2|'
    'digits_nav2/nav_experiment')


def log(message):
    print(f'[run_series] {message}', flush=True)


def cleanup():
    subprocess.call(['pkill', '-INT', '-f', LEFTOVERS])
    time.sleep(3)
    subprocess.call(['pkill', '-9', '-f', LEFTOVERS])


def stop_group(process, name, grace=30.0):
    if process.poll() is not None:
        return
    for sig, wait in ((signal.SIGINT, grace), (signal.SIGTERM, 10.0),
                      (signal.SIGKILL, 5.0)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=wait)
            return
        except subprocess.TimeoutExpired:
            log(f'{name} did not stop after {sig.name}')


def run_once(args, run_name):
    run_dir = os.path.join(args.results, run_name)
    if os.path.exists(run_dir):
        if not args.overwrite:
            log(f'{run_dir} exists, skipping (use --overwrite)')
            return None
        shutil.rmtree(run_dir)
    os.makedirs(run_dir)
    launch_cmd = [
        'ros2', 'launch', 'digits_nav2', 'digits_nav2.launch.py',
        f'params:={args.params}', f'use_rviz:={str(args.rviz).lower()}',
        f'mode:={args.mode}']
    experiment_cmd = [
        'ros2', 'run', 'digits_nav2', 'nav_experiment', '--ros-args',
        '-p', f'output_dir:={args.results}', '-p', f'run_name:={run_name}',
        '-p', f'params:={args.params}',
        '-p', f'startup_timeout:={float(args.startup_timeout)}']
    if args.task_time_limit > 0:
        experiment_cmd += ['-p',
                           f'task_time_limit:={float(args.task_time_limit)}']
    log(f'{run_name}: {" ".join(launch_cmd)}')
    started = time.monotonic()
    with open(os.path.join(run_dir, 'launch.log'), 'w') as launch_log, \
            open(os.path.join(run_dir, 'experiment.log'), 'w') as exp_log:
        launch = subprocess.Popen(launch_cmd, stdout=launch_log,
                                  stderr=subprocess.STDOUT,
                                  start_new_session=True)
        time.sleep(args.launch_delay)
        experiment = subprocess.Popen(experiment_cmd, stdout=exp_log,
                                      stderr=subprocess.STDOUT,
                                      start_new_session=True)
        outcome = 'finished'
        deadline = started + args.run_timeout
        while experiment.poll() is None:
            if launch.poll() is not None:
                outcome = f'launch exited with {launch.returncode}'
                log(f'{run_name}: {outcome}')
                try:
                    experiment.wait(timeout=20.0)
                except subprocess.TimeoutExpired:
                    stop_group(experiment, 'experiment', grace=10.0)
                break
            if time.monotonic() > deadline:
                outcome = 'run timeout'
                log(f'{run_name}: run timeout, stopping')
                stop_group(experiment, 'experiment', grace=15.0)
                break
            time.sleep(1.0)
        stop_group(launch, 'launch')
    cleanup()
    duration = time.monotonic() - started
    success = None
    meta_path = os.path.join(run_dir, 'run.json')
    if os.path.exists(meta_path):
        with open(meta_path) as f:
            meta = json.load(f)
        success = meta['evaluation']['success']
        meta['runner'] = {'outcome': outcome,
                          'experiment_exit_code': experiment.returncode,
                          'wall_duration': round(duration, 1)}
        with open(meta_path, 'w') as f:
            json.dump(meta, f, indent=2)
    log(f'{run_name}: {outcome}, success={success}, {duration:.0f} s wall')
    time.sleep(args.pause)
    return success


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Run a series of Nav2 experiments')
    parser.add_argument('--runs', type=int, default=5)
    parser.add_argument('--start', type=int, default=1)
    parser.add_argument('--prefix', default='run')
    parser.add_argument('--results', default=None)
    parser.add_argument('--params', default='tuned')
    parser.add_argument('--mode', default='realtime')
    parser.add_argument('--rviz', action='store_true')
    parser.add_argument('--task-time-limit', type=float, default=-1.0)
    parser.add_argument('--startup-timeout', type=float, default=240.0)
    parser.add_argument('--run-timeout', type=float, default=900.0)
    parser.add_argument('--launch-delay', type=float, default=3.0)
    parser.add_argument('--pause', type=float, default=10.0)
    parser.add_argument('--overwrite', action='store_true')
    parser.add_argument('--no-analysis', action='store_true')
    args = parser.parse_args(argv)
    args.results = os.path.abspath(args.results or default_results_dir())
    os.makedirs(args.results, exist_ok=True)
    log(f'results -> {args.results}')

    cleanup()
    names = []
    outcomes = {}
    for index in range(args.start, args.start + args.runs):
        name = f'{args.prefix}_{index}'
        names.append(name)
        outcomes[name] = run_once(args, name)
    log('summary: ' + ', '.join(f'{k}={v}' for k, v in outcomes.items()))
    if not args.no_analysis:
        subprocess.call(['ros2', 'run', 'digits_nav2', 'analyze_results',
                         '--results', args.results, '--prefix', args.prefix])
    return 0 if all(outcomes.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
